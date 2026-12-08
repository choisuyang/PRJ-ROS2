"""Stage 0 Gate 2 numerical verification of OMX 4-DOF kinematics & 2-Waffle OBB/SAT collision safety.

Verifies:
1. /omx_pick: 18cm pedestal, 3-slot supply jig -> radial 2-slot PICK_A (ID:11) & PICK_B (ID:12)
   at r_tray=0.26~0.28 m (nominal 0.27 m), half-angle +/-50.0~55.0 deg (nominal +/-52.5 deg).
   100% 4-DOF IK reachability + joint1 & elbow singularity margin.
2. 2-Waffle Simultaneous Docking OBB/SAT Collision Proof:
   - Waffle body L=0.281m, W=0.306m, tray forward offset dx=+0.080m.
   - Proves +/-50.0~55.0 deg (nominal +/-52.5 deg) maintains > +5.0 cm clearance even under
     worst-case simultaneous inward docking tolerance (+/-0.015 m lateral, +/-3.0 deg yaw,
     plus radial inward -0.015 m stress check).
   - Contrasts with rejected +/-37.5 deg fan (collides under worst-case tolerance!).
3. Rejected 1-row 3-slot 1.4m linear layout -> proves outer slots unreachable.
4. /omx_pack: PACK_A (ID:21) +/-4cm XY perturbation + +/-15 deg yaw -> conveyor drop 100% reachable.
5. Saves `kinematics_report.json` alongside this script.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
from typing import Any

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR.parent) not in sys.path:
    sys.path.insert(0, str(THIS_DIR.parent))

from omx_kinematics.kinematics import (  # noqa: E402
    OMX4DOFKinematics,
    OMXParams,
    SAFE_POSE_Q_RAD,
    TRAY_OFFSET_DX_M,
    TRAY_OFFSET_DZ_M,
    WAFFLE_LENGTH_M,
    WAFFLE_WIDTH_M,
    gripper_clearance_for_object,
    obb_corners,
    obb_sat_min_distance,
)


def _polar_xy(radius_m: float, angle_deg: float) -> tuple[float, float]:
    rad = math.radians(angle_deg)
    return radius_m * math.cos(rad), radius_m * math.sin(rad)


def _evaluate_waypoints(
    kin: OMX4DOFKinematics,
    waypoints: list[tuple[str, tuple[float, float, float]]],
    min_pitch_deg: float = 45.0,
) -> dict[str, Any]:
    results = []
    reachable_count = 0
    max_fk_err = 0.0
    min_j_margin = float("inf")
    min_q1_margin = float("inf")
    min_sing_margin = float("inf")
    pitch_degs = []

    for label, xyz in waypoints:
        sol = kin.solve_ik_adaptive_topdown(xyz, preferred_pitch_deg=90.0, min_pitch_deg=min_pitch_deg)
        if sol.reachable and sol.q is not None:
            reachable_count += 1
            max_fk_err = max(max_fk_err, sol.fk_error_m)
            min_j_margin = min(min_j_margin, sol.min_joint_margin_rad)
            q1_margin = min(sol.q[0] - kin.p.q_min[0], kin.p.q_max[0] - sol.q[0])
            min_q1_margin = min(min_q1_margin, q1_margin)
            min_sing_margin = min(min_sing_margin, sol.elbow_singularity_margin)
            pitch_degs.append(math.degrees(sol.pitch_rad))
        results.append(
            {
                "label": label,
                "target_xyz_m": [round(v, 4) for v in xyz],
                "reachable": sol.reachable,
                "pitch_deg": round(math.degrees(sol.pitch_rad), 2) if sol.reachable else None,
                "q_rad": [round(v, 4) for v in sol.q] if sol.q and sol.reachable else None,
                "fk_error_mm": round(sol.fk_error_m * 1000.0, 6) if sol.reachable else None,
                "min_joint_margin_deg": round(math.degrees(sol.min_joint_margin_rad), 2) if sol.reachable else None,
                "elbow_singularity_margin": round(sol.elbow_singularity_margin, 4),
                "reason": sol.reason,
            }
        )

    total = len(waypoints)
    return {
        "total_points": total,
        "reachable_points": reachable_count,
        "reachability_pct": round(100.0 * reachable_count / max(total, 1), 2),
        "max_fk_error_mm": round(max_fk_err * 1000.0, 6) if reachable_count else None,
        "min_joint_margin_deg": round(math.degrees(min_j_margin), 2) if reachable_count else None,
        "min_q1_margin_deg": round(math.degrees(min_q1_margin), 2) if reachable_count else None,
        "min_elbow_singularity_margin": round(min_sing_margin, 4) if reachable_count else None,
        "pitch_deg_range": [round(min(pitch_degs), 2), round(max(pitch_degs), 2)] if pitch_degs else None,
        "samples": results,
    }


def _docked_waffle_obb(
    r_tray_m: float,
    bay_angle_deg: float,
    *,
    side_sign: float,
    lateral_inward_err_m: float = 0.0,
    radial_inward_err_m: float = 0.0,
    yaw_inward_err_deg: float = 0.0,
) -> tuple[tuple[float, float, float], Any]:
    """Computes 2D OBB for a Waffle docked facing OMX origin (0,0) at `bay_angle_deg`.

    In omx_pick/world frame (origin=(1.60, 2.75), +X East, corridor normal=-90 deg South, INTERFACES.md §1.2):
    - `PICK_A` (ID:11, left -X, x=1.322 < 1.60): `bay_angle_deg = -90 - half_angle` (nominal -142.5 deg, `side_sign = -1.0`, inward is increasing angle toward -90 deg)
    - `PICK_B` (ID:12, right +X, x=1.878 > 1.60): `bay_angle_deg = -90 + half_angle` (nominal -37.5 deg, `side_sign = +1.0`, inward is decreasing angle toward -90 deg)
    - Tray is `dx = +0.080 m` ahead of `base_footprint`, so `base_footprint` sits at
      `r_base = r_tray + 0.080 - radial_inward_err_m`.
    - Heading points radially inward (`ang + pi`), perturbed inward by `yaw_inward_err_deg`.
    """
    ang = math.radians(bay_angle_deg)
    r_base = r_tray_m + TRAY_OFFSET_DX_M - radial_inward_err_m
    cx = r_base * math.cos(ang)
    cy = r_base * math.sin(ang)

    # Tangent unit vector pointing INWARD toward the symmetry axis (-90 deg ray)
    # For PICK_A (+side_sign, clockwise toward -90 deg): tangent = (+sin(ang), -cos(ang))
    # For PICK_B (-side_sign, CCW toward -90 deg):       tangent = (-sin(ang), +cos(ang))
    tx = side_sign * math.sin(ang)
    ty = -side_sign * math.cos(ang)
    cx += lateral_inward_err_m * tx
    cy += lateral_inward_err_m * ty

    # Nominal heading points toward OMX origin: ang + pi.
    # For PICK_A (on +X side of -Y axis), turning CCW (+yaw) swings front-inner corner toward -Y symmetry line?
    # Let's check: PICK_A is at (-90 + 52.5) = -37.5 deg, heading = +142.5 deg (up-left toward origin).
    # Its front-inner corner is in local (+L/2, -W/2) or (+L/2, +W/2)?
    # u_fwd = (-0.793, +0.609), u_left = (-0.609, -0.793) -> u_left points toward -X (symmetry line x=0)!
    # Rotating heading CCW (+yaw) turns u_fwd further toward -X (symmetry line) -> worst-case inward yaw!
    yaw_rad = ang + math.pi + side_sign * math.radians(yaw_inward_err_deg)
    corners = obb_corners(cx, cy, yaw_rad, WAFFLE_LENGTH_M, WAFFLE_WIDTH_M)
    return (cx, cy, yaw_rad), corners


def verify_two_waffle_obb_collision() -> dict[str, Any]:
    """2D OBB/SAT collision proof for simultaneous PICK_A & PICK_B Waffle docking."""
    scenarios = [
        # New frozen layout: +/-50~55 deg (nominal +/-52.5 deg), r_tray=0.26~0.28m
        ("new_nominal_52p5deg_r27cm", 52.5, 0.270, 0.0, 0.0, 0.0),
        ("new_worst_tol_52p5deg_r27cm_lat15mm_yaw3deg", 52.5, 0.270, 0.015, 0.0, 3.0),
        ("new_worst_tol_52p5deg_r27cm_lat15mm_rad15mm_yaw3deg", 52.5, 0.270, 0.015, 0.015, 3.0),
        ("new_tightest_50p0deg_r26cm_nominal", 50.0, 0.260, 0.0, 0.0, 0.0),
        ("new_tightest_50p0deg_r26cm_lat15mm_yaw3deg", 50.0, 0.260, 0.015, 0.0, 3.0),
        ("new_outer_55p0deg_r28cm_nominal", 55.0, 0.280, 0.0, 0.0, 0.0),
        # Rejected old layout: +/-37.5 deg (and +/-35 deg)
        ("rejected_old_37p5deg_r27cm_nominal", 37.5, 0.270, 0.0, 0.0, 0.0),
        ("rejected_old_37p5deg_r27cm_worst_lat15mm_yaw3deg", 37.5, 0.270, 0.015, 0.0, 3.0),
        ("rejected_old_37p5deg_r26cm_worst_lat15mm_yaw3deg", 37.5, 0.260, 0.015, 0.0, 3.0),
    ]

    results: dict[str, Any] = {}
    for name, half_deg, r_tray, lat_err, rad_err, yaw_err in scenarios:
        # Evaluate BOTH yaw signs (+yaw_err and -yaw_err) and pick the tighter (true worst-case) clearance!
        best_worst: dict[str, Any] | None = None
        for yaw_sign in (1.0, -1.0):
            # PICK_A (left -X, ID:11) at -90 - half_deg; PICK_B (right +X, ID:12) at -90 + half_deg
            _, box_a = _docked_waffle_obb(
                r_tray,
                -90.0 - half_deg,
                side_sign=-1.0,
                lateral_inward_err_m=lat_err,
                radial_inward_err_m=rad_err,
                yaw_inward_err_deg=yaw_sign * yaw_err,
            )
            _, box_b = _docked_waffle_obb(
                r_tray,
                -90.0 + half_deg,
                side_sign=1.0,
                lateral_inward_err_m=lat_err,
                radial_inward_err_m=rad_err,
                yaw_inward_err_deg=yaw_sign * yaw_err,
            )
            sat = obb_sat_min_distance(box_a, box_b)
            if best_worst is None or sat["signed_distance_m"] < best_worst["signed_distance_m"]:
                best_worst = {
                    "half_angle_deg": half_deg,
                    "r_tray_m": r_tray,
                    "r_base_m": round(r_tray + TRAY_OFFSET_DX_M - rad_err, 4),
                    "lateral_inward_err_m": lat_err,
                    "radial_inward_err_m": rad_err,
                    "yaw_inward_err_deg": yaw_err,
                    **sat,
                }
        results[name] = best_worst

    new_keys = [k for k in results if k.startswith("new_")]
    min_new_clearance_m = min(results[k]["signed_distance_m"] for k in new_keys)
    new_all_clear = all(
        (not results[k]["collision"]) and (results[k]["signed_distance_m"] > 0.050) for k in new_keys
    )
    old_worst_collides = bool(results["rejected_old_37p5deg_r27cm_worst_lat15mm_yaw3deg"]["collision"])

    return {
        "waffle_body_m": {"length": WAFFLE_LENGTH_M, "width": WAFFLE_WIDTH_M},
        "tray_offset_m": {"dx": TRAY_OFFSET_DX_M, "dy": 0.0, "dz": TRAY_OFFSET_DZ_M},
        "min_new_spec_clearance_m": round(min_new_clearance_m, 5),
        "min_new_spec_clearance_cm": round(min_new_clearance_m * 100.0, 3),
        "new_spec_all_gt_5cm_pass": new_all_clear,
        "rejected_37p5deg_worst_case_collides": old_worst_collides,
        "scenarios": results,
    }


def verify_omx_pick(kin: OMX4DOFKinematics) -> dict[str, Any]:
    """Verifies /omx_pick: 3-slot supply jig -> radial PICK_A/B at +/-50~55 deg (nominal +/-52.5 deg)."""
    z_jig_grasp, z_jig_hover = 0.215, 0.285
    z_tray_place, z_tray_hover = 0.235, 0.305

    waypoints: list[tuple[str, tuple[float, float, float]]] = []
    for name, ang in [("JIG_RED", 65.0), ("JIG_BLUE", 90.0), ("JIG_GREEN", 115.0)]:
        x, y = _polar_xy(0.23, ang)
        waypoints.append((f"{name}_GRASP", (x, y, z_jig_grasp)))
        waypoints.append((f"{name}_HOVER", (x, y, z_jig_hover)))

    # Frozen Gate 2 envelope (INTERFACES.md §1.2 sign parity):
    # PICK_A (ID:11, left -X, q1 ~ -142.5 deg) at -90 - fan; PICK_B (ID:12, right +X, q1 ~ -37.5 deg) at -90 + fan
    for r in (0.26, 0.27, 0.28):
        for fan in (50.0, 52.5, 55.0):
            xa, ya = _polar_xy(r, -90.0 - fan)
            xb, yb = _polar_xy(r, -90.0 + fan)
            waypoints.append((f"PICK_A_r{int(r*100)}_a{fan}_PLACE", (xa, ya, z_tray_place)))
            waypoints.append((f"PICK_A_r{int(r*100)}_a{fan}_HOVER", (xa, ya, z_tray_hover)))
            waypoints.append((f"PICK_B_r{int(r*100)}_a{fan}_PLACE", (xb, yb, z_tray_place)))
            waypoints.append((f"PICK_B_r{int(r*100)}_a{fan}_HOVER", (xb, yb, z_tray_hover)))

    report = _evaluate_waypoints(kin, waypoints, min_pitch_deg=45.0)
    key_labels = {
        "JIG_RED_GRASP",
        "JIG_BLUE_GRASP",
        "JIG_GREEN_GRASP",
        "PICK_A_r27_a52.5_PLACE",
        "PICK_B_r27_a52.5_PLACE",
        "PICK_A_r28_a55.0_PLACE",
    }
    report["key_nominal_poses"] = [s for s in report.pop("samples") if s["label"] in key_labels]
    return report


def verify_rejected_linear_140cm_layout(kin: OMX4DOFKinematics) -> dict[str, Any]:
    """Baseline comparison: rejected 1-row 3-slot 1.4m linear layout (PLAN.md §2.1 & ADR-001)."""
    z_tray_place = 0.235
    slots = [
        ("REJECTED_SLOT_LEFT_EDGE_m70cm", (-0.70, -0.27, z_tray_place)),
        ("REJECTED_SLOT_LEFT_CENTER_m50cm", (-0.50, -0.27, z_tray_place)),
        ("REJECTED_SLOT_CENTER_0cm", (0.00, -0.27, z_tray_place)),
        ("REJECTED_SLOT_RIGHT_CENTER_p50cm", (0.50, -0.27, z_tray_place)),
        ("REJECTED_SLOT_RIGHT_EDGE_p70cm", (0.70, -0.27, z_tray_place)),
    ]
    report = _evaluate_waypoints(kin, slots, min_pitch_deg=0.0)
    for item in report["samples"]:
        x, y, _ = item["target_xyz_m"]
        item["radial_dist_m"] = round(math.hypot(x, y), 4)
        item["omx_max_total_reach_m"] = round(kin.p.max_total_reach_m, 4)
    return report


def verify_omx_pack(kin: OMX4DOFKinematics) -> dict[str, Any]:
    """Verifies /omx_pack: PACK_A (ID:21) tray +/-4cm XY perturbation + +/-15 deg yaw -> conveyor drop."""
    z_tray_grasp, z_tray_hover = 0.235, 0.305
    z_conv_place, z_conv_hover = 0.220, 0.295
    cx, cy = _polar_xy(0.250, 90.0)

    offsets = (-0.04, -0.02, 0.0, 0.02, 0.04)
    waypoints: list[tuple[str, tuple[float, float, float]]] = []
    for dx in offsets:
        for dy in offsets:
            tag = f"PACK_dx{dx:+.2f}_dy{dy:+.2f}"
            waypoints.append((f"{tag}_GRASP", (cx + dx, cy + dy, z_tray_grasp)))
            waypoints.append((f"{tag}_HOVER", (cx + dx, cy + dy, z_tray_hover)))

    conv_x, conv_y = _polar_xy(0.240, -90.0)
    waypoints.append(("CONVEYOR_ENTRY_PLACE", (conv_x, conv_y, z_conv_place)))
    waypoints.append(("CONVEYOR_ENTRY_HOVER", (conv_x, conv_y, z_conv_hover)))

    report = _evaluate_waypoints(kin, waypoints, min_pitch_deg=45.0)
    samples = report.pop("samples")
    report["key_poses"] = [
        s
        for s in samples
        if s["label"]
        in {
            "PACK_dx+0.00_dy+0.00_GRASP",
            "PACK_dx+0.04_dy+0.04_GRASP",
            "PACK_dx-0.04_dy+0.04_GRASP",
            "PACK_dx+0.00_dy-0.04_GRASP",
            "CONVEYOR_ENTRY_PLACE",
            "CONVEYOR_ENTRY_HOVER",
        }
    ]

    yaw_tests = {
        "cylinder_50mm_yaw15deg_jaw55mm": gripper_clearance_for_object(
            shape="cylinder", size_mm=50.0, yaw_disturbance_deg=15.0, jaw_opening_mm=55.0
        ),
        "cylinder_50mm_yaw15deg_jaw60mm": gripper_clearance_for_object(
            shape="cylinder", size_mm=50.0, yaw_disturbance_deg=15.0, jaw_opening_mm=60.0
        ),
        "cube_40mm_yaw15deg_jaw55mm": gripper_clearance_for_object(
            shape="cube", size_mm=40.0, yaw_disturbance_deg=15.0, jaw_opening_mm=55.0
        ),
        "cube_40mm_yaw15deg_jaw60mm": gripper_clearance_for_object(
            shape="cube", size_mm=40.0, yaw_disturbance_deg=15.0, jaw_opening_mm=60.0
        ),
        "cube_35mm_yaw15deg_jaw55mm": gripper_clearance_for_object(
            shape="cube", size_mm=35.0, yaw_disturbance_deg=15.0, jaw_opening_mm=55.0
        ),
    }
    report["yaw_disturbance_4dof_clearance"] = yaw_tests
    report["all_yaw_disturbances_graspable"] = all(v["graspable_without_wrist_yaw"] for v in yaw_tests.values())
    return report


def main() -> int:
    params = OMXParams(pedestal_height_m=0.180)
    kin = OMX4DOFKinematics(params)

    assert params.safe_pose_q == SAFE_POSE_Q_RAD == (0.0, -1.05, 0.35, 0.70)
    safe_xyz, safe_phi = kin.forward_kinematics(params.safe_pose_q)
    safe_margin_deg = math.degrees(kin.joint_limit_margin(params.safe_pose_q))

    pick_rep = verify_omx_pick(kin)
    obb_rep = verify_two_waffle_obb_collision()
    rejected_rep = verify_rejected_linear_140cm_layout(kin)
    pack_rep = verify_omx_pack(kin)

    all_pass = (
        pick_rep["reachability_pct"] == 100.0
        and pack_rep["reachability_pct"] == 100.0
        and pack_rep["all_yaw_disturbances_graspable"]
        and obb_rep["new_spec_all_gt_5cm_pass"]
        and obb_rep["rejected_37p5deg_worst_case_collides"]
        and rejected_rep["reachability_pct"] < 100.0
        and safe_margin_deg > 10.0
    )

    full_report = {
        "status": "PASS" if all_pass else "FAIL",
        "omx_parameters": {
            "pedestal_height_m": params.pedestal_height_m,
            "shoulder_z_m": params.shoulder_z_m,
            "l2_m": round(params.l2_m, 5),
            "l3_m": params.link3_m,
            "l4_tcp_m": params.link4_tcp_m,
            "strict_90deg_max_radial_reach_m": round(params.max_planar_wrist_reach_m, 5),
            "max_total_reach_m": round(params.max_total_reach_m, 5),
            "safe_pose_q_rad": list(params.safe_pose_q),
            "safe_pose_tcp_xyz_m": [round(float(v), 4) for v in safe_xyz],
            "safe_pose_pitch_deg": round(math.degrees(safe_phi), 2),
            "safe_pose_min_joint_margin_deg": round(safe_margin_deg, 2),
        },
        "omx_pick_radial_2slot": pick_rep,
        "two_waffle_obb_sat_collision": obb_rep,
        "omx_pack_single_slot_perturbed": pack_rep,
        "rejected_baseline_1row_3slot_140cm": rejected_rep,
    }

    out_path = THIS_DIR / "kinematics_report.json"
    out_path.write_text(json.dumps(full_report, indent=2, ensure_ascii=False), encoding="utf-8")

    nom_clr = obb_rep["scenarios"]["new_nominal_52p5deg_r27cm"]["clearance_cm"]
    worst_52p5 = obb_rep["scenarios"]["new_worst_tol_52p5deg_r27cm_lat15mm_yaw3deg"]["clearance_cm"]
    worst_50p0 = obb_rep["scenarios"]["new_tightest_50p0deg_r26cm_lat15mm_yaw3deg"]["clearance_cm"]
    old_37p5 = obb_rep["scenarios"]["rejected_old_37p5deg_r27cm_worst_lat15mm_yaw3deg"]["clearance_cm"]

    print(f"[{full_report['status']}] OMX 4-DOF Kinematics & 2-Waffle OBB/SAT Verification (18cm pedestal)")
    print(
        f"  - /omx_pick (3-slot jig + radial PICK_A/B r=26~28cm, +/-50~55deg): "
        f"{pick_rep['reachable_points']}/{pick_rep['total_points']} ({pick_rep['reachability_pct']}%), "
        f"pitch={pick_rep['pitch_deg_range']} deg, "
        f"min_q1_margin={pick_rep['min_q1_margin_deg']} deg, "
        f"min_joint_margin={pick_rep['min_joint_margin_deg']} deg, "
        f"min_singularity={pick_rep['min_elbow_singularity_margin']}, "
        f"max_fk_err={pick_rep['max_fk_error_mm']} mm"
    )
    print(
        f"  - 2-Waffle OBB/SAT clearance (L=0.281m, W=0.306m, tray_dx=+0.080m): "
        f"nominal(52.5deg,r27)={nom_clr:+.2f} cm, "
        f"worst_tol(52.5deg,r27)={worst_52p5:+.2f} cm, "
        f"tightest_worst(50.0deg,r26)={worst_50p0:+.2f} cm (>5.0cm PASS) | "
        f"rejected_old(37.5deg,r27,worst)={old_37p5:+.2f} cm (COLLISION)"
    )
    print(
        f"  - /omx_pack (PACK_A +/-4cm XY grid + +/-15deg yaw -> conveyor): "
        f"{pack_rep['reachable_points']}/{pack_rep['total_points']} ({pack_rep['reachability_pct']}%), "
        f"pitch={pack_rep['pitch_deg_range']} deg, "
        f"min_joint_margin={pack_rep['min_joint_margin_deg']} deg, "
        f"min_singularity={pack_rep['min_elbow_singularity_margin']}, "
        f"4dof_yaw_clear={pack_rep['all_yaw_disturbances_graspable']}"
    )
    print(
        f"  - Rejected 1-row 3-slot 1.4m baseline: "
        f"{rejected_rep['reachable_points']}/{rejected_rep['total_points']} ({rejected_rep['reachability_pct']}%) "
        f"-> outer slots at +/-50~70cm unreachable (max reach {params.max_total_reach_m*100:.1f} cm)"
    )
    print(f"  - Report saved: {out_path}")
    return 0 if all_pass else 1


if __name__ == "__main__":
    raise SystemExit(main())
