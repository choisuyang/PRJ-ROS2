"""고정 오버헤드 카메라 자세 드리프트 점검 (기준 ArUco ID 90).

입력은 카메라 좌표계에서 추정한 마커 포즈(OpenCV solvePnP 의 tvec[m], rvec[Rodrigues rad]).
마커 검출 자체는 하지 않는다. 평행이동 >= 0.015 m 또는 회전 >= 2.0° 면 FAIL,
마커 미검출·ID 불일치·비정상 값도 FAIL(Fail-safe).

CLI: ``python -m tools.camera_drift_check reference.json current.json``
JSON: ``{"marker_id": 90, "tvec": [x, y, z], "rvec": [rx, ry, rz]}``
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

REFERENCE_MARKER_ID = 90
MAX_TRANSLATION_M = 0.015
MAX_ROTATION_DEG = 2.0
_EPS = 1e-9


@dataclass(frozen=True)
class MarkerPose:
    marker_id: int
    tvec: tuple[float, float, float]
    rvec: tuple[float, float, float]

    @classmethod
    def from_dict(cls, data: dict) -> "MarkerPose":
        return cls(int(data["marker_id"]), tuple(data["tvec"]), tuple(data["rvec"]))


@dataclass(frozen=True)
class DriftResult:
    ok: bool
    translation_drift_m: float
    rotation_drift_deg: float
    reasons: tuple[str, ...]


def rotation_matrix(rvec) -> np.ndarray:
    """Rodrigues 회전 벡터 → 3x3 회전 행렬."""
    vector = np.asarray(rvec, dtype=float).reshape(3)
    theta = float(np.linalg.norm(vector))
    if theta < 1e-12:
        return np.eye(3)
    x, y, z = vector / theta
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(theta) * k + (1 - np.cos(theta)) * (k @ k)


def rotation_angle_deg(a, b) -> float:
    """두 자세 사이 최소 회전각(deg)."""
    relative = rotation_matrix(a).T @ rotation_matrix(b)
    sine = np.linalg.norm(
        [relative[2, 1] - relative[1, 2], relative[0, 2] - relative[2, 0],
         relative[1, 0] - relative[0, 1]]
    ) / 2.0
    cosine = (np.trace(relative) - 1.0) / 2.0
    return float(np.degrees(np.arctan2(sine, cosine)))


def _vector3(value) -> np.ndarray | None:
    try:
        array = np.asarray(value, dtype=float)
    except (TypeError, ValueError):
        return None
    return array if array.shape == (3,) and np.isfinite(array).all() else None


def check_drift(reference: MarkerPose, current: MarkerPose | None) -> DriftResult:
    nan = float("nan")
    if reference.marker_id != REFERENCE_MARKER_ID:
        return DriftResult(False, nan, nan, (f"기준 포즈의 마커 ID 가 {REFERENCE_MARKER_ID} 이 아님",))
    if current is None:
        return DriftResult(False, nan, nan, ("기준 마커 미검출",))
    if current.marker_id != REFERENCE_MARKER_ID:
        return DriftResult(False, nan, nan, (f"마커 ID 불일치: {current.marker_id}",))
    values = [_vector3(v) for v in (reference.tvec, reference.rvec, current.tvec, current.rvec)]
    if any(v is None for v in values):
        return DriftResult(False, nan, nan, ("포즈 값이 3차원 유한 실수가 아님",))

    translation = float(np.linalg.norm(values[2] - values[0]))
    rotation = rotation_angle_deg(reference.rvec, current.rvec)
    reasons = []
    # _EPS 는 정확히 한계값인 입력이 부동소수 오차로 통과하지 않게 한다.
    if translation >= MAX_TRANSLATION_M - _EPS:
        reasons.append(f"평행이동 드리프트 {translation * 100:.2f} cm >= 1.5 cm")
    if rotation >= MAX_ROTATION_DEG - _EPS:
        reasons.append(f"회전 드리프트 {rotation:.2f}° >= 2.0°")
    return DriftResult(not reasons, translation, rotation, tuple(reasons))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="고정 카메라 자세 드리프트 점검")
    parser.add_argument("reference")
    parser.add_argument("current")
    args = parser.parse_args(argv)
    try:
        reference, current = (
            MarkerPose.from_dict(json.loads(Path(p).read_text(encoding="utf-8")))
            for p in (args.reference, args.current)
        )
    except (OSError, ValueError, KeyError, TypeError) as error:
        print(f"입력 오류: {error}", file=sys.stderr)
        return 2
    result = check_drift(reference, current)
    if result.ok:
        print(f"PASS  이동 {result.translation_drift_m * 100:.2f} cm, 회전 {result.rotation_drift_deg:.2f}°")
        return 0
    print("FAIL  " + "; ".join(result.reasons) + " → 재캘리브레이션 필요")
    return 1


if __name__ == "__main__":
    sys.exit(main())
