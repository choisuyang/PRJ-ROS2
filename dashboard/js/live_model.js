/* 서버 프레임을 화면 모델로 바꾸는 순수 함수 모음: 팔 상태 정규화·폴백, 컨베이어 박스 위치, 장애 문구. */
(function () {
  "use strict";
  const PRJ = (window.PRJ = window.PRJ || {});

  const ARM_NAMES = ["omx_pick", "omx_pack"];
  const GRIPPER_MAX_M = 0.06;
  const GRIPPER_OPEN_M = 0.056;
  const JOB_SEC = { omx_pick: 5, omx_pack: 6 }; // 폴백 키프레임 한 사이클
  const BELT_TRAVEL_SEC = 1.8; // fms_core FMSSimulator 의 벨트 이송 시간. 프레임에 진행률 필드는 없다
  const MAX_EXTRAPOLATE_SEC = 0.4; // 프레임이 끊기면 박스를 더 밀지 않는다
  const isObject = (v) => v !== null && typeof v === "object" && !Array.isArray(v);
  const isNumber = (v) => typeof v === "number" && Number.isFinite(v);
  const first = (...values) => values.find((v) => v !== undefined && v !== null);

  /** INTERFACES §5.2 필드명과 축약형(q, gripper_m, safe_pose, mode, busy)을 모두 받는다. 쓸 수 없으면 null. */
  function normalizeArm(raw) {
    if (!isObject(raw)) return null;
    const q = first(raw.joint_positions, raw.q);
    if (!Array.isArray(q) || q.length < 4 || !q.slice(0, 4).every(isNumber)) return null;
    const gripper = first(raw.gripper_width_m, raw.gripper_m);
    const idle = first(raw.skill_idle, typeof raw.busy === "boolean" ? !raw.busy : undefined);
    return {
      joint_positions: q.slice(0, 4),
      gripper_width_m: isNumber(gripper) ? Math.min(GRIPPER_MAX_M, Math.max(0, gripper)) : GRIPPER_OPEN_M,
      safe_pose_verified: first(raw.safe_pose_verified, raw.safe_pose),
      skill_idle: idle,
      active_mode: first(raw.active_mode, raw.mode, ""),
      workspace_locked: !!raw.workspace_locked,
    };
  }

  /** arms 가 없는 프레임은 로봇·주문 상태로 키프레임을 추정한다. motion(name, side, t) → [q1..q4, 폭] */
  function createArmTracker(motion, safePose) {
    const jobs = {};
    const poses = {};
    const safe = () => safePose.concat(GRIPPER_OPEN_M);
    function estimate(name, telemetry, dt, frozen) {
      const docked = name === "omx_pick" ? "DOCKED_PICK" : "DOCKED_PACK";
      const working = name === "omx_pick" ? "PICKING" : "PACKING";
      const robot = (telemetry.robots || []).find((r) => r.state === docked
        && (telemetry.orders || []).some((o) => o.robot_id === r.robot_id && o.state === working));
      // 정지 중에는 마지막 자세를 유지한다. 서버가 정지시킨 팔이 화면에서 움직이면 안 된다.
      if (!frozen) {
        if (!robot) delete jobs[name];
        else if (!jobs[name] || jobs[name].robot !== robot.robot_id) jobs[name] = { robot: robot.robot_id, elapsed: 0, side: robot.current_bay_id === "PICK_A" ? -1 : 1 };
        else jobs[name].elapsed += dt;
        const job = jobs[name];
        poses[name] = job ? motion(name, job.side, Math.min(1, job.elapsed / JOB_SEC[name])) : safe();
      }
      const pose = poses[name] || safe();
      const busy = !!jobs[name] && jobs[name].elapsed < JOB_SEC[name];
      return {
        joint_positions: pose.slice(0, 4), gripper_width_m: pose[4], safe_pose_verified: undefined, skill_idle: !busy,
        active_mode: "", workspace_locked: false, source: "estimated",
      };
    }
    return {
      resolve(telemetry, dt, frozen) {
        const out = {};
        for (const name of ARM_NAMES) {
          const real = normalizeArm((telemetry.arms || {})[name]);
          if (real) {
            delete jobs[name];
            poses[name] = real.joint_positions.concat(real.gripper_width_m);
            out[name] = Object.assign(real, { source: "server" });
          } else out[name] = estimate(name, telemetry, dt, frozen);
        }
        return out;
      },
    };
  }

  /** 2~5Hz conveyor 프레임 사이를 보간해 벨트 위 박스 위치(0~1, 없으면 null)를 돌려준다. */
  function createParcelTracker() {
    let progress = null;
    let reported = null;
    let extra = 0;
    return (conveyor, dt) => {
      const c = conveyor || {};
      const elapsed = isNumber(c.running_elapsed_sec) ? c.running_elapsed_sec : 0;
      if (c.exit_detected) progress = 1;
      else if (c.state === "RUNNING") {
        extra = elapsed === reported ? Math.min(MAX_EXTRAPOLATE_SEC, extra + dt) : 0;
        reported = elapsed;
        progress = Math.min(1, (elapsed + extra) / BELT_TRAVEL_SEC);
      } else if (c.state === "ESTOP" || c.state === "FAULT") {
        if (progress === null && (c.active_order_id || c.entry_detected)) progress = Math.min(1, elapsed / BELT_TRAVEL_SEC);
      } else progress = c.entry_detected ? 0 : null;
      return progress;
    };
  }

  const NODE_PREFIX = { watchdog: "Watchdog 만료", heartbeat: "하트비트 비정상", conveyor: "컨베이어", hardware: "하드웨어 E-Stop" };

  /** active_faults·wait_clear_blocks 원소(문자열 또는 객체)를 사람이 읽는 한 줄로. */
  function formatFault(entry) {
    if (entry === null || entry === undefined || entry === "") return "알 수 없는 항목";
    if (Array.isArray(entry)) return entry.map(formatFault).join(" · ");
    if (isObject(entry)) {
      const code = first(entry.fault_code, entry.code, entry.source, entry.node);
      const staging = first(entry.staging_cell, entry.staging_cell_id);
      const place = [first(entry.bay_id, entry.cell_id, entry.target_id), staging].filter(Boolean).join("→");
      const where = [entry.robot_id, place].filter(Boolean).join(" @ ");
      const reason = first(entry.reason, entry.message, entry.detail);
      const parts = [where, code === undefined ? "" : formatFault(String(code)), reason === undefined ? "" : String(reason)].filter(Boolean);
      return parts.length ? parts.join(" · ") : JSON.stringify(entry);
    }
    const text = String(entry);
    const scenario = ((PRJ.faults && PRJ.faults.SCENARIOS) || []).find((s) => text.includes(s.fault_code));
    if (scenario) return scenario.id + " " + scenario.label + (text === scenario.fault_code ? "" : " (" + text + ")");
    const match = /^(watchdog|heartbeat|conveyor|hardware):(.+)$/.exec(text);
    return match ? NODE_PREFIX[match[1]] + " (" + match[2] + ")" : text;
  }

  /** 서버가 FaultCode 대신 원인 이름으로 보고하는 지속 장애. */
  const SOURCE_CODES = { "conveyor:timeout": "M4_CONVEYOR_JAM" };

  /** 장애 버튼 강조·해제 토글용: 항목들에 들어 있는 FaultCode 집합. */
  function faultCodes(entries) {
    const codes = new Set();
    for (const entry of entries) {
      const text = isObject(entry) ? JSON.stringify(entry) : String(entry);
      for (const s of PRJ.faults.SCENARIOS) if (text.includes(s.fault_code)) codes.add(s.fault_code);
      if (SOURCE_CODES[text]) codes.add(SOURCE_CODES[text]);
    }
    return codes;
  }

  // ------------------------------------------------------------------ 2단계 멀티플릿 오버레이·KPI
  const RESERVABLE = ["PICK_A", "PICK_B", "WAIT_PACK", "PACK_A", "CHG_1", "CHG_2", "CHG_3"];
  const ODOM_BLIND_M = 0.22; // 베이 정지점까지 남은 거리. 이하는 마커가 시야를 벗어나 odom 직진
  const nodeOf = (id) => PRJ.warehouse.LAYOUT.bays[id] || PRJ.warehouse.LAYOUT.cells[id] || null;

  /** 경로 원소: cell_id 문자열, {cell_id|cell}, {x, y}, [x, y]. 해석할 수 없으면 null. */
  function waypoint(raw) {
    if (typeof raw === "string") {
      const node = nodeOf(raw);
      return node && { x: node.x, y: node.y, cell: raw };
    }
    if (Array.isArray(raw)) return isNumber(raw[0]) && isNumber(raw[1]) ? { x: raw[0], y: raw[1], cell: "" } : waypoint(raw[0]);
    if (!isObject(raw)) return null;
    const cell = first(raw.cell_id, raw.cell, "");
    if (isNumber(raw.x) && isNumber(raw.y)) return { x: raw.x, y: raw.y, cell };
    return cell ? waypoint(String(cell)) : null;
  }

  /** 로봇 현재 위치에서 남은 웨이포인트까지. 대기 반복과 이미 지나친 앞부분은 버린다. */
  function remainingPath(pose, raw) {
    const points = [];
    for (const item of Array.isArray(raw) ? raw : []) {
      const point = waypoint(item);
      const prev = points[points.length - 1];
      if (point && (!prev || Math.hypot(point.x - prev.x, point.y - prev.y) > 1e-3)) points.push(point);
    }
    while (points.length) {
      const [a, b] = points;
      if (Math.hypot(pose.x - a.x, pose.y - a.y) < 0.03) { points.shift(); continue; }
      if (!b) break;
      const dx = b.x - a.x;
      const dy = b.y - a.y;
      const along = ((pose.x - a.x) * dx + (pose.y - a.y) * dy) / (dx * dx + dy * dy);
      const off = Math.abs((pose.x - a.x) * dy - (pose.y - a.y) * dx) / Math.hypot(dx, dy);
      if (along > 0 && off < 0.15) points.shift();
      else break;
    }
    return points.length ? [{ x: pose.x, y: pose.y, cell: "" }].concat(points) : [];
  }

  /** {bay: robot} · {bay: {robot_id}} · [{bay_id, robot_id}] 를 {bay: robot} 로. */
  function normalizeReservations(raw) {
    const out = {};
    const entries = Array.isArray(raw) ? raw.filter(isObject).map((e) => [first(e.bay_id, e.cell_id), e])
      : isObject(raw) ? Object.entries(raw) : [];
    for (const [bay, value] of entries) {
      const robot = isObject(value) ? first(value.robot_id, value.owner_robot_id) : value;
      if (RESERVABLE.includes(bay) && typeof robot === "string" && robot) out[bay] = robot;
    }
    return out;
  }

  /** DOCKING·UNDOCKING 로봇이 보고 있는 베이. */
  function dockBay(robot, path, reservations) {
    const bays = PRJ.warehouse.LAYOUT.bays;
    if (bays[robot.current_bay_id] && robot.state === "UNDOCKING") return robot.current_bay_id;
    // 마커는 베이 정면 축 위에 있으므로, 축에서 벗어난 거리가 가장 작은 가까운 베이를 고른다.
    let best = null;
    let score = Infinity;
    const hinted = new Set(Object.keys(reservations).filter((id) => reservations[id] === robot.robot_id));
    if (path.length) hinted.add(path[path.length - 1].cell);
    for (const [id, bay] of Object.entries(bays)) {
      const dx = bay.x - robot.pose.x;
      const dy = bay.y - robot.pose.y;
      const distance = Math.hypot(dx, dy);
      if (distance > 0.9) continue;
      const value = distance + 2 * Math.abs(dx * Math.sin(bay.heading) - dy * Math.cos(bay.heading)) - (hinted.has(id) ? 1 : 0);
      if (value < score) { score = value; best = id; }
    }
    return best;
  }

  /** 렌더러가 그릴 2단계 오버레이: 경로, 도킹 빔, 베이 예약, 출차 대기. */
  function overlayModel(world) {
    const reservations = normalizeReservations(world.bay_reservations);
    const planned = isObject(world.planned_paths) ? world.planned_paths : {};
    const model = { paths: {}, beams: {}, reservations, waitClear: [] };
    for (const robot of world.robots || []) {
      const raw = planned[robot.robot_id];
      const path = remainingPath(robot.pose, Array.isArray(raw) ? raw : isObject(raw) ? raw.cells || raw.path : []);
      if (path.length > 1) model.paths[robot.robot_id] = path;
      if (robot.state === "WAIT_CLEAR") model.waitClear.push(robot.robot_id);
      if (robot.state !== "DOCKING" && robot.state !== "UNDOCKING") continue;
      const id = dockBay(robot, path, reservations);
      if (!id) continue;
      const bay = nodeOf(id);
      const ux = Math.cos(bay.heading);
      const uy = Math.sin(bay.heading);
      const remaining = (bay.x - robot.pose.x) * ux + (bay.y - robot.pose.y) * uy;
      const marker = PRJ.warehouse.LAYOUT.markerPose[id];
      const from = { x: robot.pose.x, y: robot.pose.y };
      const knee = { x: bay.x - ODOM_BLIND_M * ux, y: bay.y - ODOM_BLIND_M * uy };
      const servo = remaining > ODOM_BLIND_M;
      model.beams[robot.robot_id] = {
        bay: id, remaining, phase: servo ? "servo" : "odom",
        segments: servo ? [{ kind: "servo", from, to: knee }, { kind: "odom", from: knee, to: marker }]
          : [{ kind: "odom", from, to: marker }],
      };
    }
    return model;
  }

  /** fleet_kpis 를 화면 값으로. 서버가 주지 않은 값은 null 로 두고 지어내지 않는다. */
  function normalizeKpis(fleet, kpi) {
    const f = isObject(fleet) ? fleet : {};
    const k = isObject(kpi) ? kpi : {};
    const num = (...values) => { const v = values.find(isNumber); return v === undefined ? null : v; };
    const scaled = (value, factor) => (isNumber(value) ? value * factor : null);
    // 앞 이름이 게이트웨이(FMSSimulator.build_telemetry_tick), 뒤는 오프라인 프리뷰.
    return {
      completed: num(f.completed_orders, f.orders_completed, k.orders_completed),
      failed: num(f.failed_orders, f.orders_failed, k.orders_failed),
      throughput: num(f.orders_per_min, f.throughput_orders_per_min),
      chain: num(f.chain_dispatches, f.chain_dispatch_count),
      collisions: num(f.obb_collisions, k.collisions),
      clearanceCm: scaled(num(f.min_inter_robot_clearance_m), 100),
      deadlocks: num(f.deadlocks_30s, f.deadlocks, k.deadlocks),
      dockCm: scaled(num(f.max_dock_euclidean_m, f.max_dock_err_m), 100),
      dockDeg: num(f.max_dock_yaw_deg, scaled(f.max_dock_yaw_err_rad, 180 / Math.PI)),
      // 서버가 "아직 복구 없음"(null)으로 보낸 값을 평균 0 초로 바꿔 보이지 않는다.
      mttr: "last_mttr_sec" in f ? num(f.last_mttr_sec) : num(k.avg_mttr_sec),
    };
  }

  /** 두 차체(OBB) 간격(m). 분리축 정리이며 음수면 겹침. */
  function bodyClearance(a, b) {
    const { robot_length_m: l, robot_width_m: w } = PRJ.warehouse.LAYOUT.geometry;
    const corners = (p) => [[l, w], [-l, w], [-l, -w], [l, -w]].map(([dx, dy]) => [
      p.x + (dx * Math.cos(p.yaw) - dy * Math.sin(p.yaw)) / 2, p.y + (dx * Math.sin(p.yaw) + dy * Math.cos(p.yaw)) / 2]);
    const ca = corners(a);
    const cb = corners(b);
    let best = -Infinity;
    for (const pose of [a, b]) {
      for (const angle of [pose.yaw, pose.yaw + Math.PI / 2]) {
        const project = (c) => c.map(([x, y]) => x * Math.cos(angle) + y * Math.sin(angle));
        const pa = project(ca);
        const pb = project(cb);
        best = Math.max(best, Math.min(...pb) - Math.max(...pa), Math.min(...pa) - Math.max(...pb));
      }
    }
    return best;
  }

  PRJ.live = {
    ARM_NAMES, RESERVABLE, normalizeArm, createArmTracker, createParcelTracker, formatFault, faultCodes,
    overlayModel, remainingPath, normalizeReservations, normalizeKpis, bodyClearance,
  };
})();
