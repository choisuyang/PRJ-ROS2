/* 3D 창고 뷰어. Three.js(CDN) 를 우선 쓰고, 로드나 WebGL 생성에 실패하면 Canvas 2.5D 로 그린다.
 * 좌표는 map 프레임(m), cell_id 와 값은 docs/INTERFACES.md §1.2 정준 좌표표를 따른다. */
(function () {
  "use strict";
  const PRJ = (window.PRJ = window.PRJ || {});
  const THREE_URL = "https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js";
  const DEG = Math.PI / 180;

  // 확정 동결 치수. 아래 두 마커 사이는 순수 JSON 이어야 한다 (테스트가 간섭을 계산한다).
  const GEOMETRY = /* GEOMETRY-BEGIN */ {
    "robot_length_m": 0.281,
    "robot_width_m": 0.306,
    "tray_offset_m": 0.08,
    "pick_tray_radius_m": 0.27,
    "pick_angle_deg": 52.5,
    "pack_tray_radius_m": 0.25,
    "safe_pose_rad": [0.0, -1.05, 0.35, 0.70]
  } /* GEOMETRY-END */;
  const ROBOT_L = GEOMETRY.robot_length_m;
  const ROBOT_W = GEOMETRY.robot_width_m;

  const CELL = 0.8;

  // 정준 좌표 [x, y, yaw]. 아래 두 마커 사이는 순수 JSON 이어야 한다.
  const CANONICAL = /* CELLS-BEGIN */ {
    "CHG_1": [0.00, 1.60, 3.1416],
    "CHG_2": [0.00, 0.80, 3.1416],
    "CHG_3": [0.00, 0.00, 3.1416],
    "STAGE_PICK_A": [0.846, 2.172, 0.6545],
    "STAGE_PICK_B": [2.354, 2.172, 2.4871],
    "PICK_A": [1.322, 2.537, 0.6545],
    "PICK_B": [1.878, 2.537, 2.4871],
    "WAIT_PACK": [3.200, 1.600, -1.5708],
    "STAGE_PACK": [3.050, 0.800, 0.0],
    "PACK_A": [3.670, 0.800, 0.0]
  } /* CELLS-END */;
  const MARKERS = { CHG_1: 1, CHG_2: 2, CHG_3: 3, PICK_A: 11, PICK_B: 12, PACK_A: 21 };
  const at = (id) => ({ id, x: CANONICAL[id][0], y: CANONICAL[id][1], heading: CANONICAL[id][2] });

  const cells = {};
  for (let c = 0; c < 3; c += 1) {
    for (let r = 0; r < 3; r += 1) {
      const id = "CORR_" + c + "_" + r;
      cells[id] = { id, x: 0.8 + c * CELL, y: r * CELL, size: CELL };
    }
  }
  for (const id of ["STAGE_PICK_A", "STAGE_PICK_B", "WAIT_PACK", "STAGE_PACK"]) cells[id] = Object.assign(at(id), { size: 0.46 });
  const bays = {};
  for (const id of Object.keys(MARKERS)) bays[id] = Object.assign(at(id), { marker: MARKERS[id] });

  const PICK_RADIUS = GEOMETRY.pick_tray_radius_m;
  const PICK_ANGLE = GEOMETRY.pick_angle_deg * DEG;
  // base_footprint → tray_center_frame 전방 오프셋
  const TRAY_OFFSET = GEOMETRY.tray_offset_m;
  const PICK_BASE = { x: 1.6, y: 2.75 };
  const PACK_BASE = { x: 4.0, y: 0.8 };

  // ArUco 보드 위치: 각 베이의 정면(광축) 연장선 위.
  const markerPose = {};
  for (const [id, bay] of Object.entries(bays)) {
    const reach = id.startsWith("CHG") ? 0.4 : id === "PACK_A" ? 0.25 : 0.22;
    markerPose[id] = { x: bay.x + reach * Math.cos(bay.heading), y: bay.y + reach * Math.sin(bay.heading), h: id.startsWith("CHG") ? 0.24 : 0.1 };
  }
  const BEAM_COLORS = { servo: "#22c55e", odom: "#3b82f6" };

  const LAYOUT = {
    markerPose,
    geometry: GEOMETRY,
    cell: CELL,
    cells,
    bays,
    // mountYaw: INTERFACES §1.3 에 따라 팔 +X 는 작업 대칭축 대비 90° 돌려 장착한다.
    arms: {
      omx_pick: { x: PICK_BASE.x, y: PICK_BASE.y, mountYaw: 0, radius: PICK_RADIUS },
      omx_pack: { x: PACK_BASE.x, y: PACK_BASE.y, mountYaw: 90 * DEG, radius: GEOMETRY.pack_tray_radius_m },
    },
    conveyor: { x0: PACK_BASE.x + 0.25, x1: PACK_BASE.x + 1.35, y: PACK_BASE.y, width: 0.2, height: 0.16 },
    jig: [-0.12, 0, 0.12].map((dx) => ({ x: PICK_BASE.x + dx, y: PICK_BASE.y + 0.22 })),
    driftMarker: { x: PACK_BASE.x - 0.03, y: PACK_BASE.y + 0.2 },
    bounds: { minX: -0.6, maxX: 5.55, minY: -0.55, maxY: 3.25 },
  };

  const ROBOT_COLORS = { tb3_1: "#38bdf8", tb3_2: "#f59e0b", tb3_3: "#a78bfa" };
  const ITEM_COLORS = { RED: "#ef4444", BLUE: "#3b82f6", GREEN: "#22c55e" };
  const colorOf = (id) => ROBOT_COLORS[id] || "#f43f5e";
  const BELT_TINT = { ESTOP: "#fbbf24", FAULT: "#f87171" };
  const BELT_FILL = { RUNNING: "#4b5563", ESTOP: "#78350f", FAULT: "#7f1d1d" };

  // 표시용 OMX 순기구학: [수평거리, 높이] 점열. joint2~4 는 + 가 앞으로 숙이는 방향이고,
  // joint2=0 일 때 상박은 URDF 링크 오프셋(0.024, 0.128)만큼 앞으로 기울어 있다.
  const PEDESTAL = 0.18;
  const SHOULDER_OFFSET = Math.atan2(0.024, 0.128);
  function armChain(q) {
    const a2 = (q[1] || 0) + SHOULDER_OFFSET;
    const a3 = (q[1] || 0) + Math.PI / 2 + (q[2] || 0);
    const a4 = a3 + (q[3] || 0);
    const points = [[0, PEDESTAL], [0, PEDESTAL + 0.077]];
    for (const [angle, length] of [[a2, 0.13], [a3, 0.124], [a4, 0.126]]) {
      const [d, h] = points[points.length - 1];
      points.push([d + length * Math.sin(angle), h + length * Math.cos(angle)]);
    }
    return points;
  }

  const robotLabel = (r) => r.robot_id + " · " + r.state + " · " + Math.round(r.battery_soc * 100) + "%";

  /** 5Hz 텔레메트리를 60fps 로 부드럽게 따라가기 위한 포즈 보간. */
  function smoother() {
    const poses = new Map();
    return (robot, dt) => {
      const target = robot.pose;
      const current = poses.get(robot.robot_id);
      if (!current || Math.hypot(target.x - current.x, target.y - current.y) > 1.0) {
        const snapped = { x: target.x, y: target.y, yaw: target.yaw };
        poses.set(robot.robot_id, snapped);
        return snapped;
      }
      const k = 1 - Math.exp(-dt * 14);
      current.x += (target.x - current.x) * k;
      current.y += (target.y - current.y) * k;
      current.yaw += Math.atan2(Math.sin(target.yaw - current.yaw), Math.cos(target.yaw - current.yaw)) * k;
      return current;
    };
  }

  /** 팔 관절·그리퍼 보간. 첫 프레임은 즉시 맞춘다. */
  function armSmoother() {
    const poses = new Map();
    const smooth = (name, state, dt) => {
      const q = state.joint_positions || GEOMETRY.safe_pose_rad;
      const width = state.gripper_width_m ?? 0.056;
      const current = poses.get(name);
      if (!current) {
        const snapped = { joint_positions: q.slice(0, 4), gripper_width_m: width };
        poses.set(name, snapped);
        return snapped;
      }
      const k = 1 - Math.exp(-dt * 12);
      current.joint_positions = current.joint_positions.map((v, i) => v + (q[i] - v) * k);
      current.gripper_width_m += (width - current.gripper_width_m) * k;
      return current;
    };
    smooth.get = (name) => poses.get(name) || null;
    return smooth;
  }

  // ------------------------------------------------------------------ Three.js
  function createThreeView(THREE, host) {
    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    host.appendChild(renderer.domElement);
    const scene = new THREE.Scene();
    scene.background = new THREE.Color("#0b1220");
    const camera = new THREE.PerspectiveCamera(45, 1, 0.05, 60);
    scene.add(new THREE.HemisphereLight("#dbeafe", "#1e293b", 1.6));
    const sun = new THREE.DirectionalLight("#ffffff", 1.4);
    sun.position.set(2, 5, 3);
    scene.add(sun);

    const v = (x, y, h) => new THREE.Vector3(x, h, -y); // map → three
    const mat = (color, extra) => new THREE.MeshStandardMaterial(Object.assign({ color, roughness: 0.7 }, extra));
    const mesh = (geometry, material, parent, position) => {
      const m = new THREE.Mesh(geometry, material);
      if (position) m.position.copy(position);
      (parent || scene).add(m);
      return m;
    };
    const box = (w, h, d, color, parent, position) => mesh(new THREE.BoxGeometry(w, h, d), mat(color), parent, position);
    const line = (points, color, parent) => {
      const l = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), new THREE.LineBasicMaterial({ color }));
      (parent || scene).add(l);
      return l;
    };

    function textTexture(text, background, foreground, width) {
      const canvas = document.createElement("canvas");
      canvas.width = width || 256;
      canvas.height = 64;
      const ctx = canvas.getContext("2d");
      ctx.fillStyle = background;
      ctx.fillRect(0, 0, canvas.width, canvas.height);
      ctx.fillStyle = foreground;
      ctx.font = "bold 28px system-ui, sans-serif";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(text, canvas.width / 2, 34);
      const texture = new THREE.CanvasTexture(canvas);
      texture.colorSpace = THREE.SRGBColorSpace;
      return texture;
    }
    function label(text, position, scale) {
      const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: textTexture(text, "rgba(15,23,42,0.85)", "#e2e8f0") }));
      sprite.scale.set(0.46 * (scale || 1), 0.115 * (scale || 1), 1);
      sprite.position.copy(position);
      scene.add(sprite);
      return sprite;
    }
    function marker(id, x, y, h, yaw) {
      const canvas = document.createElement("canvas");
      canvas.width = canvas.height = 60;
      const ctx = canvas.getContext("2d");
      ctx.fillStyle = "#fff";
      ctx.fillRect(0, 0, 60, 60);
      ctx.fillStyle = "#000";
      ctx.fillRect(6, 6, 48, 48);
      ctx.fillStyle = "#fff";
      // ID 를 구분하기 위한 장식 패턴이며 실제 DICT_4X4_50 비트열이 아니다.
      for (let i = 0; i < 16; i += 1) if ((id * 2654435761 >>> i) & 1) ctx.fillRect(14 + (i % 4) * 8, 14 + Math.floor(i / 4) * 8, 8, 8);
      const plane = mesh(new THREE.PlaneGeometry(0.14, 0.14), new THREE.MeshBasicMaterial({ map: new THREE.CanvasTexture(canvas), side: THREE.DoubleSide }), scene, v(x, y, h));
      plane.rotation.y = yaw;
      label("ID " + String(id).padStart(2, "0"), v(x, y, h + 0.13), 0.55);
    }

    // 바닥 + 셀 + Lock 오버레이
    const b = LAYOUT.bounds;
    box(b.maxX - b.minX, 0.02, b.maxY - b.minY, "#1e293b", scene, v((b.minX + b.maxX) / 2, (b.minY + b.maxY) / 2, -0.011));
    const overlays = {};
    for (const cell of Object.values(LAYOUT.cells)) {
      const h = cell.size / 2 - 0.01;
      line([[-h, -h], [h, -h], [h, h], [-h, h], [-h, -h]].map(([dx, dy]) => v(cell.x + dx, cell.y + dy, 0.003)),
        cell.id === "WAIT_PACK" ? "#facc15" : "#475569");
      const overlay = mesh(new THREE.PlaneGeometry(cell.size - 0.06, cell.size - 0.06),
        new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.32, depthWrite: false }), scene, v(cell.x, cell.y, 0.004));
      overlay.rotation.x = -Math.PI / 2;
      overlay.visible = false;
      overlays[cell.id] = overlay;
    }
    label("대기 스테이징", v(cells.WAIT_PACK.x, cells.WAIT_PACK.y + 0.3, 0.08));

    for (const [id, bay] of Object.entries(LAYOUT.bays)) {
      const pad = mesh(new THREE.RingGeometry(0.1, 0.125, 28), new THREE.MeshBasicMaterial({ color: "#94a3b8", side: THREE.DoubleSide }), scene, v(bay.x, bay.y, 0.006));
      pad.rotation.x = -Math.PI / 2;
      if (id.startsWith("CHG")) {
        marker(bay.marker, markerPose[id].x, markerPose[id].y, markerPose[id].h, Math.PI / 2);
        box(0.04, 0.12, 0.2, "#16a34a", scene, v(bay.x - 0.34, bay.y, 0.06));
      }
    }
    // 픽업·패킹 마커 보드: 도킹 로봇의 전면 카메라가 보는 OMX 단상 쪽
    for (const id of ["PICK_A", "PICK_B", "PACK_A"]) {
      const bay = LAYOUT.bays[id];
      marker(bay.marker, markerPose[id].x, markerPose[id].y, markerPose[id].h, bay.heading + Math.PI / 2);
    }
    marker(90, LAYOUT.driftMarker.x, LAYOUT.driftMarker.y, 0.19, 0);

    // 부채꼴 작업 반경 (±52.5°)
    const arc = [v(PICK_BASE.x, PICK_BASE.y, 0.008)];
    for (let i = 0; i <= 20; i += 1) {
      const a = -90 * DEG - PICK_ANGLE + (i / 20) * 2 * PICK_ANGLE;
      arc.push(v(PICK_BASE.x + PICK_RADIUS * Math.cos(a), PICK_BASE.y + PICK_RADIUS * Math.sin(a), 0.008));
    }
    arc.push(arc[0]);
    line(arc, "#f472b6");
    box(0.38, 0.14, 0.1, "#64748b", scene, v(PICK_BASE.x, LAYOUT.jig[0].y, 0.07));
    LAYOUT.jig.forEach((p, i) => mesh(new THREE.CylinderGeometry(0.024, 0.024, 0.07, 16), mat(Object.values(ITEM_COLORS)[i]), scene, v(p.x, p.y, 0.155)));
    label("OMX #1 /omx_pick", v(PICK_BASE.x, PICK_BASE.y + 0.1, 0.72), 1.2);
    label("OMX #2 /omx_pack", v(LAYOUT.arms.omx_pack.x, LAYOUT.arms.omx_pack.y, 0.8), 1.2);

    function buildArm(spec) {
      box(0.14, PEDESTAL, 0.14, "#334155", scene, v(spec.x, spec.y, PEDESTAL / 2));
      const reach = mesh(new THREE.RingGeometry(0.22, 0.3, 48), new THREE.MeshBasicMaterial({ color: "#38bdf8", transparent: true, opacity: 0.14, side: THREE.DoubleSide, depthWrite: false }), scene, v(spec.x, spec.y, 0.01));
      reach.rotation.x = -Math.PI / 2;
      const yawGroup = new THREE.Group();
      yawGroup.position.copy(v(spec.x, spec.y, 0));
      scene.add(yawGroup);
      const links = [0, 1, 2, 3].map((i) => mesh(new THREE.CylinderGeometry(0.018, 0.018, 1, 10), mat(i % 2 ? "#e2e8f0" : "#94a3b8"), yawGroup));
      const joints = [1, 2, 3].map(() => mesh(new THREE.SphereGeometry(0.028, 12, 10), mat("#0f172a"), yawGroup));
      const hand = new THREE.Group();
      yawGroup.add(hand);
      const fingers = [-1, 1].map((s) => box(0.012, 0.05, 0.012, "#f8fafc", hand, new THREE.Vector3(0, 0, s * 0.029)));
      const up = new THREE.Vector3(0, 1, 0);
      return {
        yawGroup, hand,
        update(state) {
          const q = state.joint_positions;
          yawGroup.rotation.y = spec.mountYaw + (q[0] || 0);
          const points = armChain(q).map(([d, h]) => new THREE.Vector3(d, h, 0));
          links.forEach((link, i) => {
            const direction = points[i + 1].clone().sub(points[i]);
            link.scale.y = direction.length();
            link.position.copy(points[i]).addScaledVector(direction, 0.5);
            link.quaternion.setFromUnitVectors(up, direction.normalize());
          });
          joints.forEach((joint, i) => joint.position.copy(points[i + 1]));
          hand.position.copy(points[4]);
          const half = state.gripper_width_m / 2;
          fingers.forEach((f, i) => (f.position.z = (i ? 1 : -1) * half));
        },
      };
    }
    const arms = { omx_pick: buildArm(LAYOUT.arms.omx_pick), omx_pack: buildArm(LAYOUT.arms.omx_pack) };

    function frustum(length, half, color, parent) {
      const o = new THREE.Vector3(0, 0, 0);
      const c = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([i, j]) => new THREE.Vector3(i * half, -length, j * half * 0.75));
      line([o, c[0], c[1], o, c[2], c[3], o, c[1], c[2], c[3], c[0]], color, parent);
    }
    const overhead = new THREE.Group();
    overhead.position.copy(v(bays.PACK_A.x + TRAY_OFFSET + 0.08, bays.PACK_A.y + 0.04, 0.72));
    scene.add(overhead);
    box(0.06, 0.04, 0.04, "#111827", overhead);
    frustum(0.52, 0.24, "#22d3ee", overhead);
    frustum(0.13, 0.07, "#f472b6", arms.omx_pack.hand);

    // 컨베이어 + 포토센서
    const conv = LAYOUT.conveyor;
    const length = conv.x1 - conv.x0;
    const midX = (conv.x0 + conv.x1) / 2;
    box(length, conv.height - 0.02, conv.width + 0.04, "#475569", scene, v(midX, conv.y, (conv.height - 0.02) / 2));
    const stripes = document.createElement("canvas");
    stripes.width = 64;
    stripes.height = 16;
    const sctx = stripes.getContext("2d");
    sctx.fillStyle = "#111827";
    sctx.fillRect(0, 0, 64, 16);
    sctx.fillStyle = "#6b7280";
    sctx.fillRect(0, 0, 10, 16);
    const beltTexture = new THREE.CanvasTexture(stripes);
    beltTexture.wrapS = THREE.RepeatWrapping;
    beltTexture.repeat.set(8, 1);
    const belt = mesh(new THREE.PlaneGeometry(length, conv.width), new THREE.MeshBasicMaterial({ map: beltTexture }), scene, v(midX, conv.y, conv.height - 0.008));
    belt.rotation.x = -Math.PI / 2;
    const leds = [conv.x0 + 0.1, conv.x1 - 0.08].map((x, i) => {
      box(0.02, 0.1, 0.02, "#cbd5e1", scene, v(x, conv.y + conv.width / 2 + 0.04, conv.height + 0.03));
      label(i ? "출구" : "입구", v(x, conv.y + conv.width / 2 + 0.04, conv.height + 0.19), 0.5);
      return mesh(new THREE.SphereGeometry(0.025, 12, 10), new THREE.MeshBasicMaterial({ color: "#334155" }), scene, v(x, conv.y + conv.width / 2 + 0.04, conv.height + 0.1));
    });
    const parcel = mesh(new THREE.CylinderGeometry(0.024, 0.024, 0.06, 16), mat("#ef4444"), scene);

    function buildRobot(id) {
      const group = new THREE.Group();
      scene.add(group);
      const body = new THREE.Group();
      group.add(body);
      box(ROBOT_L, 0.09, ROBOT_W - 0.03, "#1f2937", body, new THREE.Vector3(0, 0.07, 0));
      box(ROBOT_L, 0.015, ROBOT_W, colorOf(id), body, new THREE.Vector3(0, 0.12, 0));
      for (const side of [-1, 1]) {
        const wheel = mesh(new THREE.CylinderGeometry(0.033, 0.033, 0.02, 16), mat("#030712"), body, new THREE.Vector3(0.05, 0.033, side * (ROBOT_W / 2 - 0.01)));
        wheel.rotation.x = Math.PI / 2;
      }
      mesh(new THREE.CylinderGeometry(0.035, 0.035, 0.03, 20), mat("#111827"), body, new THREE.Vector3(-0.07, 0.145, 0));
      const ring = mesh(new THREE.RingGeometry(0.19, 0.198, 40), new THREE.MeshBasicMaterial({ color: colorOf(id), transparent: true, opacity: 0.5, side: THREE.DoubleSide }), body, new THREE.Vector3(-0.07, 0.15, 0));
      ring.rotation.x = -Math.PI / 2;
      for (const [x, z] of [[0.03, -0.08], [0.03, 0.08], [0.14, -0.08], [0.14, 0.08]]) box(0.012, 0.07, 0.012, "#9ca3af", body, new THREE.Vector3(x, 0.16, z));
      box(0.15, 0.012, 0.19, "#e5e7eb", group, new THREE.Vector3(TRAY_OFFSET, 0.214, 0));
      const cargo = mesh(new THREE.CylinderGeometry(0.024, 0.024, 0.06, 16), mat("#ef4444"), group, new THREE.Vector3(TRAY_OFFSET, 0.25, 0));
      const badge = new THREE.Sprite(new THREE.SpriteMaterial({ depthTest: false }));
      badge.scale.set(0.74, 0.093, 1);
      badge.position.y = 0.42;
      group.add(badge);
      const warn = new THREE.Sprite(new THREE.SpriteMaterial({ map: textTexture("⚠ WAIT_CLEAR", "#facc15", "#111827"), depthTest: false }));
      warn.position.y = 0.55;
      warn.visible = false;
      group.add(warn);
      return { group, ring, cargo, badge, warn, text: "" };
    }
    const robots = new Map();
    const smooth = smoother();
    const smoothArm = armSmoother();

    // ---------------------------------------------------------------- 2단계 오버레이
    const RIBBON_MAX = 48; // 세그먼트
    const RIBBON_HALF = 0.022;
    const paths = new Map();
    function buildPath(id) {
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(RIBBON_MAX * 18), 3));
      const ribbon = mesh(geometry, new THREE.MeshBasicMaterial({ color: colorOf(id), transparent: true, opacity: 0.8, side: THREE.DoubleSide, depthWrite: false }), scene);
      ribbon.frustumCulled = false;
      const goal = new THREE.Group();
      scene.add(goal);
      const ring = mesh(new THREE.RingGeometry(0.07, 0.1, 28), new THREE.MeshBasicMaterial({ color: colorOf(id), side: THREE.DoubleSide }), goal);
      ring.rotation.x = -Math.PI / 2;
      const pin = mesh(new THREE.ConeGeometry(0.045, 0.12, 12), mat(colorOf(id)), goal, new THREE.Vector3(0, 0.2, 0));
      pin.rotation.x = Math.PI;
      return { ribbon, goal, points: 0, end: null };
    }
    function drawPath(entry, points, height) {
      const attribute = entry.ribbon.geometry.getAttribute("position");
      let n = 0;
      const put = (x, y) => { const p = v(x, y, height); attribute.setXYZ(n, p.x, p.y, p.z); n += 1; };
      for (let i = 1; i < points.length && i <= RIBBON_MAX; i += 1) {
        const a = points[i - 1];
        const b = points[i];
        const length = Math.hypot(b.x - a.x, b.y - a.y) || 1;
        const nx = (-(b.y - a.y) / length) * RIBBON_HALF;
        const ny = ((b.x - a.x) / length) * RIBBON_HALF;
        put(a.x + nx, a.y + ny); put(a.x - nx, a.y - ny); put(b.x + nx, b.y + ny);
        put(b.x + nx, b.y + ny); put(a.x - nx, a.y - ny); put(b.x - nx, b.y - ny);
      }
      entry.ribbon.geometry.setDrawRange(0, n);
      attribute.needsUpdate = true;
      const last = points[points.length - 1];
      entry.goal.position.copy(v(last.x, last.y, height + 0.004));
      entry.points = points.length;
      entry.end = { x: last.x, y: last.y };
    }
    const beams = new Map();
    function buildBeam() {
      const up = new THREE.Vector3(0, 1, 0);
      const parts = {};
      for (const [kind, color] of Object.entries(BEAM_COLORS)) {
        parts[kind] = mesh(new THREE.CylinderGeometry(0.009, 0.009, 1, 8), new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.85 }), scene);
        parts[kind].visible = false;
      }
      return {
        parts,
        draw(segments) {
          for (const segment of segments) {
            const from = v(segment.from.x, segment.from.y, 0.1);
            const direction = v(segment.to.x, segment.to.y, 0.1).sub(from);
            const part = parts[segment.kind];
            part.visible = true;
            part.scale.y = direction.length();
            part.position.copy(from).addScaledVector(direction, 0.5);
            part.quaternion.setFromUnitVectors(up, direction.normalize());
          }
        },
      };
    }
    // ---------------------------------------------------------------- 3단계: Action Chunk 고스트 궤적 + HIL 링
    const GHOST_MAX = 16;
    const ghostGeometry = new THREE.BufferGeometry();
    ghostGeometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(GHOST_MAX * 3), 3));
    const ghostLine = new THREE.Line(ghostGeometry, new THREE.LineBasicMaterial({ color: "#22d3ee", transparent: true, opacity: 0.95 }));
    ghostLine.frustumCulled = false;
    ghostLine.visible = false;
    scene.add(ghostLine);
    const ghostDots = Array.from({ length: GHOST_MAX }, (_, i) => {
      const dot = mesh(new THREE.SphereGeometry(0.011, 10, 8), new THREE.MeshBasicMaterial({ color: "#67e8f9", transparent: true, opacity: 1 - (i / GHOST_MAX) * 0.7 }), scene);
      dot.visible = false;
      return dot;
    });
    const hilRings = [["#f59e0b", 0.16, 0.19], ["#d946ef", 0.21, 0.23]].map(([color, inner, outer]) => {
      const ring = mesh(new THREE.RingGeometry(inner, outer, 40), new THREE.MeshBasicMaterial({ color, side: THREE.DoubleSide }), scene,
        v(LAYOUT.arms.omx_pack.x, LAYOUT.arms.omx_pack.y, PEDESTAL + 0.012));
      ring.rotation.x = -Math.PI / 2;
      ring.visible = false;
      return ring;
    });
    function drawAct(act, clockSec) {
      const points = chunkPoints(act);
      const attribute = ghostGeometry.getAttribute("position");
      ghostDots.forEach((dot, i) => {
        dot.visible = i < points.length;
        if (!dot.visible) return;
        dot.position.copy(v(points[i][0], points[i][1], points[i][2]));
        attribute.setXYZ(i, dot.position.x, dot.position.y, dot.position.z);
      });
      ghostGeometry.setDrawRange(0, Math.min(points.length, GHOST_MAX));
      attribute.needsUpdate = true;
      ghostLine.visible = points.length > 1;
      const hil = !!(act && act.hil_intervention_active);
      hilRings.forEach((ring, i) => {
        ring.visible = hil;
        const s = 1 + 0.08 * Math.sin(clockSec * 8 + i * 2);
        ring.scale.set(s, s, 1);
      });
    }

    const reservationViews = {};
    for (const id of PRJ.live.RESERVABLE) {
      const node = LAYOUT.bays[id] || LAYOUT.cells[id];
      const ring = mesh(new THREE.RingGeometry(0.135, 0.17, 32), new THREE.MeshBasicMaterial({ side: THREE.DoubleSide, transparent: true, opacity: 0.9 }), scene, v(node.x, node.y, 0.007));
      ring.rotation.x = -Math.PI / 2;
      const tag = new THREE.Sprite(new THREE.SpriteMaterial());
      tag.scale.set(0.36, 0.09, 1);
      tag.position.copy(v(node.x, node.y - 0.2, 0.07));
      scene.add(tag);
      ring.visible = tag.visible = false;
      reservationViews[id] = { ring, tag, owner: "" };
    }
    function drawOverlay(model, clockSec) {
      for (const entry of paths.values()) entry.ribbon.visible = entry.goal.visible = false;
      for (const [id, points] of Object.entries(model.paths)) {
        if (!paths.has(id)) paths.set(id, buildPath(id));
        const entry = paths.get(id);
        entry.ribbon.visible = entry.goal.visible = true;
        drawPath(entry, points, 0.01 + 0.004 * (Number(id.slice(-1)) % 4 || 0)); // 겹치는 구간의 z-fighting 방지
      }
      for (const beam of beams.values()) for (const part of Object.values(beam.parts)) part.visible = false;
      for (const [id, spec] of Object.entries(model.beams)) {
        if (!beams.has(id)) beams.set(id, buildBeam());
        beams.get(id).draw(spec.segments);
      }
      for (const [bay, view] of Object.entries(reservationViews)) {
        const owner = model.reservations[bay] || "";
        view.ring.visible = view.tag.visible = !!owner;
        if (!owner || view.owner === owner) continue;
        view.owner = owner;
        view.ring.material.color.set(colorOf(owner));
        if (view.tag.material.map) view.tag.material.map.dispose();
        view.tag.material.map = textTexture("예약 " + owner, "rgba(15,23,42,0.9)", colorOf(owner));
        view.tag.material.needsUpdate = true;
      }
      for (const [id, view] of robots) {
        view.warn.visible = view.group.visible && model.waitClear.includes(id);
        const s = 1 + 0.12 * Math.sin(clockSec * 6);
        view.warn.scale.set(0.5 * s, 0.125 * s, 1);
      }
    }
    /** 장면에 실제로 보이는 객체 기준의 오버레이 상태 (검증용). */
    function overlayState() {
      const state = { paths: {}, beams: {}, reservations: {}, waitClear: [] };
      for (const [id, e] of paths) {
        if (e.ribbon.visible) state.paths[id] = { points: e.points, vertices: e.ribbon.geometry.drawRange.count, color: "#" + e.ribbon.material.color.getHexString(), goal: e.end };
      }
      for (const [id, beam] of beams) {
        const kinds = Object.keys(beam.parts).filter((kind) => beam.parts[kind].visible);
        if (kinds.length) state.beams[id] = kinds;
      }
      for (const [bay, view] of Object.entries(reservationViews)) if (view.ring.visible) state.reservations[bay] = view.owner;
      for (const [id, view] of robots) if (view.warn.visible) state.waitClear.push(id);
      return state;
    }

    const orbit = { azimuth: 0, polar: 48 * DEG, distance: 7.0, target: v(2.5, 1.3, 0) };
    const placeCamera = () => {
      const { azimuth, polar, distance, target } = orbit;
      camera.position.set(
        target.x + distance * Math.sin(polar) * Math.sin(azimuth),
        target.y + distance * Math.cos(polar),
        target.z + distance * Math.sin(polar) * Math.cos(azimuth));
      camera.lookAt(target);
    };
    const canvas = renderer.domElement;
    let drag = null;
    canvas.addEventListener("pointerdown", (e) => {
      drag = { x: e.clientX, y: e.clientY, pan: e.button === 2 || e.shiftKey };
      canvas.setPointerCapture(e.pointerId);
    });
    canvas.addEventListener("pointerup", () => (drag = null));
    canvas.addEventListener("pointercancel", () => (drag = null));
    canvas.addEventListener("contextmenu", (e) => e.preventDefault());
    canvas.addEventListener("pointermove", (e) => {
      if (!drag) return;
      const dx = e.clientX - drag.x;
      const dy = e.clientY - drag.y;
      drag.x = e.clientX;
      drag.y = e.clientY;
      if (drag.pan) {
        const k = orbit.distance * 0.0015;
        orbit.target.x -= (dx * Math.cos(orbit.azimuth) + dy * Math.sin(orbit.azimuth)) * k;
        orbit.target.z -= (-dx * Math.sin(orbit.azimuth) + dy * Math.cos(orbit.azimuth)) * k;
      } else {
        orbit.azimuth -= dx * 0.006;
        orbit.polar = Math.min(85 * DEG, Math.max(0.5 * DEG, orbit.polar - dy * 0.006));
      }
    });
    canvas.addEventListener("wheel", (e) => {
      e.preventDefault();
      orbit.distance = Math.min(12, Math.max(1.2, orbit.distance * Math.exp(e.deltaY * 0.001)));
    }, { passive: false });

    let size = "";
    let clock = 0;
    return {
      kind: "webgl",
      canvas,
      armPose: (name) => smoothArm.get(name),
      overlayState,
      actVisual: () => ({ points: ghostDots.filter((d) => d.visible).length, line: ghostLine.visible, hil: hilRings[0].visible }),
      conveyorVisual: () => ({
        beltOffset: beltTexture.offset.x, tint: "#" + belt.material.color.getHexString(),
        entryLed: "#" + leds[0].material.color.getHexString(), exitLed: "#" + leds[1].material.color.getHexString(),
        parcelX: parcel.visible ? parcel.position.x : null,
      }),
      setView(name) {
        Object.assign(orbit, name === "top" ? { azimuth: 0, polar: 0.5 * DEG, distance: 6.8 } : { azimuth: 0, polar: 48 * DEG, distance: 7.0 });
        orbit.target.copy(v(2.5, 1.3, 0));
      },
      update(world, dt) {
        clock += dt;
        const w = host.clientWidth || 1;
        const h = host.clientHeight || 1;
        if (size !== w + "x" + h) {
          size = w + "x" + h;
          renderer.setSize(w, h);
          camera.aspect = w / h;
          // 세로로 좁은 화면에서도 가로 전체가 보이도록 화각을 넓힌다.
          camera.fov = Math.min(80, camera.aspect < 1.5 ? 45 * Math.min(1.8, 1.5 / camera.aspect) : 45);
          camera.updateProjectionMatrix();
        }
        for (const overlay of Object.values(overlays)) overlay.visible = false;
        for (const lock of world.cell_locks) {
          const overlay = overlays[lock.cell_id];
          if (!overlay || !(lock.occupied || lock.owner_robot_id || lock.workspace_locked)) continue;
          overlay.visible = true;
          overlay.material.color.set(lock.workspace_locked ? "#ef4444" : colorOf(lock.owner_robot_id));
        }
        for (const view of robots.values()) view.group.visible = false;
        for (const robot of world.robots) {
          if (!robots.has(robot.robot_id)) robots.set(robot.robot_id, buildRobot(robot.robot_id));
          const view = robots.get(robot.robot_id);
          view.group.visible = true;
          const pose = smooth(robot, dt);
          view.group.position.copy(v(pose.x, pose.y, 0));
          view.group.rotation.y = pose.yaw;
          const pulse = 1 + 0.18 * ((clock * 1.4) % 1);
          view.ring.scale.set(pulse, pulse, 1);
          const item = world.cargo[robot.robot_id];
          view.cargo.visible = !!item;
          if (item) view.cargo.material.color.set(ITEM_COLORS[item] || "#e5e7eb");
          const text = robotLabel(robot);
          if (view.text !== text) {
            view.text = text;
            if (view.badge.material.map) view.badge.material.map.dispose();
            const bad = ["ESTOP_LATCHED", "FAULT", "EVICTING", "RECOVERING"].includes(robot.state);
            view.badge.material.map = textTexture(text, bad ? "#b91c1c" : "#0f172a", "#fff", 512);
            view.badge.material.needsUpdate = true;
          }
        }
        for (const [name, arm] of Object.entries(arms)) arm.update(smoothArm(name, world.arms[name] || {}, dt));
        const running = world.conveyor.state === "RUNNING";
        if (running) beltTexture.offset.x -= dt * 1.6;
        belt.material.color.set(BELT_TINT[world.conveyor.state] || "#ffffff");
        leds[0].material.color.set(world.conveyor.entry_detected ? "#22c55e" : "#334155");
        leds[1].material.color.set(world.conveyor.exit_detected ? "#ef4444" : "#334155");
        parcel.visible = world.parcel !== null;
        if (parcel.visible) parcel.position.copy(v(conv.x0 + 0.1 + world.parcel * (length - 0.18), conv.y, conv.height + 0.03));
        // 경로 시작점은 화면에 그려진(보간된) 로봇 위치에 맞춘다.
        const model = PRJ.live.overlayModel(world);
        for (const robot of world.robots) {
          const points = model.paths[robot.robot_id];
          if (!points) continue;
          const pose = smooth(robot, 0);
          points[0] = { x: pose.x, y: pose.y };
        }
        drawOverlay(model, clock);
        drawAct(world.act, clock);
        placeCamera();
        renderer.render(scene, camera);
      },
      dispose() {
        renderer.dispose();
        canvas.remove();
      },
    };
  }

  /** ACT 모드의 미래 청크 TCP 점열 [map x, map y, 높이]. 서버 좌표가 없으면 관절 청크를 FK 로 바꾼다. */
  function chunkPoints(act) {
    if (!act || !(act.skill_mode === "ACT" || act.skill_mode === "TELEOP")) return [];
    const finite = (p) => Array.isArray(p) && p.length >= 3 && p.slice(0, 3).every(Number.isFinite);
    if (Array.isArray(act.active_chunk_tcp_xyz) && act.active_chunk_tcp_xyz.filter(finite).length > 1) {
      return act.active_chunk_tcp_xyz.filter(finite).slice(0, 16);
    }
    const spec = LAYOUT.arms.omx_pack;
    return (Array.isArray(act.active_chunk_preview) ? act.active_chunk_preview : [])
      .filter((q) => Array.isArray(q) && q.length >= 4 && q.slice(0, 4).every(Number.isFinite))
      .slice(0, 16)
      .map((q) => {
        const [d, h] = armChain(q)[4];
        const yaw = spec.mountYaw + q[0];
        return [spec.x + d * Math.cos(yaw), spec.y + d * Math.sin(yaw), h];
      });
  }

  // ------------------------------------------------------------------ Canvas 2.5D 폴백
  function createCanvasView(host) {
    const canvas = document.createElement("canvas");
    host.appendChild(canvas);
    const ctx = canvas.getContext("2d");
    const smooth = smoother();
    const smoothArm = armSmoother();
    let beltOffset = 0;
    let visual = null;
    let drawn = { paths: {}, beams: {}, reservations: {}, waitClear: [] };
    let tilt = 0.7;
    let actDrawn = { points: 0, line: false, hil: false };
    let project = null;

    function poly(points, fill, stroke) {
      ctx.beginPath();
      points.forEach((p, i) => {
        const [sx, sy] = project(p[0], p[1], p[2] || 0);
        if (i) ctx.lineTo(sx, sy);
        else ctx.moveTo(sx, sy);
      });
      ctx.closePath();
      if (fill) { ctx.fillStyle = fill; ctx.fill(); }
      if (stroke) { ctx.strokeStyle = stroke; ctx.stroke(); }
    }
    const rect = (x, y, w, d, h, yaw) => [[-w / 2, -d / 2], [w / 2, -d / 2], [w / 2, d / 2], [-w / 2, d / 2]].map(([dx, dy]) => [
      x + dx * Math.cos(yaw || 0) - dy * Math.sin(yaw || 0), y + dx * Math.sin(yaw || 0) + dy * Math.cos(yaw || 0), h]);
    const text = (value, x, y, h, color) => {
      const [sx, sy] = project(x, y, h);
      ctx.fillStyle = color || "#e2e8f0";
      ctx.fillText(value, sx, sy);
    };
    const dot = (x, y, h, radius, color) => {
      const [sx, sy] = project(x, y, h);
      ctx.beginPath();
      ctx.arc(sx, sy, radius, 0, Math.PI * 2);
      ctx.fillStyle = color;
      ctx.fill();
    };

    return {
      kind: "canvas2d",
      canvas,
      armPose: (name) => smoothArm.get(name),
      overlayState: () => drawn,
      actVisual: () => actDrawn,
      conveyorVisual: () => visual,
      setView(name) { tilt = name === "top" ? 0 : 0.7; },
      update(world, dt) {
        const ratio = window.devicePixelRatio || 1;
        const w = host.clientWidth || 1;
        const h = host.clientHeight || 1;
        if (canvas.width !== Math.round(w * ratio) || canvas.height !== Math.round(h * ratio)) {
          canvas.width = Math.round(w * ratio);
          canvas.height = Math.round(h * ratio);
        }
        ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
        ctx.fillStyle = "#0b1220";
        ctx.fillRect(0, 0, w, h);
        const b = LAYOUT.bounds;
        const scale = Math.min(w / (b.maxX - b.minX), h / (b.maxY - b.minY)) * 0.95;
        project = (x, y, z) => [
          w / 2 + (x - (b.minX + b.maxX) / 2) * scale,
          h / 2 - (y - (b.minY + b.maxY) / 2) * scale * Math.cos(tilt) - z * scale * Math.sin(tilt) * 1.2];
        ctx.font = "12px system-ui, sans-serif";
        ctx.textAlign = "center";
        poly(rect((b.minX + b.maxX) / 2, (b.minY + b.maxY) / 2, b.maxX - b.minX, b.maxY - b.minY, 0), "#1e293b");
        for (const cell of Object.values(LAYOUT.cells)) {
          const lock = world.cell_locks.find((l) => l.cell_id === cell.id && (l.occupied || l.owner_robot_id || l.workspace_locked));
          poly(rect(cell.x, cell.y, cell.size - 0.03, cell.size - 0.03, 0),
            lock ? (lock.workspace_locked ? "#ef4444" : colorOf(lock.owner_robot_id)) + "55" : null,
            cell.id === "WAIT_PACK" ? "#facc15" : "#475569");
        }
        text("대기 스테이징", cells.WAIT_PACK.x, cells.WAIT_PACK.y + 0.28, 0, "#facc15");
        for (const bay of Object.values(LAYOUT.bays)) {
          poly(rect(bay.x, bay.y, 0.22, 0.22, 0, bay.heading), null, "#94a3b8");
          text("ID " + String(bay.marker).padStart(2, "0"), bay.x, bay.y - 0.18, 0);
        }
        text("ID 90", LAYOUT.driftMarker.x, LAYOUT.driftMarker.y, 0.19);
        LAYOUT.jig.forEach((p, i) => dot(p.x, p.y, 0.15, 6, Object.values(ITEM_COLORS)[i]));
        const conv = LAYOUT.conveyor;
        poly(rect((conv.x0 + conv.x1) / 2, conv.y, conv.x1 - conv.x0, conv.width, conv.height), BELT_FILL[world.conveyor.state] || "#374151", "#9ca3af");
        const running = world.conveyor.state === "RUNNING";
        if (running) beltOffset = (beltOffset + dt * 0.22) % 0.14;
        for (let x = conv.x0 + beltOffset; x < conv.x1; x += 0.14) poly(rect(x, conv.y, 0.012, conv.width, conv.height), "#6b7280");
        const entryLed = world.conveyor.entry_detected ? "#22c55e" : "#64748b";
        const exitLed = world.conveyor.exit_detected ? "#ef4444" : "#64748b";
        visual = {
          beltOffset, tint: BELT_FILL[world.conveyor.state] || "#374151", entryLed, exitLed,
          parcelX: world.parcel === null ? null : conv.x0 + 0.1 + world.parcel * (conv.x1 - conv.x0 - 0.18),
        };
        dot(conv.x0 + 0.1, conv.y + 0.14, conv.height + 0.06, 5, entryLed);
        dot(conv.x1 - 0.08, conv.y + 0.14, conv.height + 0.06, 5, exitLed);
        if (visual.parcelX !== null) dot(visual.parcelX, conv.y, conv.height + 0.03, 7, "#ef4444");

        const model = PRJ.live.overlayModel(world);
        drawn = { paths: {}, beams: {}, reservations: model.reservations, waitClear: model.waitClear };
        const segment = (a, b, color, width) => {
          const from = project(a.x, a.y, 0.03);
          const to = project(b.x, b.y, 0.03);
          ctx.beginPath();
          ctx.moveTo(from[0], from[1]);
          ctx.lineTo(to[0], to[1]);
          ctx.strokeStyle = color;
          ctx.lineWidth = width;
          ctx.stroke();
          ctx.lineWidth = 1;
        };
        for (const [id, points] of Object.entries(model.paths)) {
          for (let i = 1; i < points.length; i += 1) segment(points[i - 1], points[i], colorOf(id), 3);
          const last = points[points.length - 1];
          dot(last.x, last.y, 0.03, 6, colorOf(id));
          drawn.paths[id] = { points: points.length, color: colorOf(id), goal: { x: last.x, y: last.y } };
        }
        for (const [id, beam] of Object.entries(model.beams)) {
          for (const s of beam.segments) segment(s.from, s.to, BEAM_COLORS[s.kind], 4);
          drawn.beams[id] = beam.segments.map((s) => s.kind);
        }
        for (const [bay, owner] of Object.entries(model.reservations)) {
          const node = LAYOUT.bays[bay] || LAYOUT.cells[bay];
          poly(rect(node.x, node.y, 0.3, 0.3, 0.01), null, colorOf(owner));
          text("예약 " + owner, node.x, node.y - 0.26, 0, colorOf(owner));
        }

        for (const robot of world.robots) {
          const pose = smooth(robot, dt);
          if (model.waitClear.includes(robot.robot_id)) text("⚠ WAIT_CLEAR", pose.x, pose.y, 0.55, "#facc15");
          const tx = pose.x + TRAY_OFFSET * Math.cos(pose.yaw);
          const ty = pose.y + TRAY_OFFSET * Math.sin(pose.yaw);
          poly(rect(pose.x, pose.y, ROBOT_L, ROBOT_W, 0.02, pose.yaw), "#111827");
          poly(rect(pose.x, pose.y, ROBOT_L, ROBOT_W, 0.12, pose.yaw), "#374151", colorOf(robot.robot_id));
          poly(rect(tx, ty, 0.15, 0.19, 0.2, pose.yaw), "#cbd5e1");
          const item = world.cargo[robot.robot_id];
          if (item) dot(tx, ty, 0.24, 6, ITEM_COLORS[item] || "#fff");
          text(robotLabel(robot), pose.x, pose.y, 0.4, colorOf(robot.robot_id));
        }
        for (const [name, spec] of Object.entries(LAYOUT.arms)) {
          const arm = smoothArm(name, world.arms[name] || {}, dt);
          const q = arm.joint_positions;
          const yaw = spec.mountYaw + (q[0] || 0);
          poly(rect(spec.x, spec.y, 0.14, 0.14, PEDESTAL), "#334155", "#38bdf8");
          ctx.beginPath();
          armChain(q).forEach(([d, z], i) => {
            const [sx, sy] = project(spec.x + d * Math.cos(yaw), spec.y + d * Math.sin(yaw), z);
            if (i) ctx.lineTo(sx, sy);
            else ctx.moveTo(sx, sy);
          });
          ctx.strokeStyle = "#f8fafc";
          ctx.lineWidth = 4;
          ctx.stroke();
          ctx.lineWidth = 1;
          const tip = armChain(q)[4];
          for (const side of [-1, 1]) {
            const half = (side * arm.gripper_width_m) / 2;
            dot(spec.x + tip[0] * Math.cos(yaw) - half * Math.sin(yaw), spec.y + tip[0] * Math.sin(yaw) + half * Math.cos(yaw), tip[1], 2.5, "#f8fafc");
          }
          text("/" + name, spec.x, spec.y, 0.6);
        }
        const ghost = chunkPoints(world.act);
        ghost.forEach((p) => dot(p[0], p[1], p[2], 3, "#22d3ee"));
        const hil = !!(world.act && world.act.hil_intervention_active);
        if (hil) poly(rect(LAYOUT.arms.omx_pack.x, LAYOUT.arms.omx_pack.y, 0.36, 0.36, PEDESTAL), null, "#f59e0b");
        actDrawn = { points: ghost.length, line: ghost.length > 1, hil };
      },
      dispose() { canvas.remove(); },
    };
  }

  async function createWarehouseView(host, options) {
    const opts = options || {};
    if (!opts.force2d) {
      try {
        const timeout = new Promise((_, reject) => setTimeout(() => reject(new Error("CDN 응답 시간 초과")), 6000));
        const THREE = await Promise.race([import(THREE_URL), timeout]);
        const view = createThreeView(THREE, host);
        view.canvas.addEventListener("webglcontextlost", () => opts.onContextLost && opts.onContextLost());
        return view;
      } catch (error) {
        host.replaceChildren();
        if (opts.onFallback) opts.onFallback(error.message);
      }
    }
    return createCanvasView(host);
  }

  PRJ.warehouse = { LAYOUT, TRAY_OFFSET, createWarehouseView };
})();
