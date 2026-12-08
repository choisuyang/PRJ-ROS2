/* 장애·엣지 케이스 주입 제어판. 필수 6종(M1~M6) + 자체 엣지 12종(E1~E12)의 FaultCode 1:1 매핑. */
(function () {
  "use strict";
  const PRJ = (window.PRJ = window.PRJ || {});

  // 아래 두 마커 사이는 순수 JSON 이어야 한다.
  const SCENARIOS = /* SCENARIOS-BEGIN */ [
    {"id": "M1", "group": "mandatory", "fault_code": "M1_ESTOP_TRIGGER", "label": "E-Stop 래치", "expected": "ESTOP_LATCHED, 전 장비 정지, Reset·Resume 전 재개 차단"},
    {"id": "M2", "group": "mandatory", "fault_code": "M2_HEARTBEAT_TIMEOUT", "label": "하트비트 단절", "expected": "500ms Watchdog 만료 → ESTOP_LATCHED"},
    {"id": "M3", "group": "mandatory", "fault_code": "M3_ARUCO_OCCLUSION", "label": "ArUco 가림", "expected": "15초 타임아웃 → 스테이징 복귀 → 재시도 1회"},
    {"id": "M4", "group": "mandatory", "fault_code": "M4_CONVEYOR_JAM", "label": "컨베이어 잼", "expected": "6초 타임아웃 → 벨트 FAULT + ESTOP_LATCHED"},
    {"id": "M5", "group": "mandatory", "fault_code": "M5_PACK_CONSECUTIVE_FAIL", "label": "패킹 연속 실패", "expected": "주문 FAILED, 팔 SAFE_POSE, AMR EVICTING"},
    {"id": "M6", "group": "mandatory", "fault_code": "M6_WAIT_CLEAR_OCCUPIED", "label": "전방 셀 점유", "expected": "WAIT_CLEAR 유지 → 클리어 후 원자적 Lock·출차"},
    {"id": "E1", "group": "edge", "fault_code": "E1_BAY_CONTENTION", "label": "베이 예약 경합", "expected": "예약 없는 로봇은 Waiting Cell 대기"},
    {"id": "E2", "group": "edge", "fault_code": "E2_TRANSIT_CARGO_DROP", "label": "주행 중 화물 낙하", "expected": "RECOVERING → 픽업 재시도 1회, 재낙하 시 NAV_TO_CHARGE + 주문 FAILED"},
    {"id": "E3", "group": "edge", "fault_code": "E3_PICK_EMPTY_TRAY", "label": "상차 후 빈 트레이", "expected": "재시도 1회 → 실패 시 FAILED, EVICTING"},
    {"id": "E4", "group": "edge", "fault_code": "E4_FMS_RESTART_RESYNC", "label": "FMS 재시작", "expected": "안전 정지 → 상태 Poll 재동기화 → Reset·Resume"},
    {"id": "E5", "group": "edge", "fault_code": "E5_LOW_SOC_CHAIN_BLOCK", "label": "배터리 마진 미달", "expected": "연속 배차 대신 NAV_TO_CHARGE"},
    {"id": "E6", "group": "edge", "fault_code": "E6_CONVEYOR_ENTRY_FLICKER", "label": "입구 센서 깜빡임", "expected": "벨트 RUNNING 래치 유지"},
    {"id": "E7", "group": "edge", "fault_code": "E7_WAIT_CLEAR_AGING_DEADLOCK", "label": "WAIT_CLEAR 15s/30s", "expected": "15초 에이징, 30초 RECOVERING·경보"},
    {"id": "E8", "group": "edge", "fault_code": "E8_CAMERA_POSE_DRIFT", "label": "카메라 드리프트", "expected": ">=1.5cm 또는 >=2.0° 이면 패킹 스킬 차단"},
    {"id": "E9", "group": "edge", "fault_code": "E9_HIL_INTERVENTION_MASK", "label": "HIL 텔레옵 개입", "expected": "해당 구간 is_human_intervention=true"},
    {"id": "E10", "group": "edge", "fault_code": "E10_ARUCO_BLIND_LOW_LIGHT", "label": "ArUco 사각·저조도", "expected": "저조도 일시 소실 후 복구, 22cm 미만은 odom 직진 전환"},
    {"id": "E11", "group": "edge", "fault_code": "E11_WIFI_JITTER_DELAY", "label": "Wi-Fi 지터 지연", "expected": "500ms 이내 지터는 주행 유지, 500ms 초과 공백은 ESTOP_LATCHED"},
    {"id": "E12", "group": "edge", "fault_code": "E12_ADJACENT_BAY_ARM_MOTION", "label": "팔 동작 중 인접 베이", "expected": "Workspace Lock → STAGE_PICK 대기, 팔 SAFE_POSE 복귀 후 진입"}
  ] /* SCENARIOS-END */;

  const GROUPS = [
    ["mandatory", "필수 장애 6종"],
    ["edge", "자체 엣지 케이스 12종"],
  ];

  function createFaultPanel(host, onInject) {
    const buttons = new Map();
    const summary = document.createElement("div");
    summary.id = "fault-summary";
    summary.setAttribute("role", "status");
    let summaryKey = null;
    host.append(summary);
    for (const [group, title] of GROUPS) {
      const heading = document.createElement("h3");
      heading.textContent = title;
      const grid = document.createElement("div");
      grid.className = "fault-grid";
      for (const scenario of SCENARIOS.filter((s) => s.group === group)) {
        const button = document.createElement("button");
        button.type = "button";
        button.className = "fault-btn";
        button.dataset.scenario = scenario.id;
        button.title = scenario.expected + " [" + scenario.fault_code + "]";
        button.textContent = scenario.id + " " + scenario.label;
        button.addEventListener("click", () => onInject(scenario));
        grid.appendChild(button);
        buttons.set(scenario.id, button);
      }
      host.append(heading, grid);
    }
    return {
      setActive(faultCodes, pending) {
        for (const s of SCENARIOS) {
          const button = buttons.get(s.id);
          const on = faultCodes.has(s.fault_code);
          button.classList.toggle("active", on);
          button.classList.toggle("pending", !!pending && pending.has(s.fault_code));
          button.setAttribute("aria-pressed", String(on));
        }
        const active = SCENARIOS.filter((s) => faultCodes.has(s.fault_code));
        const key = active.map((s) => s.id).join();
        if (key === summaryKey) return;
        summaryKey = key;
        const chips = active.map((s) => {
          const chip = document.createElement("span");
          chip.className = "chip";
          chip.textContent = s.id + " " + s.label;
          return chip;
        });
        summary.replaceChildren(chips.length ? "활성 " + chips.length + "건 (다시 누르면 해제) " : "활성 장애 없음", ...chips);
      },
    };
  }

  PRJ.faults = { SCENARIOS, createFaultPanel };
})();
