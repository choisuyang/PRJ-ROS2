/* WebSocket 게이트웨이 클라이언트. 규격 원본: docs/INTERFACES.md §5 (schema_version 1.1).
 * file:// 로도 열리도록 ES module 대신 일반 스크립트 + window.PRJ 네임스페이스를 쓴다. */
(function () {
  "use strict";
  const PRJ = (window.PRJ = window.PRJ || {});

  // 아래 두 마커 사이는 순수 JSON 이어야 한다 (tests/test_stage0_suite.py 가 파싱한다).
  const SCHEMA = /* SCHEMA-BEGIN */ {
    "url": "ws://127.0.0.1:8765/ws",
    "schema_version": "1.1",
    "server": {
      "telemetry_tick": ["schema_version", "type", "timestamp_ms", "sim_time_sec", "robots", "arms", "conveyor", "orders", "cell_locks", "learning_state", "active_faults", "kpi"],
      "safety_state": ["schema_version", "type", "timestamp_ms", "estop_latched", "resume_required", "hardware_estop_active", "active_faults", "latched_by", "reason", "heartbeats", "conveyor_interlock_ready", "wait_clear_blocks"],
      "command_ack": ["schema_version", "type", "timestamp_ms", "request_id", "command", "accepted", "error_code", "message"]
    },
    "optional_server": ["arms"],
    "learning_state": ["episode_id", "skill_mode", "is_human_intervention", "sanity_pass_rate", "promoted_episodes", "rejected_episodes", "camera_drift_m", "camera_drift_deg", "camera_drift_ok"],
    "client": {
      "trigger_estop": ["schema_version", "type", "request_id", "timestamp_ms", "operator_id", "reason"],
      "reset_estop": ["schema_version", "type", "request_id", "timestamp_ms", "operator_id", "confirm_clear", "reason"],
      "resume_operation": ["schema_version", "type", "request_id", "timestamp_ms", "operator_id"],
      "inject_fault": ["schema_version", "type", "request_id", "timestamp_ms", "fault_code", "target_id", "params", "clear"],
      "create_order": ["schema_version", "type", "request_id", "timestamp_ms", "item_color", "priority", "pack_mode"]
    },
    "enums": {
      "robot_state": ["CHARGING", "WAIT_CLEAR", "UNDOCKING", "NAV_TO_WAIT", "NAV_TO_BAY", "DOCKING", "DOCKED_PICK", "DOCKED_PACK", "NAV_TO_CHARGE", "RECOVERING", "EVICTING", "ESTOP_LATCHED", "FAULT"],
      "order_state": ["CREATED", "ASSIGNED", "PICKING", "IN_TRANSIT", "PACKING", "CONVEYOR_OUT", "COMPLETED", "CANCELLED", "FAILED"],
      "conveyor_state": ["STOPPED", "RUNNING", "ESTOP", "FAULT"],
      "skill_mode": ["RULE", "TELEOP", "ACT"],
      "watchdog_node": ["fms", "conveyor", "omx_pick", "omx_pack"]
    }
  } /* SCHEMA-END */;

  const isObject = (v) => v !== null && typeof v === "object" && !Array.isArray(v);
  const isNumber = (v) => typeof v === "number" && Number.isFinite(v);

  /** 서버 메시지 검증. 문제 설명 문자열을 돌려주고, 정상이면 null. */
  function validateServerMessage(msg) {
    if (!isObject(msg)) return "객체가 아님";
    const fields = Object.prototype.hasOwnProperty.call(SCHEMA.server, msg.type) ? SCHEMA.server[msg.type] : null;
    if (!fields) return "알 수 없는 type: " + String(msg.type);
    if (msg.schema_version !== SCHEMA.schema_version) return "schema_version 불일치: " + String(msg.schema_version);
    const missing = fields.filter((f) => !(f in msg) && !SCHEMA.optional_server.includes(f));
    if (missing.length) return msg.type + " 필드 누락: " + missing.join(", ");
    if (msg.type === "safety_state") {
      if (typeof msg.estop_latched !== "boolean") return "estop_latched 는 boolean 이어야 함";
      if (typeof msg.resume_required !== "boolean") return "resume_required 는 boolean 이어야 함";
      if (!isObject(msg.heartbeats)) return "heartbeats 형식 오류";
      if (!Array.isArray(msg.active_faults)) return "active_faults 형식 오류";
    }
    if (msg.type === "telemetry_tick") {
      if (!Array.isArray(msg.robots) || !Array.isArray(msg.orders) || !Array.isArray(msg.cell_locks)) return "배열 필드 형식 오류";
      if (!isObject(msg.conveyor) || !isObject(msg.kpi) || !isObject(msg.learning_state)) return "객체 필드 형식 오류";
      if ("arms" in msg && msg.arms !== null && !isObject(msg.arms)) return "arms 형식 오류"; // 없으면 상태 기반 폴백
      if (!Array.isArray(msg.active_faults)) return "active_faults 형식 오류";
      for (const r of msg.robots) {
        if (!isObject(r) || !isObject(r.pose) || !isNumber(r.pose.x) || !isNumber(r.pose.y) || !isNumber(r.pose.yaw)) return "robot pose 형식 오류";
        if (!SCHEMA.enums.robot_state.includes(r.state)) return "알 수 없는 robot state: " + String(r.state);
        if (!isNumber(r.battery_soc)) return "battery_soc 형식 오류";
      }
      if (!SCHEMA.enums.conveyor_state.includes(msg.conveyor.state)) return "알 수 없는 conveyor state";
    }
    return null;
  }

  let requestCounter = 0;
  function buildCommand(type, body) {
    requestCounter += 1;
    return Object.assign(
      { schema_version: SCHEMA.schema_version, type, request_id: "req-" + Date.now() + "-" + requestCounter, timestamp_ms: Date.now() },
      body
    );
  }

  /** 자동 재접속 클라이언트. handlers: onStatus(status, everConnected), onMessage(msg), onInvalid(reason) */
  class TelemetryClient {
    constructor(url, handlers) {
      this.url = url;
      this.handlers = handlers;
      this.everConnected = false;
      this.socket = null;
      this.retryMs = 1000;
    }

    connect() {
      let socket;
      try {
        socket = new WebSocket(this.url);
      } catch (error) {
        this.handlers.onInvalid("WebSocket 생성 실패: " + error.message);
        return;
      }
      this.socket = socket;
      socket.onopen = () => {
        this.everConnected = true;
        this.retryMs = 1000;
        this.handlers.onStatus("live", true);
      };
      socket.onmessage = (event) => {
        let msg;
        try {
          msg = JSON.parse(event.data);
        } catch (error) {
          this.handlers.onInvalid("JSON 파싱 실패");
          return;
        }
        const problem = validateServerMessage(msg);
        if (problem) this.handlers.onInvalid(problem);
        else this.handlers.onMessage(msg);
      };
      socket.onclose = () => {
        this.handlers.onStatus(this.everConnected ? "lost" : "offline", this.everConnected);
        setTimeout(() => this.connect(), this.retryMs);
        this.retryMs = Math.min(this.retryMs * 2, 5000);
      };
    }

    get isOpen() {
      return !!this.socket && this.socket.readyState === WebSocket.OPEN;
    }

    /** 전송에 성공하면 보낸 객체, 아니면 null. 끊긴 동안의 명령은 쌓아두지 않는다. */
    send(type, body) {
      if (!this.isOpen) return null;
      const command = buildCommand(type, body);
      this.socket.send(JSON.stringify(command));
      return command;
    }
  }

  PRJ.telemetry = { SCHEMA, TelemetryClient, validateServerMessage, buildCommand };
})();
