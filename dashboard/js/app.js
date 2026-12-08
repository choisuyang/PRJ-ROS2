/* 관제 앱: 오프라인 프리뷰 시뮬레이션 + HUD + 라이브 텔레메트리 반영.
 * 프리뷰는 화면 확인용 모의 동작이며 실제 FMS·안전 계통의 검증이 아니다. */
(function () {
  "use strict";
  const PRJ = window.PRJ;
  const { LAYOUT } = PRJ.warehouse;
  const { SCHEMA } = PRJ.telemetry;

  const SPEED = 0.45;
  const NODES = Object.assign({}, LAYOUT.cells, LAYOUT.bays);
  // 프리뷰는 일방통행 순환로를 써서 3대가 교착 없이 돈다.
  // 픽업 스테이징 사이는 CORR_1_2 로 돌아간다 (직선으로 가면 도킹한 로봇과 0.365m 까지 붙는다).
  const RING = ["CORR_0_0", "CORR_0_1", "CORR_0_2", "STAGE_PICK_A", "CORR_1_2", "STAGE_PICK_B", "CORR_2_2", "CORR_2_1", "STAGE_PACK", "CORR_2_0", "CORR_1_0"];
  const STAGE_OF = { CHG_1: "CORR_0_2", CHG_2: "CORR_0_1", CHG_3: "CORR_0_0", PICK_A: "STAGE_PICK_A", PICK_B: "STAGE_PICK_B", PACK_A: "STAGE_PACK", WAIT_PACK: "CORR_2_2" };
  const SAFE = LAYOUT.geometry.safe_pose_rad;
  const PICK_DEG = LAYOUT.geometry.pick_angle_deg;
  const DRIFT_LIMIT_M = 0.015;
  const DRIFT_LIMIT_DEG = 2.0;
  const DEFAULT_OPERATOR = "op_console_1";
  const ODOM_BLIND_M = 0.22; // 이보다 가까우면 마커가 시야를 벗어나 odom 직진
  const COLORS = ["RED", "BLUE", "GREEN"];

  function ringPath(from, to) {
    const path = [];
    for (let i = RING.indexOf(from); RING[i] !== to; ) {
      i = (i + 1) % RING.length;
      path.push(RING[i]);
    }
    return path;
  }

  // 팔 키프레임: [시각 비율, joint1~4, 그리퍼 폭]
  function keyframes(frames, t) {
    let i = 0;
    while (i < frames.length - 2 && t > frames[i + 1][0]) i += 1;
    const [a, b] = [frames[i], frames[i + 1]];
    const k = Math.min(1, Math.max(0, (t - a[0]) / (b[0] - a[0])));
    return a[1].map((v, j) => v + (b[1][j] - v) * k).concat(a[2] + (b[2] - a[2]) * k);
  }
  const deg = (d) => (d * Math.PI) / 180;
  function armMotion(arm, side, t) {
    // pick: 지그(뒤쪽, joint1=+90°) → 슬롯(-90°±52.5°). pack: 트레이(+90°) → 컨베이어(-90°).
    const from = deg(90);
    const to = arm === "omx_pick" ? deg(-90 + side * PICK_DEG) : deg(-90);
    const up = (yaw) => [yaw, -0.2, 0.1, 0.8];
    const down = (yaw) => [yaw, 0.75, -0.1, 0.75];
    return keyframes([
      [0, SAFE, 0.056], [0.18, up(from), 0.058], [0.32, down(from), 0.058],
      [0.4, down(from), 0.046], [0.52, up(from), 0.046], [0.68, up(to), 0.046], [0.8, down(to), 0.046],
      [0.86, down(to), 0.058], [1, SAFE, 0.056]], t);
  }

  // -------------------------------------------------------------------- 프리뷰 시뮬레이션
  class DemoSim {
    constructor(log) {
      this.log = log;
      this.time = 0;
      this.wall = 0;
      this.timers = [];
      this.orderSeq = 0;
      this.orders = [];
      this.estop = { latched: false, by: "", reason: "" };
      this.awaitingResume = false;
      this.conditions = new Set(); // 아직 제거되지 않은 장애 원인
      this.hbLostAt = null;
      this.flags = {};
      this.active = new Map(); // 시나리오 id → 표시 만료 시각(wall)
      this.blocked = new Map(); // cell id → 해제 시각(time)
      this.drift = { m: 0.003, deg: 0.4 };
      this.sanity = { pass: 0, total: 0 };
      this.conveyor = { state: "STOPPED", entry: false, exit: false, elapsed: 0, order: "", jam: false };
      this.parcel = null;
      this.armJob = {};
      this.pickOwner = null;
      this.kpi = { done: 0, failed: 0 };
      this.fleet = { chain: 0, collisions: 0, clearance: null, deadlocks: 0, dockM: 0, dockRad: 0, mttr: null, latchedAt: null, touching: new Set() };
      this.robots = [1, 2, 3].map((i) => {
        const bay = "CHG_" + i;
        return {
          id: "tb3_" + i, state: "CHARGING", at: bay, pose: { x: NODES[bay].x, y: NODES[bay].y, yaw: NODES[bay].heading },
          soc: 0.92 - i * 0.04, order: null, cargo: null, locks: new Set(), move: null, path: [], goal: null, t: 0,
          dockErr: [0, 0], wsWaitSince: null, waitSince: null, aged: false, rearClear: true, chargeBay: bay,
          held: null, redock: null, resumeT: null, // E-Stop 직전 상태와 재개 후 도킹 재확인
        };
      });
      this.reserved = {}; // bay id → robot id
      this.robots.forEach((r) => (this.reserved[r.chargeBay] = r.id));
      for (let i = 0; i < 3; i += 1) this.createOrder();
    }

    after(seconds, fn) { this.timers.push({ at: this.wall + seconds, fn }); }

    createOrder(color, mode = "RULE") {
      this.orderSeq += 1;
      const n = String(this.orderSeq).padStart(3, "0");
      this.orders.push({ id: "ORD-DEMO-" + n, n, color: color || COLORS[this.orderSeq % 3], mode, state: "CREATED", robot: "", pick: 1, pack: 1 });
      if (this.orders.length > 14) {
        const index = this.orders.findIndex((o) => ["COMPLETED", "FAILED"].includes(o.state));
        if (index >= 0) this.orders.splice(index, 1);
      }
    }

    /** cell 을 쥔 주체. asker 자신의 Lock 은 무시한다. */
    lockOwner(cell, asker) {
      if (this.blocked.has(cell)) return "obstacle";
      const robot = this.robots.find((r) => r !== asker && r.locks.has(cell));
      return robot ? robot.id : "";
    }

    tryLock(robot, cell) {
      if (this.lockOwner(cell, robot)) return false;
      robot.locks.add(cell);
      return true;
    }

    reserve(robot, bay) {
      if (this.reserved[bay] && this.reserved[bay] !== robot.id) return false;
      this.reserved[bay] = robot.id;
      return true;
    }

    /** Workspace Lock: omx_pick 이 움직이는 동안 픽업 베이 진입 금지. 대기 시작·해제를 기록한다. */
    workspaceBlocked(robot) {
      if (!robot.goal.startsWith("PICK")) return false;
      if (this.armJob.omx_pick) {
        if (robot.wsWaitSince === null) {
          robot.wsWaitSince = this.time;
          this.log("warn", robot.id + " Workspace Lock: omx_pick 동작 중 → " + robot.at + " 대기");
        }
        return true;
      }
      if (robot.wsWaitSince !== null) {
        robot.wsWaitSince = null;
        this.log("info", robot.id + " 팔 SAFE_POSE 복귀 → " + robot.goal + " 진입");
      }
      return false;
    }

    release(robot, bay) { if (this.reserved[bay] === robot.id) delete this.reserved[bay]; }

    startMove(robot, to, reverse) {
      const target = NODES[to];
      const dx = target.x - robot.pose.x;
      const dy = target.y - robot.pose.y;
      const distance = Math.hypot(dx, dy);
      const travel = Math.atan2(dy, dx);
      robot.move = { to, from: { x: robot.pose.x, y: robot.pose.y }, t: 0, dur: Math.max(0.1, distance / (reverse ? SPEED * 0.6 : SPEED)), yaw: reverse ? travel + Math.PI : travel };
    }

    /** 이동 한 스텝. 구간이 끝나면 true. */
    advance(robot, dt) {
      const m = robot.move;
      m.t = Math.min(m.dur, m.t + dt);
      const k = m.t / m.dur;
      const target = NODES[m.to];
      robot.pose.x = m.from.x + (target.x - m.from.x) * k;
      robot.pose.y = m.from.y + (target.y - m.from.y) * k;
      const turn = Math.atan2(Math.sin(m.yaw - robot.pose.yaw), Math.cos(m.yaw - robot.pose.yaw));
      robot.pose.yaw += turn * Math.min(1, dt * 8);
      robot.soc = Math.max(0.05, robot.soc - dt * 0.0016);
      if (m.t < m.dur) return false;
      if (LAYOUT.cells[robot.at] && robot.at !== m.to) robot.locks.delete(robot.at);
      robot.at = m.to;
      robot.move = null;
      return true;
    }

    go(robot, goal, state) {
      robot.goal = goal;
      robot.state = state;
      const stage = STAGE_OF[goal];
      const from = RING.includes(robot.at) ? robot.at : STAGE_OF[robot.at];
      robot.path = ringPath(from, stage);
    }

    finishOrder(robot, state) {
      if (robot.order) {
        robot.order.state = state;
        if (state === "FAILED") this.kpi.failed += 1;
      }
      robot.order = null;
    }

    stepRobot(robot, dt) {
      const bay = LAYOUT.bays[robot.at];
      switch (robot.state) {
        case "CHARGING": {
          robot.soc = Math.min(1, robot.soc + dt * 0.012);
          const order = this.orders.find((o) => o.state === "CREATED");
          if (!order || robot.soc < 0.4) return;
          const pick = ["PICK_A", "PICK_B"].find((p) => this.reserve(robot, p));
          if (!pick) return;
          order.state = "ASSIGNED";
          order.robot = robot.id;
          robot.order = order;
          robot.nextBay = pick;
          this.enterWaitClear(robot);
          return;
        }
        case "WAIT_CLEAR": {
          const stage = STAGE_OF[robot.at];
          if (this.flags.blockNext && !this.lockOwner(stage, robot)) {
            this.block(stage, this.flags.blockNext);
            this.flags.blockNext = 0;
          }
          const waited = this.time - robot.waitSince;
          if (waited > 15 && !robot.aged) {
            robot.aged = true;
            this.log("warn", robot.id + " WAIT_CLEAR 15초 초과 → 우선순위 에이징");
          }
          if (waited > 30) {
            this.fleet.deadlocks += 1;
            robot.state = "RECOVERING";
            robot.t = 0;
            this.log("error", robot.id + " WAIT_CLEAR 30초 초과 → 교착 복구 절차 가동");
            return;
          }
          // 패킹 슬롯을 나갈 때는 팔이 SAFE_POSE & IDLE 이어야 한다.
          const armBusy = (robot.at === "PACK_A" && this.armJob.omx_pack) || (robot.at.startsWith("PICK") && this.armJob.omx_pick);
          if (armBusy || !robot.rearClear) return;
          if (this.tryLock(robot, stage)) {
            robot.state = "UNDOCKING";
            this.startMove(robot, stage, true);
          }
          return;
        }
        case "UNDOCKING": {
          const left = robot.at;
          if (!this.advance(robot, dt)) return;
          this.release(robot, left);
          this.afterUndock(robot);
          return;
        }
        case "NAV_TO_BAY":
        case "NAV_TO_WAIT":
        case "NAV_TO_CHARGE": {
          if (robot.redock) {
            // RECOVERING 에서 DOCKING·DOCKED_* 로 직행할 수 없으므로 NAV → DOCKING 을 거친다.
            if (!robot.redock.docked && this.workspaceBlocked(robot)) return;
            if (robot.redock.docked) robot.resumeT = robot.redock.t;
            robot.redock = null;
            robot.state = "DOCKING";
            return;
          }
          if (robot.move) {
            if (!this.advance(robot, dt)) return;
            if (robot.at === "WAIT_PACK") robot.state = "NAV_TO_WAIT";
            else if (robot.goal === "PACK_A") this.release(robot, "WAIT_PACK");
            return;
          }
          if (robot.at === "WAIT_PACK" && robot.goal === "WAIT_PACK") {
            if (this.reserve(robot, "PACK_A")) {
              this.go(robot, "PACK_A", "NAV_TO_BAY");
              robot.path = ["STAGE_PACK"]; // 대기 셀에서 패킹 스테이징으로 직행
            }
            return;
          }
          if (robot.path.length) {
            const next = robot.path[0];
            if (this.tryLock(robot, next)) {
              robot.path.shift();
              this.startMove(robot, next);
            }
            return;
          }
          if (robot.goal === "WAIT_PACK") {
            if (this.tryLock(robot, "WAIT_PACK")) this.startMove(robot, "WAIT_PACK");
            return;
          }
          if (this.workspaceBlocked(robot)) return;
          robot.state = "DOCKING";
          robot.t = 0;
          this.startMove(robot, robot.goal);
          return;
        }
        case "DOCKING": {
          if (this.flags.occlude && !robot.occluded && robot.resumeT === null) {
            robot.occluded = true;
            this.flags.occlude = false;
            robot.t = 0;
            this.log("warn", robot.id + " ArUco 분실 — 안전 정지, 15초 타임아웃 대기");
          }
          if (robot.occluded) {
            robot.t += dt;
            if (robot.t >= 15) {
              robot.occluded = false;
              robot.state = "RECOVERING";
              robot.retryDock = true;
              this.startMove(robot, STAGE_OF[robot.goal], true);
              this.tryLock(robot, STAGE_OF[robot.goal]);
              this.log("warn", robot.id + " 도킹 타임아웃 → 스테이징 복귀 후 재시도 1회");
            }
            return;
          }
          if ((this.flags.lowLight && robot.resumeT === null) || robot.lowLight) {
            const bayPose = NODES[robot.move.to];
            const range = Math.hypot(bayPose.x - robot.pose.x, bayPose.y - robot.pose.y);
            if (this.flags.lowLight && range >= ODOM_BLIND_M) {
              this.flags.lowLight = false;
              robot.lowLight = { left: 3 };
              this.log("warn", robot.id + " 저조도 ArUco 일시 소실 — 정지 후 재검출 대기");
            }
            if (robot.lowLight && robot.lowLight.left > 0) {
              robot.lowLight.left -= dt;
              if (robot.lowLight.left <= 0) this.log("info", robot.id + " ArUco 재검출 → 도킹 계속");
              return;
            }
            if (robot.lowLight && range < ODOM_BLIND_M) {
              robot.lowLight = null;
              this.log("info", robot.id + " 마커까지 22cm 미만 → odom 직진 전환");
            }
          }
          if (!this.advance(robot, dt * 0.6)) return;
          robot.lowLight = null;
          robot.locks.delete(STAGE_OF[robot.at]);
          robot.pose.yaw = NODES[robot.at].heading;
          robot.dockErr = [0.004 + Math.random() * 0.006, 0.005 + Math.random() * 0.02];
          this.fleet.dockM = Math.max(this.fleet.dockM, robot.dockErr[0]);
          this.fleet.dockRad = Math.max(this.fleet.dockRad, robot.dockErr[1]);
          robot.t = robot.resumeT === null ? 0 : robot.resumeT; // 재확인이면 팔 작업 진행률 유지
          robot.resumeT = null;
          if (robot.at.startsWith("CHG")) robot.state = "CHARGING";
          else if (robot.at.startsWith("PICK")) {
            robot.state = "DOCKED_PICK";
            if (robot.order.state === "ASSIGNED") robot.order.state = "PICKING";
          } else {
            robot.state = "DOCKED_PACK";
            robot.order.state = "PACKING";
          }
          return;
        }
        case "DOCKED_PICK": {
          if (!robot.cargo) {
            if (this.pickOwner && this.pickOwner !== robot.id) return; // 팔 1대가 두 슬롯을 순서대로 처리
            const entering = (r) => (r.state === "DOCKING" && r.goal.startsWith("PICK")) || (r.state === "UNDOCKING" && r.at.startsWith("PICK"));
            if (!this.armJob.omx_pick && this.robots.some(entering)) return;
            this.pickOwner = robot.id;
            robot.t += dt;
            // E12: 다른 로봇이 스테이징에서 3초 기다릴 때까지 팔을 동작 중간에 둔다.
            if (this.flags.holdArm && robot.t >= 2.5 && robot.t - dt <= 2.5) {
              this.flags.holdArm = Math.max(0, this.flags.holdArm - dt);
              const waited = this.robots.some((r) => r.wsWaitSince !== null && this.time - r.wsWaitSince >= 3);
              if (waited) this.flags.holdArm = 0;
              else robot.t = 2.5;
            }
            this.armJob.omx_pick = { t: Math.min(1, robot.t / 5), side: bay === LAYOUT.bays.PICK_A ? -1 : 1 };
            if (robot.t < 5) return;
            delete this.armJob.omx_pick;
            this.pickOwner = null;
            if (this.flags.emptyPick) {
              robot.t = 0;
              if (robot.order.pick === 1) {
                robot.order.pick = 2;
                this.log("warn", robot.id + " 상차 후 빈 트레이 → 재시도");
                return;
              }
              this.flags.emptyPick = false;
              this.finishOrder(robot, "FAILED");
              robot.state = "EVICTING";
              this.log("error", robot.id + " 빈 트레이 2회 → 주문 FAILED, EVICTING");
              return;
            }
            robot.cargo = robot.order.color;
          }
          // 패킹 슬롯 또는 대기 셀 예약이 있어야 출발한다. 대기 로봇이 있으면 새치기하지 않는다.
          const dest = !this.reserved.WAIT_PACK && this.reserve(robot, "PACK_A") ? "PACK_A"
            : this.reserve(robot, "WAIT_PACK") ? "WAIT_PACK" : null;
          if (!dest) return;
          robot.nextBay = dest;
          this.enterWaitClear(robot);
          return;
        }
        case "DOCKED_PACK": this.stepPack(robot, dt); return;
        case "RECOVERING": {
          if (robot.move) {
            this.advance(robot, dt);
            return;
          }
          robot.t += dt;
          if (robot.retryDock) {
            if (robot.t < 17) return;
            robot.retryDock = false;
            robot.state = robot.goal.startsWith("CHG") ? "NAV_TO_CHARGE" : "NAV_TO_BAY";
          } else if (robot.dropped) {
            if (robot.t < 3) return;
            robot.dropped = false;
            this.release(robot, "PACK_A");
            this.release(robot, "WAIT_PACK");
            if (robot.order.drops === 1) {
              this.go(robot, robot.nextBay, "NAV_TO_BAY");
              this.log("warn", robot.id + " 화물 낙하 → " + robot.nextBay + " 픽업 재시도");
            } else {
              this.finishOrder(robot, "FAILED");
              this.toCharge(robot);
              this.log("error", robot.id + " 화물 재낙하 → 주문 FAILED, NAV_TO_CHARGE");
            }
          } else if (this.lockOwner(STAGE_OF[robot.at]) !== "obstacle") {
            this.enterWaitClear(robot);
          }
          return;
        }
        case "EVICTING": {
          robot.t += dt;
          if (robot.t < 2) return;
          this.enterWaitClear(robot);
          return;
        }
        default:
      }
    }

    stepPack(robot, dt) {
      if (!this.driftOk) return; // 재캘리브레이션 전까지 패킹 스킬 차단
      // 적재 스킬은 벨트가 정지·비어 있을 때만 시작한다.
      if (!this.armJob.omx_pack && (this.conveyor.state !== "STOPPED" || this.conveyor.entry || this.conveyor.restart)) return;
      robot.t += dt;
      this.armJob.omx_pack = { t: Math.min(1, robot.t / 6), side: 0 };
      if (robot.t < 6) return;
      if (this.flags.packFail) {
        robot.t = 0;
        if (robot.order.pack === 1) {
          robot.order.pack = 2;
          this.log("warn", "omx_pack 파지 실패 (attempt 1) → 재시도");
          return;
        }
        this.flags.packFail = false;
        delete this.armJob.omx_pack;
        robot.cargo = null;
        this.finishOrder(robot, "FAILED");
        robot.state = "EVICTING";
        this.log("error", "연속 2회 실패 → 주문 FAILED, 팔 SAFE_POSE, " + robot.id + " EVICTING");
        return;
      }
      delete this.armJob.omx_pack;
      robot.cargo = null;
      robot.order.state = "CONVEYOR_OUT";
      this.conveyor.order = robot.order.id;
      this.conveyor.entry = true;
      this.conveyorOrder = robot.order;
      this.parcel = 0;
      this.sanity.total += 1;
      this.sanity.pass += 1;
      robot.order = null; // 주문(출고)과 로봇(출차) 상태는 분리 (INV-1)
      this.enterWaitClear(robot);
    }

    enterWaitClear(robot) {
      robot.state = "WAIT_CLEAR";
      robot.waitSince = this.time;
      robot.aged = false;
    }

    toCharge(robot) {
      this.reserve(robot, robot.chargeBay);
      this.go(robot, robot.chargeBay, "NAV_TO_CHARGE");
    }

    afterUndock(robot) {
      if (robot.order && robot.order.state === "ASSIGNED") {
        this.go(robot, robot.nextBay, "NAV_TO_BAY");
        return;
      }
      if (robot.order && (robot.order.state === "PICKING" || robot.order.state === "IN_TRANSIT")) {
        this.go(robot, robot.nextBay, "NAV_TO_BAY");
        robot.order.state = "IN_TRANSIT";
        return;
      }
      // 연속 배차: SOC >= 다음 주문(15%) + 복귀(8%) + 안전 마진(15%)
      const next = this.orders.find((o) => o.state === "CREATED");
      if (next && robot.at === "STAGE_PACK" && robot.soc >= 0.15 + 0.08 + 0.15) {
        const pick = ["PICK_A", "PICK_B"].find((p) => this.reserve(robot, p));
        if (pick) {
          next.state = "ASSIGNED";
          next.robot = robot.id;
          robot.order = next;
          this.fleet.chain += 1;
          robot.nextBay = pick;
          this.go(robot, pick, "NAV_TO_BAY");
          return;
        }
      }
      if (robot.soc < 0.38) this.log("warn", robot.id + " 배터리 마진 미달 → NAV_TO_CHARGE");
      this.toCharge(robot);
    }

    stepConveyor(dt) {
      const c = this.conveyor;
      if (c.state === "STOPPED") {
        c.exit = false;
        // 구동 래치: 입구 감지 AND omx_pack SAFE_POSE & IDLE AND E-Stop 미작동
        if ((c.entry || c.restart) && !this.armJob.omx_pack) {
          c.state = "RUNNING";
          c.elapsed = c.restart ? c.resumeElapsed : 0; // 정지 전 위치에서 이어 간다
          c.restart = false;
        }
        return;
      }
      if (c.state !== "RUNNING") return;
      c.elapsed += dt;
      this.parcel = Math.min(c.jam ? 0.7 : 1, c.elapsed / 3.5);
      if (c.elapsed > 0.5) c.entry = false;
      if (this.flags.flicker) {
        c.entry = Math.floor(c.elapsed * 10) % 2 === 0;
        if (c.elapsed > 1.5) {
          this.flags.flicker = false;
          c.entry = false;
          this.log("info", "입구 센서 깜빡임에도 벨트 RUNNING 래치 유지");
        }
      }
      if (this.parcel >= 1) {
        c.entry = false;
        c.state = "STOPPED";
        c.exit = true;
        if (this.conveyorOrder) this.conveyorOrder.state = "COMPLETED";
        this.kpi.done += 1;
        c.order = "";
        this.after(1, () => { this.parcel = null; c.exit = false; });
      } else if (c.elapsed >= 6) {
        c.state = "FAULT";
        c.jam = false;
        if (this.conveyorOrder) this.conveyorOrder.state = "FAILED";
        this.kpi.failed += 1;
        this.conditions.add("conveyor_jam");
        this.latch("conveyor", "컨베이어 이송 6.0초 타임아웃");
        this.after(4, () => { this.conditions.delete("conveyor_jam"); this.log("info", "출구 장애물 제거됨 — 래치는 유지"); });
      }
    }

    latch(by, reason) {
      if (this.estop.latched) return;
      if (this.fleet.latchedAt === null) this.fleet.latchedAt = this.wall;
      this.estop = { latched: true, by, reason };
      this.awaitingResume = false;
      for (const r of this.robots) {
        if (r.held === null) r.held = r.state; // Resume 전에 다시 래치돼도 최초 상태를 보존
        r.state = "ESTOP_LATCHED";
      }
      const c = this.conveyor;
      if (c.state === "RUNNING") {
        c.restart = true;
        c.resumeElapsed = c.elapsed;
      }
      if (c.state !== "FAULT") c.state = "ESTOP";
      this.log("error", "ESTOP_LATCHED: " + reason);
    }

    /** ISO 13850: 원인 제거 + 명시적 확인으로만 해제. 해제만으로는 재기동하지 않는다. */
    resetEstop(operator, confirmed) {
      if (!this.estop.latched) return "래치 상태가 아닙니다";
      if (!operator.trim() || !confirmed) return "작업자 ID 와 안전 확인 체크가 필요합니다";
      if (this.conditions.size || this.hbLostAt !== null) return "장애 원인이 아직 남아 있습니다";
      this.estop = { latched: false, by: "", reason: "" };
      this.awaitingResume = true;
      if (this.conveyor.state === "FAULT") {
        this.conveyor = { state: "STOPPED", entry: false, exit: false, elapsed: 0, order: "", jam: false };
        this.parcel = null;
      } else this.conveyor.state = "STOPPED";
      for (const r of this.robots) r.state = "RECOVERING"; // ESTOP_LATCHED 의 유일한 다음 상태
      this.log("info", "E-Stop Reset (" + operator.trim() + ") — '운전 재개' 전까지 정지 유지");
      return null;
    }

    /** UI 비상정지 버튼 (live 의 trigger_estop 에 해당). */
    triggerEstop(operator = DEFAULT_OPERATOR) { this.latch(operator, "UI emergency stop"); }

    resume(operator = DEFAULT_OPERATOR) {
      if (this.estop.latched || !this.awaitingResume || this.conditions.size || this.hbLostAt !== null) return;
      this.awaitingResume = false;
      this.fleet.mttr = this.wall - this.fleet.latchedAt;
      this.fleet.latchedAt = null;
      for (const r of this.robots) this.restore(r);
      this.log("info", "운전 재개 (" + operator + ")");
    }

    /** RECOVERING → E-Stop 직전 작업. 동결 RobotStateMachine 이 허용하는 전이만 쓴다. */
    restore(robot) {
      const held = robot.held;
      robot.held = null;
      if (held === "UNDOCKING" || held === "EVICTING") {
        this.enterWaitClear(robot); // 출차 인터록을 다시 통과해야 UNDOCKING
      } else if (held === "DOCKING" || held === "DOCKED_PICK" || held === "DOCKED_PACK") {
        const docked = held !== "DOCKING" || robot.resumeT !== null;
        robot.redock = { docked, t: robot.t };
        if (held !== "DOCKING") {
          this.startMove(robot, robot.at);
          robot.move.yaw = robot.pose.yaw;
        }
        robot.state = robot.goal.startsWith("CHG") ? "NAV_TO_CHARGE" : "NAV_TO_BAY";
      } else robot.state = held;
    }

    get driftOk() { return this.drift.m < DRIFT_LIMIT_M && this.drift.deg < DRIFT_LIMIT_DEG; }

    /** 컨베이어가 비어 있으면 시험용 박스를 입구에 올린다. */
    spawnParcel() {
      if (this.conveyor.state !== "STOPPED" || this.conveyor.entry || this.conveyor.restart || this.armJob.omx_pack) return;
      this.conveyor.entry = true;
      this.parcel = 0;
      this.conveyorOrder = null;
    }

    loseFmsHeartbeat(seconds, reason, onRestore) {
      this.hbLostAt = this.wall;
      this.after(0.5, () => this.latch("watchdog", reason));
      this.after(seconds, () => { this.hbLostAt = null; onRestore(); });
    }

    inject(scenario) {
      const handlers = {
        M1: () => { this.latch("fault_injection", "E-Stop 주입"); this.after(3, () => this.estop.latched && this.log("info", "원인 해소 상태이지만 자동 재개 차단 유지")); },
        M2: () => this.loseFmsHeartbeat(5, "/fms/heartbeat 500ms Watchdog 만료", () => this.log("info", "하트비트 복구 — 래치는 유지")),
        M3: () => (this.flags.occlude = true),
        M4: () => { this.conveyor.jam = true; this.spawnParcel(); },
        M5: () => (this.flags.packFail = true),
        M6: () => (this.flags.blockNext = 12),
        E1: () => { for (let i = 0; i < 5; i += 1) this.createOrder(); },
        E2: () => (this.flags.drop = true),
        E3: () => (this.flags.emptyPick = true),
        E4: () => this.loseFmsHeartbeat(4, "FMS 재시작 — heartbeat 단절", () => {
          for (const r of this.robots) this.log("info", "상태 Poll " + r.id + " " + (r.held || r.state) + " @" + r.at);
          this.log("info", "상태머신 재동기화 완료 — Reset·Resume 대기");
        }),
        E5: () => {
          const robot = this.robots.find((r) => r.state !== "CHARGING") || this.robots[0];
          robot.soc = 0.2;
          this.log("warn", robot.id + " SOC 20% 로 하향");
        },
        E6: () => { this.flags.flicker = true; this.spawnParcel(); },
        E7: () => (this.flags.blockNext = 45),
        E8: () => {
          this.drift = { m: 0.018, deg: 2.5 };
          this.log("error", "고정 카메라 드리프트 0.018m / 2.5° → 패킹 스킬 차단");
          this.after(10, () => { this.drift = { m: 0.003, deg: 0.4 }; this.log("info", "재캘리브레이션 완료 → 패킹 허용"); });
        },
        E9: () => (this.flags.hil = 8),
        E10: () => (this.flags.lowLight = true),
        E11: () => {
          this.flags.jitter = true;
          this.log("warn", "관제 Wi-Fi 지터 — 하트비트 500ms 이내, 주행 유지");
          this.after(5, () => {
            this.flags.jitter = false;
            this.loseFmsHeartbeat(0.8, "Wi-Fi 지터: 하트비트 공백 500ms 초과", () => this.log("info", "하트비트 재수신 — 래치는 유지"));
          });
        },
        E12: () => { this.flags.holdArm = 40; this.createOrder(); },
      };
      this.active.set(scenario.fault_code, this.wall + 12);
      this.log("fault", "주입 " + scenario.id + " " + scenario.label + " → 기대: " + scenario.expected);
      handlers[scenario.id]();
    }

    block(cell, seconds) {
      if (this.robots.some((r) => r.locks.has(cell))) {
        // 이미 로봇이 점유한 셀에는 겹쳐 놓지 않고 비는 즉시 적용한다.
        this.after(0.5, () => this.block(cell, seconds));
        return;
      }
      this.blocked.set(cell, this.time + seconds);
      this.log("warn", cell + " 점유 " + seconds + "초");
    }

    get halted() { return this.estop.latched || this.awaitingResume; }

    step(dt) {
      this.wall += dt;
      for (const timer of this.timers.filter((t) => t.at <= this.wall)) {
        this.timers.splice(this.timers.indexOf(timer), 1);
        timer.fn();
      }
      for (const [id, until] of this.active) if (this.wall > until) this.active.delete(id);
      if (this.halted) return;
      this.time += dt;
      for (const [cell, until] of this.blocked) {
        if (this.time >= until) {
          this.blocked.delete(cell);
          this.log("info", cell + " 클리어");
        }
      }
      if (this.flags.drop) {
        // 이미 한 번 떨어뜨린 주문을 우선한다. 첫 낙하는 재상차할 픽업 베이가 비어 있을 때만 적용한다
        // (통로에 선 채 베이를 기다리면 순환로가 막힌다).
        const carrying = this.robots.filter((r) => r.cargo && r.order && r.state === "NAV_TO_BAY" && !r.move && RING.includes(r.at));
        const freeBay = ["PICK_A", "PICK_B"].find((p) => !this.reserved[p]);
        const robot = carrying.find((r) => r.order.drops) || (freeBay && carrying[0]);
        if (robot) {
          robot.order.drops = (robot.order.drops || 0) + 1;
          if (robot.order.drops === 1) {
            this.reserve(robot, freeBay);
            robot.nextBay = freeBay;
          }
          this.flags.drop = false;
          robot.cargo = null;
          robot.dropped = true;
          robot.state = "RECOVERING";
          robot.t = 0;
          robot.path = [];
          this.log("error", robot.id + " 주행 중 화물 낙하 감지 → 정지");
        }
      }
      if (this.flags.hil && this.armJob.omx_pack) this.flags.hil = Math.max(0, this.flags.hil - dt);
      for (const robot of this.robots) this.stepRobot(robot, dt);
      this.measureClearance();
      this.stepConveyor(dt);
      if (this.orders.filter((o) => o.state === "CREATED").length < 2) this.createOrder();
    }

    /** 3대의 차체 간격 실측. 겹침은 시작 시점에 한 번 센다. */
    measureClearance() {
      const f = this.fleet;
      this.robots.forEach((a, i) => this.robots.slice(i + 1).forEach((b) => {
        const gap = PRJ.live.bodyClearance(a.pose, b.pose);
        const key = a.id + b.id;
        if (f.clearance === null || gap < f.clearance) f.clearance = gap;
        if (gap > 0) f.touching.delete(key);
        else if (!f.touching.has(key)) {
          f.touching.add(key);
          f.collisions += 1;
        }
      }));
    }

    /** 현재 위치에서 목적지까지 남은 cell_id 열 (프리뷰 순환로 기준). */
    plannedPath(robot) {
      if (robot.state === "WAIT_CLEAR") return [STAGE_OF[robot.at]].filter(Boolean);
      if (!["UNDOCKING", "NAV_TO_BAY", "NAV_TO_WAIT", "NAV_TO_CHARGE", "DOCKING"].includes(robot.state)) return [];
      const cells = robot.move ? [robot.move.to] : [];
      if (robot.state === "UNDOCKING" || robot.state === "DOCKING") return cells;
      cells.push(...robot.path);
      if (robot.goal && robot.at !== robot.goal && cells[cells.length - 1] !== robot.goal) cells.push(robot.goal);
      return cells;
    }

    fleetKpis() {
      const f = this.fleet;
      return {
        orders_completed: this.kpi.done, orders_failed: this.kpi.failed,
        throughput_orders_per_min: this.time > 0 ? (this.kpi.done * 60) / this.time : 0,
        chain_dispatch_count: f.chain, obb_collisions: f.collisions, min_inter_robot_clearance_m: f.clearance,
        deadlocks: f.deadlocks, max_dock_err_m: f.dockM, max_dock_yaw_err_rad: f.dockRad, last_mttr_sec: f.mttr,
      };
    }

    armState(name) {
      const job = this.armJob[name];
      const pose = job ? armMotion(name, job.side, job.t) : SAFE.concat(0.056);
      const packing = this.orders.find((o) => o.state === "PACKING");
      const mode = name === "omx_pick" ? "RULE" : this.flags.hil && job ? "TELEOP" : (packing && packing.mode) || "RULE";
      return {
        joint_positions: pose.slice(0, 4), gripper_width_m: pose[4], safe_pose_verified: !job, skill_idle: !job,
        active_mode: mode, workspace_locked: !!job,
      };
    }

    /** INTERFACES §5.2 와 같은 모양의 telemetry_tick 을 만든다. */
    telemetry() {
      const locks = [];
      for (const r of this.robots) for (const cell of r.locks) locks.push({ cell_id: cell, owner_robot_id: r.id, occupied: r.at === cell, workspace_locked: r.wsWaitSince !== null && r.at === cell });
      for (const cell of this.blocked.keys()) locks.push({ cell_id: cell, owner_robot_id: "", occupied: true, workspace_locked: false });
      const finished = this.kpi.done + this.kpi.failed;
      return {
        schema_version: SCHEMA.schema_version, type: "telemetry_tick", timestamp_ms: Date.now(), sim_time_sec: this.time,
        robots: this.robots.map((r) => ({
          robot_id: r.id, state: r.state, order_id: r.order ? r.order.id : "",
          pose: { x: r.pose.x, y: r.pose.y, yaw: r.pose.yaw }, battery_soc: r.soc,
          current_bay_id: LAYOUT.bays[r.at] ? r.at : "", dock_lateral_err_m: r.dockErr[0], dock_yaw_err_rad: r.dockErr[1],
          rear_lidar_clear: r.rearClear, error_code: 0,
        })),
        arms: { omx_pick: this.armState("omx_pick"), omx_pack: this.armState("omx_pack") },
        conveyor: {
          state: this.conveyor.state,
          entry_detected: this.conveyor.entry, exit_detected: this.conveyor.exit,
          running_elapsed_sec: this.conveyor.state === "RUNNING" ? this.conveyor.elapsed : 0, active_order_id: this.conveyor.order,
        },
        orders: this.orders.map((o) => ({
          order_id: o.id, episode_id: "EP-DEMO-" + o.n + "-A" + o.pack, robot_id: o.robot, item_color: o.color,
          state: o.state, pick_attempt: o.pick, pack_attempt: o.pack, error_code: 0,
        })),
        cell_locks: locks, active_faults: Array.from(this.active.keys()),
        planned_paths: Object.fromEntries(this.robots.map((r) => [r.id, this.plannedPath(r)])),
        bay_reservations: Object.fromEntries(Object.entries(this.reserved).filter(([bay]) => PRJ.live.RESERVABLE.includes(bay))),
        fleet_kpis: this.fleetKpis(),
        kpi: {
          orders_completed: this.kpi.done, orders_failed: this.kpi.failed,
          e2e_success_rate: finished ? this.kpi.done / finished : 1, collisions: 0, deadlocks: 0, avg_mttr_sec: 0,
        },
        learning_state: this.learningState(),
      };
    }

    learningState() {
      const packing = this.orders.find((o) => o.state === "PACKING");
      const teleop = this.armState("omx_pack").active_mode === "TELEOP";
      return {
        episode_id: packing ? "EP-DEMO-" + packing.n + "-A" + packing.pack : "",
        skill_mode: this.armState("omx_pack").active_mode, is_human_intervention: teleop,
        sanity_pass_rate: this.sanity.total ? this.sanity.pass / this.sanity.total : null,
        promoted_episodes: this.sanity.pass, rejected_episodes: this.sanity.total - this.sanity.pass,
        camera_drift_m: this.drift.m, camera_drift_deg: this.drift.deg, camera_drift_ok: this.driftOk,
      };
    }

    safety() {
      const heartbeats = {};
      for (const node of SCHEMA.enums.watchdog_node) {
        const age = node !== "fms" ? 20 + Math.random() * 60
          : this.hbLostAt !== null ? (this.wall - this.hbLostAt) * 1000
          : this.flags.jitter ? 150 + Math.random() * 300 : 20 + Math.random() * 60;
        heartbeats[node] = { received: true, age_ms: age, healthy: true, ok: age <= 500 };
      }
      return {
        schema_version: SCHEMA.schema_version, type: "safety_state", timestamp_ms: Date.now(),
        estop_latched: this.estop.latched, resume_required: this.estop.latched || this.awaitingResume,
        hardware_estop_active: false, active_faults: Array.from(this.conditions),
        latched_by: this.estop.by, reason: this.estop.reason, heartbeats,
        conveyor_interlock_ready: !this.armJob.omx_pack && !this.halted, wait_clear_blocks: [],
      };
    }
  }

  PRJ.DemoSim = DemoSim;

  // -------------------------------------------------------------------- 앱
  const $ = (id) => document.getElementById(id);
  const { formatFault, faultCodes } = PRJ.live;

  function log(level, message) {
    const item = document.createElement("li");
    item.className = level;
    item.textContent = new Date().toLocaleTimeString("ko-KR", { hour12: false }) + "  " + message;
    $("log").prepend(item);
    while ($("log").children.length > 60) $("log").lastChild.remove();
  }

  function table(body, rows) {
    body.replaceChildren(...rows.map((row) => {
      const tr = document.createElement("tr");
      for (const value of row) {
        const td = document.createElement("td");
        td.textContent = value;
        tr.appendChild(td);
      }
      return tr;
    }));
  }

  /** LIVE 연결 직후, 첫 서버 프레임 전의 '미수신' 상태. */
  const emptyTelemetry = () => ({
    robots: [], arms: {}, conveyor: { state: "미수신", entry_detected: false, exit_detected: false, running_elapsed_sec: 0 },
    orders: [], cell_locks: [], active_faults: [], kpi: null, learning_state: null,
    planned_paths: {}, bay_reservations: {}, fleet_kpis: null,
  });

  async function main() {
    const params = new URLSearchParams(location.search);
    let mode = "preview"; // preview | live | lost
    let sim = new DemoSim(log);
    let telemetry = sim.telemetry();
    let safety = sim.safety();
    let safetyAt = performance.now();

    const wsOff = params.get("ws") === "off";
    const url = params.get("ws") || SCHEMA.url;
    const armTracker = PRJ.live.createArmTracker(armMotion, SAFE);
    const parcelTracker = PRJ.live.createParcelTracker();
    let arms = {};
    let frameDt = 0;

    const host = $("view");
    const options = {
      force2d: params.get("renderer") === "2d",
      onFallback: (reason) => log("warn", "3D 렌더러를 쓸 수 없어 Canvas 2.5D 로 표시: " + reason),
      onContextLost: async () => {
        view.dispose();
        view = await PRJ.warehouse.createWarehouseView(host, { force2d: true });
        log("warn", "WebGL 컨텍스트 소실 → Canvas 2.5D 전환");
      },
    };
    let view = await PRJ.warehouse.createWarehouseView(host, options);
    $("renderer-kind").textContent = view.kind === "webgl" ? "WebGL 3D" : "Canvas 2.5D";
    $("view-quarter").addEventListener("click", () => view.setView("quarter"));
    $("view-top").addEventListener("click", () => view.setView("top"));

    const client = new PRJ.telemetry.TelemetryClient(url, {
      onStatus: (status) => {
        const next = status === "live" ? "live" : status === "lost" ? "lost" : mode;
        if (next !== mode) {
          mode = next;
          if (mode === "live") {
            // 프리뷰의 모의값이 LIVE 배지 아래 남지 않게 즉시 비우고 다시 그린다.
            telemetry = emptyTelemetry();
            safety = null;
            safetyAt = performance.now();
          }
          renderSafety();
          renderHud();
          log(mode === "live" ? "info" : "error", mode === "live" ? "FMS 게이트웨이 연결됨" : "FMS 연결 끊김 — 마지막 수신 상태를 표시하며 재연결합니다");
        }
      },
      onMessage: (msg) => {
        if (msg.type === "telemetry_tick") telemetry = msg;
        else if (msg.type === "safety_state") { safety = msg; safetyAt = performance.now(); }
        else {
          for (const [code, wait] of pending) if (!msg.accepted && wait.request === msg.request_id) pending.delete(code);
          log(msg.accepted ? "info" : "error", "ack " + msg.command + ": " + (msg.accepted ? "수락 " : "거부 ") + msg.message);
        }
      },
      onInvalid: (reason) => log("error", "수신 메시지 폐기: " + reason),
    });
    if (!wsOff) client.connect();

    // 3단계 v3: ACT 패널 명령은 LIVE 면 게이트웨이로, 프리뷰면 모의 상태로 보낸다.
    const actPreview = PRJ.act.createPreview(armMotion);
    let actView = null;
    const actPanel = PRJ.act.createActPanel({
      log,
      isPreview: () => mode === "preview",
      send: (type, body) => {
        if (mode !== "preview") return !!client.send(type, body);
        actPreview.command(type, body, performance.now());
        return true;
      },
      onDemoStart: () => {
        if (mode === "preview") for (const color of COLORS) sim.createOrder(color, "ACT");
      },
    });

    // LIVE 에서 이미 활성인 장애를 다시 누르면 해제한다. 주입 장애가 남아 있으면 Reset 이 거부된다.
    const faultEntries = () => telemetry.active_faults.concat(safety ? safety.active_faults : []);
    const activeFaults = () => faultCodes(mode === "preview" ? telemetry.active_faults : faultEntries());
    const pending = new Map(); // fault_code → { wanted, until, request }
    const panel = PRJ.faults.createFaultPanel($("faults"), (scenario) => {
      if (mode === "preview") {
        sim.inject(scenario);
        return;
      }
      const waiting = pending.get(scenario.fault_code);
      if (waiting && performance.now() < waiting.until) return;
      const clear = activeFaults().has(scenario.fault_code);
      const sent = client.send("inject_fault", { fault_code: scenario.fault_code, target_id: "system", params: {}, clear });
      if (!sent) {
        log("error", "전송 실패: 게이트웨이 미연결");
        return;
      }
      pending.set(scenario.fault_code, { wanted: !clear, until: performance.now() + 1500, request: sent.request_id });
      renderFaults();
      log("fault", (clear ? "해제 요청 " : "주입 요청 ") + scenario.fault_code);
    });

    const operatorId = () => $("operator-id").value.trim();
    $("btn-estop").addEventListener("click", () => {
      // 비상정지는 입력칸이 비어도 막지 않는다.
      const operator = operatorId() || DEFAULT_OPERATOR;
      if (mode === "preview") {
        sim.triggerEstop(operator);
        return;
      }
      if (client.send("trigger_estop", { operator_id: operator, reason: "UI emergency stop" })) {
        log("warn", "E-Stop 요청 전송 — safety_state 로 래치를 확인하세요");
      } else log("error", "E-Stop 전송 실패! 물리 E-Stop 을 사용하세요");
    });

    $("reset-form").addEventListener("submit", (event) => {
      event.preventDefault();
      const operator = $("operator-id").value;
      const confirmed = $("confirm-clear").checked;
      $("confirm-clear").checked = false; // 매 Reset 마다 다시 확인
      if (mode === "preview") {
        const problem = sim.resetEstop(operator, confirmed);
        if (problem) log("error", "Reset 거부: " + problem);
        return;
      }
      if (!operator.trim() || !confirmed) log("error", "작업자 ID 와 안전 확인 체크가 필요합니다");
      else if (!client.send("reset_estop", { operator_id: operator.trim(), confirm_clear: true, reason: "dashboard operator confirm" })) {
        log("error", "Reset 전송 실패: 게이트웨이 미연결");
      }
    });
    $("btn-resume").addEventListener("click", () => {
      const operator = operatorId();
      if (!operator) log("error", "작업자 ID 를 입력해야 운전을 재개할 수 있습니다");
      else if (mode === "preview") sim.resume(operator);
      else if (client.send("resume_operation", { operator_id: operator })) log("warn", "운전 재개 요청 전송");
      else log("error", "운전 재개 전송 실패: 게이트웨이 미연결");
    });
    function placeOrders(count) {
      const chosen = $("order-color").value;
      const packMode = $("pack-mode").value;
      const offset = Math.floor(Math.random() * 3);
      let sent = 0;
      for (; sent < count; sent += 1) {
        const color = chosen || COLORS[(offset + sent) % 3];
        if (mode === "preview") sim.createOrder(color, packMode);
        else if (!client.send("create_order", { item_color: color, priority: 1, pack_mode: packMode })) break;
      }
      if (sent < count) log("error", "주문 전송 실패 (" + sent + "/" + count + ")");
      else log("info", "주문 " + count + "건 발주 · " + (chosen || "색상 자동") + " · " + packMode);
    }
    $("btn-order").addEventListener("click", () => placeOrders(1));
    $("btn-order-batch").addEventListener("click", () => placeOrders(5));

    function renderFaults() {
      const active = activeFaults();
      const now = performance.now();
      for (const [code, wait] of pending) if (active.has(code) === wait.wanted || now >= wait.until) pending.delete(code);
      panel.setActive(active, new Set(pending.keys()));
    }

    function renderSafety() {
      const age = performance.now() - safetyAt;
      const stale = mode === "lost" || (mode === "live" && age > 2500);
      for (const node of SCHEMA.enums.watchdog_node) {
        const dog = safety && !stale ? safety.heartbeats[node] : null;
        const led = $("hb-" + node);
        led.className = "led " + (!dog ? "unknown" : dog.ok ? "ok" : "bad");
        led.nextElementSibling.textContent = dog && dog.received !== false && typeof dog.age_ms === "number"
          ? node + " " + Math.round(dog.age_ms) + "ms" : node + (safety && !dog ? " ?" : " 미수신");
      }
      const latched = !!safety && safety.estop_latched;
      const waiting = !!safety && !latched && safety.resume_required;
      let text = "";
      if (!safety) text = "⚠ 안전 상태 미수신(대기)";
      else if (latched) text = "⚠ ESTOP_LATCHED (" + formatFault(safety.latched_by || "unknown") + ") " + safety.reason;
      else if (waiting) text = "E-Stop 래치 해제됨 — 운전 재개(Resume) 대기 중 (자동 기동 차단)";
      if (stale) text = text ? text + " · 수신 끊김" : "⚠ 안전 상태 수신 끊김 — 현재 상태를 알 수 없습니다";
      const banner = $("estop-banner");
      banner.hidden = !text;
      banner.classList.toggle("waiting", waiting && !stale);
      banner.textContent = text;
      $("btn-resume").hidden = !(waiting && mode !== "lost");
    }

    function renderHud() {
      const badge = $("mode-badge");
      badge.className = "badge " + mode;
      badge.textContent = {
        preview: wsOff ? "오프라인 프리뷰 (모의 동작)" : "재연결 대기 (오프라인 프리뷰 · 모의 동작)",
        live: "LIVE 연결됨",
        lost: "재연결 대기 (연결 끊김 · 마지막 수신 상태)",
      }[mode];
      renderFaults();
      renderFleet(PRJ.live.normalizeKpis(telemetry.fleet_kpis, telemetry.kpi));
      table($("robot-rows"), telemetry.robots.map((r) => [
        r.robot_id, r.state, Math.round(r.battery_soc * 100) + "%",
        (r.dock_lateral_err_m * 100).toFixed(1) + "cm / " + ((r.dock_yaw_err_rad * 180) / Math.PI).toFixed(1) + "°",
      ]));
      table($("order-rows"), telemetry.orders.slice(-6).reverse().map((o) => [o.order_id, o.state, o.robot_id || "-"]));
      const k = telemetry.kpi;
      $("kpi").textContent = k
        ? "완료 " + k.orders_completed + " · 실패 " + k.orders_failed + " · 성공률 " + Math.round((k.e2e_success_rate || 0) * 100) + "%"
        : "미수신(대기)";
      const c = telemetry.conveyor;
      $("conveyor-state").textContent = "컨베이어 " + c.state + " · 입구 " + (c.entry_detected ? "감지" : "-") + " · 출구 " + (c.exit_detected ? "감지" : "-");
      list($("fault-list"), faultEntries());
      list($("block-list"), safety && safety.wait_clear_blocks ? [].concat(safety.wait_clear_blocks) : []);
      table($("arm-rows"), PRJ.live.ARM_NAMES.filter((name) => arms[name]).map((name) => {
        const arm = arms[name];
        return [
          name, arm.joint_positions.map((v) => v.toFixed(2)).join(" "), Math.round(arm.gripper_width_m * 1000) + "mm",
          (arm.skill_idle === false ? "동작" : arm.safe_pose_verified ? "SAFE_POSE" : "대기") + (arm.active_mode ? " · " + arm.active_mode : ""),
          arm.source !== "server" ? "추정" : mode === "preview" ? "모의" : "서버",
        ];
      }));
      renderLearning(telemetry.learning_state);
      actPanel.render(actView);
    }

    function list(host, entries) {
      const lines = Array.from(new Set(entries.map(formatFault)));
      host.replaceChildren(...(lines.length ? lines : ["없음"]).map((line) => {
        const item = document.createElement("li");
        item.textContent = line;
        return item;
      }));
    }

    function renderFleet(k) {
      const show = (id, value, format, bad) => {
        const node = $(id);
        node.textContent = value === null ? "-" : format(value);
        node.parentElement.classList.toggle("bad", value !== null && !!bad && bad(value));
      };
      const fixed = (digits, unit) => (v) => v.toFixed(digits) + (unit || "");
      show("kpi-done", k.completed, String);
      show("kpi-failed", k.failed, String);
      show("kpi-throughput", k.throughput, fixed(2));
      show("kpi-chain", k.chain, String);
      show("kpi-collisions", k.collisions, String, (v) => v > 0);
      show("kpi-clearance", k.clearanceCm, fixed(1, " cm"), (v) => v <= 0);
      show("kpi-deadlocks", k.deadlocks, String, (v) => v > 0);
      show("kpi-dock-cm", k.dockCm, fixed(2, " cm"), (v) => v > 1.5);
      show("kpi-dock-deg", k.dockDeg, fixed(2, "°"), (v) => v > 3);
      show("kpi-mttr", k.mttr, fixed(1, " s"));
    }

    function renderLearning(state) {
      const note = mode === "preview" ? " (모의값)" : "";
      const num = (value, format) => (typeof value === "number" ? format(value) : "-");
      const show = (id, value) => ($(id).textContent = state ? value : "미수신(대기)");
      const s = state || {};
      show("episode-id", s.episode_id || "-");
      show("skill-mode", s.skill_mode || "-");
      show("hil", s.is_human_intervention === true ? "개입 중 (마스킹)" : s.is_human_intervention === false ? "없음" : "-");
      show("sanity", num(s.sanity_pass_rate, (v) => Math.round(v * 100) + "%")
        + " · 승격 " + num(s.promoted_episodes, String) + " · 반려 " + num(s.rejected_episodes, String) + note);
      show("drift", num(s.camera_drift_m, (v) => (v * 100).toFixed(2) + " cm") + " / " + num(s.camera_drift_deg, (v) => v.toFixed(1) + "°")
        + (s.camera_drift_ok === true ? " · 정상" : s.camera_drift_ok === false ? " · 차단" : "") + note);
    }

    function world() {
      const cargo = {};
      for (const o of telemetry.orders) if (o.state === "IN_TRANSIT" || o.state === "PACKING") cargo[o.robot_id] = o.item_color;
      let parcel = null;
      if (mode === "preview") {
        for (const r of sim.robots) { if (r.cargo) cargo[r.id] = r.cargo; else delete cargo[r.id]; }
        parcel = sim.parcel;
      } else parcel = parcelTracker(telemetry.conveyor, mode === "live" ? frameDt : 0);
      const frozen = mode === "lost" || telemetry.conveyor.state === "ESTOP" || telemetry.conveyor.state === "FAULT"
        || !!(safety && (safety.estop_latched || safety.resume_required));
      arms = armTracker.resolve(telemetry, frameDt, frozen);
      actView = mode === "preview" ? actPreview.telemetry(performance.now(), arms.omx_pack) : telemetry.act_telemetry || null;
      return Object.assign({}, telemetry, { arms, cargo, parcel, act: actView });
    }

    let last = performance.now();
    let hudAt = 0;
    let safetyRenderAt = 0;
    function frame(now) {
      const dt = Math.min(0.1, Math.max(0, (now - last) / 1000));
      last = now;
      if (mode === "preview") {
        sim.step(dt);
        telemetry = sim.telemetry();
      }
      frameDt = dt;
      view.update(world(), dt);
      if (now - safetyRenderAt > 100) {
        safetyRenderAt = now;
        if (mode === "preview") { safety = sim.safety(); safetyAt = now; }
        renderSafety();
      }
      if (now - hudAt > 250) { hudAt = now; renderHud(); }
      requestAnimationFrame(frame);
    }
    log("info", wsOff ? "프리뷰 시작 — 게이트웨이 접속 안 함(?ws=off)" : "프리뷰 시작 — 게이트웨이(" + url + ")에 연결되면 LIVE 로 전환됩니다");
    requestAnimationFrame(frame);
    PRJ.app = {
      get sim() { return sim; }, get mode() { return mode; }, get view() { return view; },
      get telemetry() { return telemetry; }, get safety() { return safety; }, get arms() { return arms; },
    };
  }

  main();
})();
