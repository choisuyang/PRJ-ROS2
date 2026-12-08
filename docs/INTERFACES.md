# PRJ-ROS2 인터페이스·스키마 동결 명세서 (`INTERFACES.md`, v1.2)

> **문서 상태**: 0단계 코어 동결 및 3단계 §5.2~§6(`schema_version: "1.2"`) 확장 반영본 (SSOT: `docs/PLAN.md` v2.4, `docs/HARNESS.md` v2.0, `docs/DECISIONS.md` ADR-001~007)
> **적용 타겟**: Ubuntu 22.04 LTS + ROS 2 Humble + Gazebo Harmonic (`ADR-005`/`ADR-006`), Python 3.12 실행 미러(`prj_ros2_interfaces_py`) 및 3단계 로컬 TCP ACT 추론 브리지 1:1 동기화
> **변경 통제**: 0단계 동결 이후 토픽·서비스·액션·상태머신·WebSocket 스키마 변경 시 반드시 **Gate 0(`[AG] 기획봇`) 사전 승인**을 거쳐야 한다.

---

## 1. TF 트리 표준, 정준 셀 좌표 및 좌표계 규약

### 1.1 전역 TF 원칙 및 물리 규격 동결
- **단일 글로벌 TF**: 모든 로봇·장비는 단일 `/tf`, `/tf_static` 토픽을 공유하며, 공통 전역 기준 프레임은 `map`이다.
- **로봇별 `frame_prefix`**: 다중 로봇 TF 충돌 방지를 위해 모든 AMR과 고정 팔은 네임스페이스 기반 `frame_prefix`를 사용한다.
- **초기 위치 주입**: 각 AMR(`tb3_1..3`)은 기동 시 담당 충전 베이 좌표(`CHG_1..3`)로 `/tb3_i/initialpose`를 자동 발행해 AMCL 수렴 시간을 단축한다.
- **LiDAR 마스킹**: 각 AMR의 `tb3_i/base_scan`은 `laser_filters`로 상부 트레이 기둥 각도 구간을 마스킹한 뒤 Nav2 및 후방 출차 안전 계층에 공급한다.
- **TurtleBot3 Waffle 외형 및 트레이 TF 동결**:
  - 차체 실측 외형: **`L = 0.281 m` (전후 길이), `W = 0.306 m` (좌우 폭)**
  - 고정 정적 TF (`tb3_i/base_footprint → tb3_i/tray_center_frame`): **`dx = +0.080 m, dy = 0.000 m, dz = +0.220 m`** (차체 중심 기준 전방 +8.0cm, 상부 트레이 바닥 기준 높이 22.0cm; 물체 파지 중심 `z ≈ 0.235 m`).
- **OMX `SAFE_POSE` 공식 관절 벡터 동결**:
  - **`SAFE_POSE_Q_RAD = (0.0, -1.05, 0.35, 0.70)` rad** (`q1..q4`), 전 관절 홈 판정 허용오차 **`±0.03 rad`** AND `skill_idle == true` 동시 충족 시에만 `safe_pose_verified = true`.

### 1.2 표준 TF 트리 계층 및 창고 정준 셀(`cell_id`) 좌표표
```text
map
├── tb3_1/odom ──▶ tb3_1/base_footprint ──▶ tb3_1/base_link
│                    │                        ├── tb3_1/base_scan
│                    │                        └── tb3_1/camera_rgb_frame ──▶ tb3_1/camera_rgb_optical_frame
│                    └── tb3_1/tray_center_frame (static: dx=+0.080m, dy=0.000m, dz=+0.220m)
├── tb3_2/odom ──▶ tb3_2/base_footprint ──▶ tb3_2/base_link (동일 하위 구조)
├── tb3_3/odom ──▶ tb3_3/base_footprint ──▶ tb3_3/base_link (동일 하위 구조)
├── omx_pick/world (z=+0.180m 단상, +X는 통로 법선 대비 +90° 회전 배치)
│     └── omx_pick/link1 ──▶ link2 ──▶ link3 ──▶ link4 ──▶ link5 ──▶ omx_pick/end_effector_link
├── omx_pack/world (z=+0.180m 단상, +X는 패킹-컨베이어 축 대비 +90° 회전 배치)
│     ├── omx_pack/link1 ──▶ link2 ──▶ link3 ──▶ link4 ──▶ link5 ──▶ omx_pack/end_effector_link
│     │                                                               └── omx_pack/camera_wrist_optical_frame
│     └── omx_pack/camera_overhead_optical_frame (고정 오버헤드 카메라)
├── conveyor_frame
│     ├── conveyor_entry_sensor_frame
│     └── conveyor_exit_sensor_frame
└── aruco_markers (static TF, DICT_4X4_50, 벽면 고정 높이)
      ├── aruco_01_frame (충전 슬롯 1, CHG_1)
      ├── aruco_02_frame (충전 슬롯 2, CHG_2)
      ├── aruco_03_frame (충전 슬롯 3, CHG_3)
      ├── aruco_11_frame (픽업 부채꼴 슬롯 A, PICK_A)
      ├── aruco_12_frame (픽업 부채꼴 슬롯 B, PICK_B)
      ├── aruco_21_frame (패킹 단일 슬롯 A, PACK_A)
      └── aruco_90_frame (고정 오버헤드 카메라 자세 드리프트 기준 마커)
```

#### 창고 정준 `cell_id` 목록 및 2D 기준 좌표 (`map` 프레임, `x, y [m]`, `yaw [rad] == Pose2D.theta`)
> ROS 2 `geometry_msgs/Pose2D`의 `theta` 필드는 WebSocket JSON의 `pose.yaw`와 동일한 `map` 프레임 기준 반시계 방향 라디안 각도(`[-pi, +pi]`)로 1:1 매핑된다 (`omx_pick` 단상 원점 `(1.60, 2.75)`, `omx_pack` 단상 원점 `(4.00, 0.80)`, 통로 격자 간격 `0.80 m`, 모든 셀 쌍 중심 간격 `>= 0.556 m` 무충돌 보장 및 스테이징→베이 ArUco 직선 광축 100% 정렬).

| 정준 `cell_id` | 분류 | `x [m]` | `y [m]` | `yaw / Pose2D.theta [rad]` | 비고 |
|---|---|---:|---:|---:|---|
| `CHG_1` | 충전 베이 1 | `0.000` | `1.600` | `3.1416` (`180°`) | ArUco ID `01`, 초기 `tb3_1` 스폰 |
| `CHG_2` | 충전 베이 2 | `0.000` | `0.800` | `3.1416` (`180°`) | ArUco ID `02`, 초기 `tb3_2` 스폰 |
| `CHG_3` | 충전 베이 3 | `0.000` | `0.000` | `3.1416` (`180°`) | ArUco ID `03`, 초기 `tb3_3` 스폰 |
| `CORR_0_0` ~ `CORR_2_2` | 통로 격자 (3×3, 0.80m) | `0.800, 1.600, 2.400` | `0.000, 0.800, 1.600` | `0.0` (가변) | WHCA\* ADG 셀 Lock 대상 (`CORR_<col>_<row>`) |
| `STAGE_PICK_A` | 픽업 A 스테이징 | `0.846` | `2.172` | `0.6545` (`+37.5°`) | `PICK_A`에서 `-37.5°` 후방 `0.60m` 직선 광축 정렬 (`CORR_0_2`와 `0.574m` 이격) |
| `STAGE_PICK_B` | 픽업 B 스테이징 | `2.354` | `2.172` | `2.4871` (`+142.5°`) | `PICK_B`에서 `-142.5°` 후방 `0.60m` 직선 광축 정렬 (`CORR_2_2`와 `0.574m` 이격) |
| `PICK_A` | 픽업 부채꼴 슬롯 A | `1.322` | `2.537` | `0.6545` (`+37.5°`) | ArUco ID `11`, `omx_pick` `(1.60, 2.75)` 기준 `r_tray=0.27m, r_base=0.35m` 정면 도킹 |
| `PICK_B` | 픽업 부채꼴 슬롯 B | `1.878` | `2.537` | `2.4871` (`+142.5°`) | ArUco ID `12`, `omx_pick` `(1.60, 2.75)` 기준 `r_tray=0.27m, r_base=0.35m` 정면 도킹 |
| `WAIT_PACK` | 패킹 전용 대기 셀 | `3.200` | `1.600` | `-1.5708` (`-90°`) | `CORR_2_2`에서 +X로 `0.80m` 완전 분리된 전용 대기 셀 |
| `STAGE_PACK` | 패킹 스테이징 | `3.050` | `0.800` | `0.0000` (`0°`) | `CORR_2_1`과 `0.65m`, `PACK_A`와 `0.62m` `0°` 직선 광축 정렬 |
| `PACK_A` | 패킹 단일 슬롯 A | `3.670` | `0.800` | `0.0000` (`0°`) | ArUco ID `21`, `omx_pack` `(4.00, 0.80)` 기준 `r_tray=0.25m, r_base=0.33m` 정면 도킹 |

### 1.3 ArUco 마커 ID 및 물리 배치 동결표
| 마커 ID | 구역 / 베이 ID | 규격 | 배치 규칙 및 검증 기준 |
|---|---|---|---|
| `01`, `02`, `03` | `CHG_1` ~ `CHG_3` | `DICT_4X4_50` | 1열 밀착 3슬롯, 슬롯 중심 간격 `>= 0.50 m` (정준 `0.80 m`), 벽면 고정 높이 |
| `11`, `12` | `PICK_A`, `PICK_B` | `DICT_4X4_50` | `omx_pick` 베이스 원점 기준 트레이 중심 반경 **`r_tray = 0.26~0.28 m` (공칭 `0.27 m`)**, 부채꼴 반각 **`±50.0° ~ ±55.0°` (공칭 `±52.5°`)** 정면 도킹 (`tray_offset=+0.080m`, 최악 도킹 공차 `±0.015m, ±3.0°`에서도 2대 Waffle 차체 간격 `> +0.05 m` 보장) |
| `21` | `PACK_A` | `DICT_4X4_50` | `omx_pack` 단일 고정 시점 작업 슬롯(`r_tray=0.25m`) + 별도 대기 셀(`WAIT_PACK`) 분리 |
| `90` | `DRIFT_REF` | `DICT_4X4_50` | `omx_pack` 고정 오버헤드 카메라 시야 내 상시 노출, 실행 전 **`translation_drift_m >= 0.015 m` (1.5 cm) OR `rotation_drift_deg >= 2.0°`** 감지 시 즉시 경보 및 실행 차단(`camera_drift_ok = false`) |

> **4-DOF Base Yaw Dead-zone 회피 마운팅 규약**: OpenMANIPULATOR-X `joint1` 물리 가동 범위는 `[-2.8274, +2.8274] rad (±162°)`이므로 `±180°` 방향에 36° 케이블 사각이 존재한다. `omx_pick/world`와 `omx_pack/world`의 `+X` 축은 작업 대칭축 대비 `+90°` 회전 장착한다. `PICK_A/B`가 `±55°` 최대 반각일 때도 `joint1`은 `[-145°, -35°]` 구간에 머물러 `±162°` 한계 대비 최소 `17°` 이상 여유를 확보한다.

---

## 2. DDS 및 네트워크/시뮬레이션 부하 보호

### 2.1 ROS 2 DDS 표준 설정
- **`ROS_DOMAIN_ID`**: `42` (프로젝트 전용 고정)
- **`RMW_IMPLEMENTATION`**: `rmw_cyclonedds_cpp`
- **Discovery 방식**: 멀티캐스트 브로드캐스트 폭주 차단을 위해 **CycloneDDS Unicast** 고정 (`AllowMulticast=false`, 명시적 피어 목록 사용).

```xml
<?xml version="1.0" encoding="UTF-8" ?>
<!-- config/cyclonedds_unicast.xml (ROS_DOMAIN_ID=42) -->
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="42">
    <General>
      <Interfaces>
        <NetworkInterface autodetermine="true" priority="default" multicast="false" />
      </Interfaces>
      <AllowMulticast>false</AllowMulticast>
      <MaxMessageSize>65500B</MaxMessageSize>
    </General>
    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>64</MaxAutoParticipantIndex>
      <Peers>
        <Peer address="127.0.0.1" />
        <!-- 실기 연동 시 FMS PC / TB3 1..3 고정 IP 추가 -->
        <!-- <Peer address="192.168.50.10" /> -->
        <!-- <Peer address="192.168.50.11" /> -->
        <!-- <Peer address="192.168.50.12" /> -->
        <!-- <Peer address="192.168.50.13" /> -->
      </Peers>
    </Discovery>
    <Internal>
      <SocketReceiveBufferSize min="10MB" />
    </Internal>
  </Domain>
</CycloneDDS>
```

### 2.2 카메라 해상도·주기 분리 및 RTF 보호
| 스트림 | 토픽 | 해상도 / 포맷 | 최대 주기 | 부하 보호 규칙 |
|---|---|---|---|---|
| AMR 전면 도킹 카메라 | `/tb3_i/camera/image_raw/compressed` | `640×480`, JPEG | **15 Hz** | `DOCKING` / `UNDOCKING` 상태 외 비도킹 구간 ArUco 디코딩·처리 스킵 |
| 패킹 오버헤드 카메라 | `/omx_pack/camera_overhead/compressed` | `640×480`, JPEG | **20 Hz** | 중앙 PC USB 컨트롤러 분리 + 로컬 SSD MCAP 직접 기록 (Wi-Fi 송출 금지) |
| 패킹 손목 카메라 (≤30g) | `/omx_pack/camera_wrist/compressed` | `640×480`, JPEG | **20 Hz** | 학습 평면 전용, 20Hz 통일 스탬프(스큐 ≤25ms, 드롭률 ≤1%) |

---

## 3. 3-평면 토픽 · 서비스 · 액션 명세표

### 3.1 안전 평면 (Safety Plane — 10~20 Hz, Reliable, 유선/저지연 전용)

| 종류 | 이름 | 타입 (`prj_ros2_interfaces`) | 주기 | QoS (Reliability / Durability / Depth) | 핵심 페이로드 필드 | 타임아웃 / Watchdog / ISO 13850 규칙 |
|---|---|---|---|---|---|---|
| Topic | `/safety/estop` | `msg/EStopState` | 20 Hz + 즉시 | `RELIABLE` / `TRANSIENT_LOCAL` / 10 | `stamp`, `estop_latched`, `resume_required`, `hardware_estop_active`, `fault_condition_active`, `latched_by`, `reason`, `error_code` | 발동 즉시 전 장비 구동 차단·래치 (`estop_latched=true`, `resume_required=true`) |
| Service | `/safety/trigger_estop` | `srv/TriggerEStop` | 요청 시 | `RELIABLE` / `VOLATILE` | Req: `operator_id`, `reason` / Res: `accepted`, `message` | 1급 SW E-Stop 발동 이벤트 (순간 트리거 래치; 지속 HW 장애 목록과 분리) |
| Service | `/safety/reset_estop` | `srv/ResetEStop` | 요청 시 | `RELIABLE` / `VOLATILE` | Req: `operator_id`, `confirm_clear`, `reason` / Res: `success`, `estop_latched`, `error_code`, `message` | ISO 13850: 활성 장애 0건 AND 4개 하트비트 정상 AND `confirm_clear=true`일 때 `estop_latched=false` 해제 (단, **`resume_required=true` Hold 유지**) |
| Service | `/safety/resume_operation` | `srv/ResumeOperation` | 요청 시 | `RELIABLE` / `VOLATILE` | Req: `operator_id` / Res: `success`, `error_code`, `message` | **ISO 13850 `Reset ≠ Restart`**: `estop_latched==false` AND 활성 장애 0건 AND 4개 하트비트 정상 시 명시적 호출로 `resume_required=false` 해제 |
| Topic | `/fms/heartbeat` | `msg/SafetyHeartbeat` | 10~20 Hz | `RELIABLE` / `VOLATILE` / 5 | `stamp`, `node_name`, `seq`, `healthy`, `safe_pose_verified`, `max_joint_home_err_rad`, `skill_idle`, `error_code` | **Fail-Closed 부팅(초기 미수신)** + **500 ms Watchdog** 초과 시 즉시 `ESTOP_LATCHED` |
| Topic | `/conveyor/heartbeat` | `msg/SafetyHeartbeat` | 10~20 Hz | `RELIABLE` / `VOLATILE` / 5 | 상동 | **Fail-Closed** + **500 ms Watchdog** 초과 시 즉시 `ESTOP_LATCHED` |
| Topic | `/omx_pick/heartbeat` | `msg/SafetyHeartbeat` | 10~20 Hz | `RELIABLE` / `VOLATILE` / 5 | 상동 (`safe_pose_verified`, `max_joint_home_err_rad <= 0.03`, `skill_idle` 실측 필수) | **Fail-Closed** + **500 ms Watchdog** 초과 시 즉시 `ESTOP_LATCHED` |
| Topic | `/omx_pack/heartbeat` | `msg/SafetyHeartbeat` | 10~20 Hz | `RELIABLE` / `VOLATILE` / 5 | 상동 (`safe_pose_verified`, `max_joint_home_err_rad <= 0.03`, `skill_idle` 실측 필수) | **Fail-Closed** + **500 ms Watchdog** 초과 시 즉시 `ESTOP_LATCHED` |
| Topic | `/conveyor/sensor_state` | `msg/ConveyorSensorState` | 20 Hz | `RELIABLE` / `VOLATILE` / 10 | `stamp`, `entry_detected`, `exit_detected`, `state`, `running_elapsed_sec`, `active_order_id`, `error_code` | 입구 감지 래치 → 출구 감지 또는 **6.0 s** 타임아웃 시 정지(`FAULT` + E-Stop) |
| Service | `/conveyor/set_state` | `srv/SetConveyorState` | 요청 시 | `RELIABLE` / `VOLATILE` | Req: `target_state`, `order_id`, `requester` / Res: `accepted`, `current_state`, `error_code`, `message` | 안전 인터록 노드 단독 판정 (`estop_latched` 또는 `resume_required` 또는 비-`SAFE_POSE` 시 거부) |

#### 안전 평면 핵심 인터록 규약 (ISO 13850)
1. **Fail-Closed 부팅 규약**:
   - 시스템 기동 직후 4개 필수 안전 노드(`fms`, `conveyor`, `omx_pick`, `omx_pack`)의 하트비트는 **미수신(`None`)** 상태로 시작한다.
   - 4개 노드 모두에서 유효 하트비트(`healthy=true`, `age <= 0.500 s`)가 실수신되기 전에는 `is_arm_safe_pose()`, `can_undock_wait_clear()`, `can_execute_arm_skill()`, 컨베이어 `RUNNING` 전이를 **전부 차단(`False`)**한다.
2. **ISO 13850 `Trigger → Reset ≠ Restart` 2단계 복구 규약**:
   - **발동**: `/safety/trigger_estop`(1급 SW 이벤트), 물리 E-Stop, 500ms Watchdog 만료, 컨베이어 6초 타임아웃 시 즉시 `estop_latched = true`, `resume_required = true`로 래치한다. SW 순간 트리거는 지속 하드웨어/주입 장애 목록(`_active_faults`)에 영구 잔류하지 않으므로, 지속 장애가 없으면 즉시 Reset 절차를 밟을 수 있다. 반면 물리 E-Stop 핀 활성 중이거나 주입 장애(`M1` 등)가 활성 상태이면 해당 원인을 먼저 해소(`clear_fault`)해야만 Reset이 허가된다.
   - **1단계 Reset (`/safety/reset_estop`)**: 활성 장애 0건 AND 4개 하트비트 정상 AND `confirm_clear=true` AND 유효 `operator_id` 시 `estop_latched = false`로 해제하되, **`resume_required = true` (Hold 상태)**를 유지한다. `resume_required == true`인 동안 컨베이어(입구 센서 감지 상태 포함), 로봇팔 스킬, AMR 주행/출차는 절대 자동 재기동되지 않는다.
   - **2단계 Restart (`/safety/resume_operation`)**: `estop_latched == false` AND 활성 장애 0건 AND 4개 하트비트 정상 상태에서 명시적 `operator_id`로 호출 시에만 `resume_required = false`로 전환되어 정상 운전을 재개한다.
3. **`WAIT_CLEAR` 3중 출차 인터록 조건**:
   - `estop_latched == false` AND `resume_required == false` AND 4개 하트비트 정상 전제 하에 아래 3조건이 **동시 충족**될 때 전방 스테이징 셀을 **원자적(Atomic) Lock** 후 `UNDOCKING`을 허가한다:
     1. 해당 베이 로봇팔 **`SAFE_POSE` 실측 확정** (`|q_i - SAFE_POSE_Q_RAD[i]| <= 0.03 rad`, `skill_idle == true`, Workspace Lock 해제).
     2. 전방 스테이징 셀 **실측 비어 있음 AND 타 로봇 Lock 없음**.
     3. AMR **후방 LiDAR 섹터(`150°~210°`, 반경 `0.80 m`) 실시간 클리어** (`rear_lidar_clear == true`).
   - 대기 시간 초과 처리: `> 15.0 s` 우선순위 Aging 상향, `> 30.0 s` 교착 복구 절차(`RECOVERING`) 가동.
4. **컨베이어 Stop-and-Go 래치 이중 인터록 & 팔–AMR 상호 잠금 (`can_enter_bay` Workspace Lock)**:
   - **구동 시작(Latch)**: `entry_detected == true` AND `omx_pack SAFE_POSE 확정` AND `!estop_latched` AND `!resume_required` AND 4개 하트비트 정상 → `ConveyorBeltState.RUNNING` 래치.
   - **구동 정지**: `exit_detected == true` → `STOPPED` 정상 복귀 / `running_elapsed_sec >= 6.0` → `FAULT` + `ESTOP_LATCHED`.
   - **팔 작업 허가 (`can_execute_arm_skill`)**: `!estop_latched` AND `!resume_required` AND 4개 하트비트 정상 AND `amr_docked == true` AND `amr_cmd_vel_zero == true` AND (`omx_pack` 적재 시 `conveyor_state == STOPPED`).
   - **인접 베이 진입/이탈 상호배제 (`can_enter_bay` Workspace Lock)**: 로봇팔(`/omx_pick` 또는 `/omx_pack`)이 동작 중이거나(`!SAFE_POSE`) 작업영역 잠금(`workspace_lock`)이 활성 상태이면, 해당 베이 및 인접 공유 작업영역 베이(예: `PICK_A` 작업 중 `PICK_B`, `PACK_A` 작업 중 해당 패킹 베이)로의 AMR 도킹 진입(`STAGE_* → PICK_A/B, PACK_A`)과 출차(`UNDOCKING`)를 상호배제로 전면 차단하고 스테이징 셀에서 대기시킨다.
   - **하트비트 간격 즉시 래치 (`ingest_heartbeat`)**: 동일 노드의 직전 하트비트 수신 시각 `prev_ts` 대비 `now_sec - prev_ts > 0.500 s` 지연이 감지되면 `check_watchdogs` 호출 전이라도 즉시 `estop_latched=true, resume_required=true`로 래치한다.

---

### 3.2 관제 평면 (Telemetry & Control Plane — 1~5 Hz)

| 종류 | 이름 | 타입 | 주기 | QoS (Reliability / Durability / Depth) | 핵심 페이로드 필드 | 타임아웃 / 규칙 |
|---|---|---|---|---|---|---|
| Topic | `/fms/robot_status` | `prj_ros2_interfaces/msg/RobotStatus` | 2 Hz (1~5 Hz) | `RELIABLE` / `VOLATILE` / 10 | `stamp`, `robot_id`, `order_id`, `state`, `pose`(Pose2D), `battery_soc`, `dock_lateral_err_m`, `dock_yaw_err_rad`, `current_bay_id`, `rear_lidar_clear`, `error_code` | 관제·3D UI 동기화 전용 (안전 Watchdog 비사용) |
| Topic | `/fms/order_status` | `prj_ros2_interfaces/msg/OrderStatus` | 1 Hz + 전이 즉시 | `RELIABLE` / `TRANSIENT_LOCAL` / 20 | `stamp`, `order_id`, `episode_id`, `robot_id`, `item_color`, `state`, `pick_attempt`, `pack_attempt`, `error_code` | 주문 상태머신 단일 진실원 |
| Topic | `/fms/cell_locks` | `prj_ros2_interfaces/msg/CellLockState` | 2 Hz + 변경 즉시 | `RELIABLE` / `TRANSIENT_LOCAL` / 10 | `stamp`, `cell_ids[]`, `owner_robot_ids[]`, `occupied[]`, `workspace_locked[]` | WHCA\* ADG 셀 점유 및 팔 Workspace Lock 브로드캐스트 |
| Action | `/tb3_i/follow_path` | `nav2_msgs/action/FollowPath` | 세그먼트 단위 | Action 기본 (`RELIABLE`) | Goal: `path`, `controller_id="RegulatedPurePursuit"`, `goal_checker_id` | 75~80cm 격자 셀 단위 실행, 임의 우회 금지·제자리 대기 |
| Action | `/tb3_i/dock_aruco` | `prj_ros2_interfaces/action/DockAruco` | 도킹/출차 시 | Action 기본 (`RELIABLE`) | Goal: `aruco_id`, `mode`(`DOCK\|UNDOCK`), `target_dist_m`, `timeout_sec` / Result: `success`, `lateral_err_m`, `yaw_err_rad`, `error_code`, `message` / Feedback: `dist_remaining_m`, `lateral_err_m`, `yaw_err_rad`, `marker_visible`, `phase` | 기본 `timeout_sec=15.0`, 20~25cm 이하 `odom` 직선 진입, 목표 오차 `±0.015 m, ±0.0524 rad (±3°)` |
| Topic | `/tb3_i/cmd_vel` | `geometry_msgs/msg/Twist` | 20 Hz | `RELIABLE` / `VOLATILE` / 10 | `linear.x`, `angular.z` | **`twist_mux` 우선순위**: `estop (255, lock=true) > dock_aruco (100, timeout=0.3s) > nav2 (50, timeout=0.5s)` |

---

### 3.3 학습 평면 (Physical AI Plane — 20 Hz 통일, 로컬 SSD MCAP)

| 종류 | 이름 | 타입 | 주기 | QoS (Reliability / Durability / Depth) | 핵심 페이로드 필드 | 타임아웃 / 데이터 무결성 규칙 |
|---|---|---|---|---|---|---|
| Action | `/omx_pick/execute_skill` `/omx_pack/execute_skill` | `prj_ros2_interfaces/action/ExecuteSkill` | 작업 단위 | Action 기본 (`RELIABLE`) | Goal: `order_id`, `episode_id`, `robot_id`, `bay_id`, `attempt`, `skill_name`, `mode`(`RULE\|TELEOP\|ACT`), `task_prompt`, `timeout_sec` / Feedback: `phase`, `step_count`, `is_human_intervention` / Result: `success`, `error_code`, `duration_sec`, `message` | `order_id ↔ episode_id` 1:1 추적 필수, 안전 정지(`IDLE`) 후 핫스왑, 저수준 안전 보간(50~100Hz) 경유 |
| Topic | `/omx_pack/action` | `prj_ros2_interfaces/msg/ArmActionTarget` | **20 Hz** | `RELIABLE` / `VOLATILE` / 20 | `stamp`, `episode_id`, `position[5]` (`position[0..3]`: 관절1~4 목표각 `rad`, `position[4]`: 그리퍼 개구 폭 `m` [`0.000 ~ 0.060 m`]), `source`(`RULE\|TELEOP\|ACT`), `is_human_intervention` | 20Hz 학습 평면 목표 명령 단일 표준 스키마 (MCAP→LeRobot `action` 컬럼 직결) |
| Topic | `/omx_pack/episode_event` | `prj_ros2_interfaces/msg/EpisodeEvent` | 이벤트 즉시 | `RELIABLE` / `TRANSIENT_LOCAL` / 50 | `stamp`, `order_id`, `episode_id`, `robot_id`, `bay_id`, `attempt`, `event_type`(`START\|END\|ABORT`), `success`, `success_source`, `policy_version`, `git_commit`, `env`(`mujoco\|real`), `is_human_intervention`, `error_code` | 연속 `rosbag2(MCAP)` 스트림 오프라인 에피소드 자동 분할 기준 |
| Topic | `/omx_pack/joint_states` | `sensor_msgs/msg/JointState` | **20 Hz** | `RELIABLE` / `VOLATILE` / 20 | `header.stamp`, `name[5]`, `position[5]`, `velocity[5]`, **`effort[5]` (필수)** | `effort` 길이 == `position` 길이 및 유한 실수(NaN/빈 배열 금지) |
| Topic | `/omx_pack/camera_overhead/compressed` | `sensor_msgs/msg/CompressedImage` | **20 Hz** | `BEST_EFFORT` / `VOLATILE` / 5 | `header.stamp`, `format="jpeg"`, `data` (640×480) | 스큐 `<= 25 ms`, 드롭률 `<= 1.0%`, 기준 마커 ID `90` 드리프트 `< 0.015 m` AND `< 2.0°` |
| Topic | `/omx_pack/camera_wrist/compressed` | `sensor_msgs/msg/CompressedImage` | **20 Hz** | `BEST_EFFORT` / `VOLATILE` / 5 | `header.stamp`, `format="jpeg"`, `data` (640×480) | 스큐 `<= 25 ms`, 드롭률 `<= 1.0%` |

---

## 4. 분리 상태머신 전이표 및 불변식 (Invariants)

### 4.1 주문 상태머신 (`OrderState`)
| 현재 상태 | 허용 다음 상태 | 트리거 조건 |
|---|---|---|
| `CREATED (0)` | `ASSIGNED`, `CANCELLED` | FMS 배차 할당 / 주문 취소 |
| `ASSIGNED (1)` | `PICKING`, `CANCELLED`, `FAILED` | AMR 픽업 베이 도킹 완료 / 취소 / 배차 불가 |
| `PICKING (2)` | `IN_TRANSIT`, `FAILED`, `CANCELLED` | `omx_pick` 상차 성공 및 트레이 적재 확인 / 2회 연속 실패 |
| `IN_TRANSIT (3)` | `PACKING`, `FAILED`, `CANCELLED` | AMR 패킹 베이 도킹 완료 / 주행 중 박스 낙하 감지 |
| `PACKING (4)` | `CONVEYOR_OUT`, `FAILED`, `CANCELLED` | `omx_pack` 컨베이어 투입 성공(입구 포토센서 감지) / 2회 연속 실패 |
| `CONVEYOR_OUT (5)` | `COMPLETED`, `FAILED` | 컨베이어 출구 포토센서 감지 완료 / 6초 타임아웃·장애 |
| `COMPLETED (6)` | *(종료 상태)* | — |
| `CANCELLED (7)` | *(종료 상태)* | — |
| `FAILED (8)` | *(종료 상태)* | — |

### 4.2 로봇 상태머신 (`RobotState`)
| 현재 상태 | 허용 다음 상태 | 트리거 조건 |
|---|---|---|
| `CHARGING (0)` | `WAIT_CLEAR`, `ESTOP_LATCHED`, `FAULT` | 주문 할당 + 목적지 베이 사전 예약 완료 |
| `WAIT_CLEAR (1)` | `UNDOCKING`, `RECOVERING`, `ESTOP_LATCHED`, `FAULT` | **3중 출차 인터록 전부 충족 + `!estop_latched` + `!resume_required`** + 전방 셀 원자적 Lock / 30초 초과 교착 복구 |
| `UNDOCKING (2)` | `NAV_TO_WAIT`, `NAV_TO_BAY`, `NAV_TO_CHARGE`, `RECOVERING`, `ESTOP_LATCHED`, `FAULT` | ArUco 역방향 직진 이탈 완료 |
| `NAV_TO_WAIT (3)` | `NAV_TO_BAY`, `NAV_TO_CHARGE`, `RECOVERING`, `ESTOP_LATCHED`, `FAULT` | 대기 셀 도착 후 목적지 베이 예약 획득 |
| `NAV_TO_BAY (4)` | `DOCKING`, `NAV_TO_WAIT`, `RECOVERING`, `ESTOP_LATCHED`, `FAULT` | 목표 베이 진입 스테이징 셀 도착 |
| `DOCKING (5)` | `DOCKED_PICK`, `DOCKED_PACK`, `CHARGING`, `RECOVERING`, `ESTOP_LATCHED`, `FAULT` | ArUco 2구간 도킹 완료(`±1.5cm, ±3°`) / 15초 타임아웃 시 `RECOVERING` |
| `DOCKED_PICK (6)` | `WAIT_CLEAR`, `EVICTING`, `ESTOP_LATCHED`, `FAULT` | 상차 완료 / 연속 2회 실패 시 `SAFE_POSE` 확인 후 `EVICTING` |
| `DOCKED_PACK (7)` | `WAIT_CLEAR`, `EVICTING`, `ESTOP_LATCHED`, `FAULT` | 하차 완료(컨베이어 진행과 독립) / 연속 2회 실패 시 `SAFE_POSE` 확인 후 `EVICTING` |
| `NAV_TO_CHARGE (8)` | `DOCKING`, `RECOVERING`, `ESTOP_LATCHED`, `FAULT` | 충전 베이 진입 스테이징 셀 도착 |
| `RECOVERING (9)` | `NAV_TO_WAIT`, `NAV_TO_BAY`, `NAV_TO_CHARGE`, `WAIT_CLEAR`, `CHARGING`, `ESTOP_LATCHED`, `FAULT` | **`estop_latched == false` AND `resume_required == false`** 확인 후 정상 상태 재동기화 완료 |
| `EVICTING (10)` | `WAIT_CLEAR`, `UNDOCKING`, `RECOVERING`, `ESTOP_LATCHED`, `FAULT` | 실패 슬롯 강제 퇴거 (`SAFE_POSE` 확정 후 출차 경로 진입) |
| `ESTOP_LATCHED (11)` | **`RECOVERING` (단일 허용)** | **오직 명시적 `/safety/reset_estop` 성공 시 `RECOVERING`으로만 전이 (즉시 주행 금지, `resume_operation` 대기)** |
| `FAULT (12)` | `RECOVERING`, `ESTOP_LATCHED` | 고장 진단 및 수동/관제 복구 절차 |

### 4.3 시스템 불변식 (Invariants)
- **INV-1 (주문–로봇 비블로킹 분리)**: `OrderState`의 `PACKING → CONVEYOR_OUT → COMPLETED` 전이는 AMR의 `RobotState`(`DOCKED_PACK → WAIT_CLEAR → UNDOCKING`)에 의해 블로킹되지 않는다.
- **INV-2 (연속 2회 실패 강제 출차)**: `omx_pack`(또는 `omx_pick`)이 동일 주문에서 `attempt == 2`까지 연속 실패하면 `OrderState → FAILED`, 로봇팔 `SAFE_POSE` 확정 후 AMR을 `EVICTING`으로 강제 전이한다.
- **INV-3 (ISO 13850 Fail-Closed & `Reset ≠ Restart`)**: 부팅 시 4개 하트비트 미수신 상태는 전면 기동 차단(Fail-Closed)이며, `ESTOP_LATCHED`는 `reset_estop`(래치 해제 → `RECOVERING` Hold)과 `resume_operation`(운전 재개 허가) 2단계를 거쳐야만 정상 구동으로 복귀할 수 있다.
- **INV-4 (`WAIT_CLEAR` 3중 인터록)**: 3개 조건 + 안전 운전 허가(`!estop_latched && !resume_required`) 중 하나라도 거짓이면 `WAIT_CLEAR → UNDOCKING` 전이는 거부된다.
- **INV-5 (컨베이어–팔 상호배제)**: 벨트 `RUNNING` 중 팔 적재 금지, 팔 비-`SAFE_POSE` 중 벨트 시작 금지, `resume_required == true` 중 자동 벨트 구동 금지.
- **INV-6 (연속 배차 배터리 안전 마진)**: `battery_soc >= next_order_soc + return_charge_soc + 0.15` 충족 시에만 연속 배차, 미달 시 `NAV_TO_CHARGE`.

### 4.4 정준 오류 코드표 (`ErrorCode`, `prj_ros2_interfaces_py/enums.py` 동기화)
| 대역 | 코드 | 심볼 | 의미 |
|---|---:|---|---|
| 정상 | `0` | `OK` | 정상 |
| 안전 평면 (101~109) | `101` | `ESTOP_LATCHED` | ISO 13850 비상정지 래치 활성 |
| 안전 평면 | `102` | `ESTOP_RESET_DENIED_FAULT_ACTIVE` | 활성 장애 미해소로 Reset 거부 |
| 안전 평면 | `103` | `ESTOP_RESET_DENIED_UNCONFIRMED` | `confirm_clear=false` 또는 `operator_id` 누락으로 Reset 거부 |
| 안전 평면 | `104` | `WATCHDOG_TIMEOUT` | 필수 안전 노드 하트비트 >500ms 단절 또는 `healthy=false` |
| 안전 평면 | `105` | `SAFE_POSE_NOT_VERIFIED` | 로봇팔 `SAFE_POSE` 실측(±0.03 rad & IDLE) 미충족 |
| 안전 평면 | `106` | `WORKSPACE_LOCKED` | 로봇팔 공유 작업영역 상호배제 잠금 활성 |
| 안전 평면 | `107` | `RESUME_REQUIRED` | Reset 완료 후 `resume_operation` 미호출(Hold 상태) |
| 안전 평면 | `108` | `HEARTBEAT_NOT_RECEIVED` | Fail-Closed 부팅 중 4개 필수 하트비트 미수신 |
| 안전 평면 | `109` | `AMR_NOT_DOCKED_OR_MOVING` | AMR 미도킹 또는 정지 잠금(`cmd_vel=0`) 미충족 |
| 컨베이어 (201~203) | `201` | `CONVEYOR_NOT_STOPPED` | 벨트 비-`STOPPED` 상태에서 `omx_pack` 적재 차단 |
| 컨베이어 | `202` | `CONVEYOR_START_INTERLOCK_DENIED` | 인터록 미충족(`omx_pack` 비-`SAFE_POSE` 등)으로 벨트 기동 거부 |
| 컨베이어 | `203` | `CONVEYOR_TIMEOUT_FAULT` | 컨베이어 구동 ≥6.0초 출구 미감지 고장 |
| 도킹/주행 (301~305) | `301` | `ARUCO_LOST` | ArUco 마커 시야 소실 |
| 도킹/주행 | `302` | `DOCK_TIMEOUT` | 도킹 타임아웃(15초) 초과 |
| 도킹/주행 | `303` | `DOCK_TOLERANCE_EXCEEDED` | 도킹 정지 오차(±1.5cm, ±3°) 초과 |
| 도킹/주행 | `304` | `WAIT_CLEAR_INTERLOCK_BLOCKED` | `WAIT_CLEAR` 3중 출차 인터록 차단 |
| 도킹/주행 | `305` | `DEADLOCK_TIMEOUT` | `WAIT_CLEAR` >30초 교착 복구 발동 |
| 조작/AI (401~406) | `401` | `SKILL_TIMEOUT` | `ExecuteSkill` 제한 시간 초과 |
| 조작/AI | `402` | `SKILL_EXECUTION_FAILED` | 스킬 실행 실패 |
| 조작/AI | `403` | `DOUBLE_FAIL_EVICTION` | 연속 2회 실패로 슬롯 강제 퇴거(`EVICTING`) + 주문 `FAILED` |
| 조작/AI | `404` | `TRAY_OBJECT_MISSING` | 상차 후 빈 트레이 또는 주행 중 화물 유실 감지 |
| 조작/AI | `405` | `TORQUE_LIMIT_EXCEEDED` | 관절 토크/전류 한계 초과 |
| 조작/AI | `406` | `CAMERA_DRIFT_EXCEEDED` | 기준 마커 ID `90` 드리프트 ≥1.5cm 또는 ≥2.0° 초과 |
| 일반/검증 (501~502) | `501` | `INVALID_ARGUMENT` | 요청 인자 유효성 위반 |
| 일반/검증 | `502` | `INVALID_STATE_TRANSITION` | 상태머신 허용되지 않은 전이 시도 |

---

## 5. 3D 웹 관제 사이트(`dashboard/`) ↔ FMS 백엔드 WebSocket 프로토콜

### 5.1 연결 규약
- **엔드포인트**: `ws://127.0.0.1:8765/ws`
- **전송 형식**: UTF-8 JSON 텍스트 프레임. **모든 서버→클라이언트 및 클라이언트→서버 메시지**에 `"schema_version": "1.1"`, `"type"`, `"timestamp_ms"`(UNIX epoch ms) 필드를 필수 포함한다.
- **주기**: `telemetry_tick` `2~5 Hz` (기본 5 Hz), `safety_state` **`10 Hz` + 상태 전이 즉시** 푸시.

### 5.2 서버 → 클라이언트 메시지 스키마

#### (1) `telemetry_tick`
```json
{
  "schema_version": "1.1",
  "type": "telemetry_tick",
  "timestamp_ms": 1796646700000,
  "sim_time_sec": 42.6,
  "robots": [
    {
      "robot_id": "tb3_1",
      "state": "DOCKED_PACK",
      "order_id": "ORD-20261207-001",
      "pose": { "x": 3.67, "y": 0.80, "yaw": 0.0 },
      "battery_soc": 0.82,
      "current_bay_id": "PACK_A",
      "dock_lateral_err_m": 0.006,
      "dock_yaw_err_rad": 0.018,
      "rear_lidar_clear": true,
      "error_code": 0
    }
  ],
  "arms": {
    "omx_pick": {
      "joint_positions": [0.0, -1.05, 0.35, 0.70],
      "gripper_width_m": 0.058,
      "safe_pose_verified": true,
      "max_joint_home_err_rad": 0.0,
      "skill_idle": true,
      "active_mode": "RULE",
      "workspace_locked": false,
      "q": [0.0, -1.05, 0.35, 0.70],
      "gripper_m": 0.058,
      "safe_pose": true,
      "mode": "RULE",
      "busy": false
    },
    "omx_pack": {
      "joint_positions": [1.57, -0.40, 0.85, 0.65],
      "gripper_width_m": 0.048,
      "safe_pose_verified": false,
      "max_joint_home_err_rad": 1.57,
      "skill_idle": false,
      "active_mode": "RULE",
      "workspace_locked": true,
      "q": [1.57, -0.40, 0.85, 0.65],
      "gripper_m": 0.048,
      "safe_pose": false,
      "mode": "RULE",
      "busy": true
    }
  },
  "conveyor": {
    "state": "STOPPED",
    "entry_detected": false,
    "exit_detected": false,
    "running_elapsed_sec": 0.0,
    "active_order_id": ""
  },
  "orders": [
    {
      "order_id": "ORD-20261207-001",
      "episode_id": "EP-20261207-001-A1",
      "robot_id": "tb3_1",
      "item_color": "RED",
      "state": "PACKING",
      "pick_attempt": 1,
      "pack_attempt": 1,
      "error_code": 0
    }
  ],
  "cell_locks": [
    { "cell_id": "STAGE_PACK", "owner_robot_id": "tb3_2", "occupied": true, "workspace_locked": false }
  ],
  "wait_clear_blocks": [],
  "planned_paths": {
    "tb3_1": ["CORR_0_2", "STAGE_PICK_A", "PICK_A"],
    "tb3_2": ["CORR_1_1", "CORR_2_1", "STAGE_PACK", "PACK_A"],
    "tb3_3": []
  },
  "bay_reservations": {
    "PICK_A": "tb3_1",
    "PICK_B": null,
    "PACK_A": "tb3_2",
    "WAIT_PACK": null,
    "CHG_1": null,
    "CHG_2": null,
    "CHG_3": "tb3_3"
  },
  "learning_state": {
    "episode_id": "EP-20261207-001-A1",
    "skill_mode": "RULE",
    "packing_eval_source": "fms_scenario",
    "is_human_intervention": false,
    "sanity_pass_rate": 1.0,
    "promoted_episodes": 24,
    "rejected_episodes": 0,
    "camera_drift_m": 0.004,
    "camera_drift_deg": 0.35,
    "camera_drift_ok": true
  },
  "active_faults": [],
  "kpi": {
    "orders_completed": 12,
    "orders_failed": 0,
    "e2e_success_rate": 1.0,
    "collisions": 0,
    "deadlocks": 0,
    "avg_mttr_sec": 0.0,
    "result_source": "fms_scenario"
  },
  "fleet_kpis": {
    "completed_orders": 12,
    "failed_orders": 0,
    "orders_per_min": 4.2,
    "obb_collisions": 0,
    "min_inter_robot_clearance_m": 0.146,
    "deadlocks_30s": 0,
    "max_dock_euclidean_m": 0.006,
    "max_dock_yaw_deg": 1.2,
    "last_mttr_sec": 0.0,
    "chain_dispatches": 4,
    "active_robots": 3
  },
  "act_telemetry": {
    "skill_mode": "ACT",
    "pending_skill_mode": null,
    "policy_version": "act_dr_finetune_dagger_v1",
    "model_backend": "pytorch_act_cvae_transformer",
    "sim_domain": "degraded_real_sim",
    "packing_eval_source": "fms_scenario",
    "result_source": "fms_scenario",
    "last_pack_result": { "eval_source": "fms_scenario", "success": true, "detail": "fms_scenario_ok" },
    "ipc_connected": false,
    "infer_latency_ms": 4.8,
    "infer_p95_ms": 6.4,
    "latency_budget_ms": 35.0,
    "chunk_size": 10,
    "chunk_step_index": 3,
    "temporal_ensemble_k": 0.01,
    "active_chunk_preview": [[0.0, -1.05, 0.35, 0.70, 0.056]],
    "active_chunk_tcp_xyz": [[3.75, 0.80, 0.28]],
    "safety_clamp_count": 0,
    "safety_violations": 0,
    "hil_intervention_active": false,
    "hil_frames_masked": 0,
    "target_perturbation": { "dx_cm": 0.0, "dy_cm": 0.0, "dyaw_deg": 0.0 },
    "demo_30s": {
      "active": false,
      "phase": "IDLE",
      "elapsed_sec": 0.0,
      "duration_sec": 30.0,
      "headline": ""
    },
    "kpi_comparison": {
      "status": "measured",
      "result_source": "kpi_eval",
      "report_source": "ai_pipeline/kpi_benchmark_report.json",
      "measured_at": "2026-12-08T19:19:30+09:00",
      "display_label": "MuJoCo KPI 실측 (kpi_eval)",
      "unstructured_act_success_rate": 1.0,
      "unstructured_rule_success_rate": 0.46,
      "zero_shot_success_rate": 0.05,
      "scratch_success_rate": 0.97,
      "rule_recalibrated_success_rate": 1.0,
      "dr_zero_shot_success_rate": 0.98,
      "scratch_low_success_rate": 0.57,
      "dr_finetune_low_success_rate": 1.0,
      "dr_finetune_success_rate": 1.0,
      "mean_infer_latency_ms": 15.83,
      "p99_infer_latency_ms": 31.997,
      "low_data_demos": 10
    }
  }
}
```
> **출처 구분 규칙**:
> - `packing_eval_source` / `result_source`: 경량 FMS 루프 시나리오 판정 시 `"fms_scenario"`, `.venv` MuJoCo 접촉 물리 실측 연동 시 `"mujoco_physics"`, 오프라인 벤치마크 리포트 실측 시 `"kpi_eval"`로 명시 구분한다.
> - `kpi_comparison` 지표(`PLAN.md` §6.3.2 공식 비교군의 비정형 `B+C` 성공률): `unstructured_rule_success_rate` = 미보정 Rule(`rule_ik`), `rule_recalibrated_success_rate` = 재보정 Rule(`rule_ik_target_recalibrated`, 동등 병기), `zero_shot_success_rate` = `act_zero_shot`, `dr_zero_shot_success_rate` = `act_dr_pretrain_only`, `scratch_low_success_rate` / `dr_finetune_low_success_rate` = 타깃 `low_data_demos`개 데모의 `act_scratch_low` / `act_dr_finetune_low`, `scratch_success_rate` = `act_scratch`, `dr_finetune_success_rate` = `act_dr_finetune`, `unstructured_act_success_rate` = `act_dr_finetune_dagger`. `p99_infer_latency_ms`는 가장 나쁜 개별 런의 단독 `p99`(합산 백분위수 아님). ACT의 Rule 대비 우위 표기는 `dr_zero_shot_success_rate` vs `unstructured_rule_success_rate`(수동 재보정 없는 조건)로 한정한다.
> - `kpi_comparison`: 실측 리포트 파일이 미존재·미로드 상태일 때는 하드코딩 수치를 넣지 않고 `"status": "unmeasured"`, `"report_source": null`, `"measured_at": null`, `"display_label": "미측정"`, 모든 지표 `null`로 반환한다.
> - `act_telemetry.policy_version`: 비동기 TCP 추론 타임아웃·지연·오류 등으로 폴백이 동작하는 구간에는 `"fallback"`을 기록한다.

#### (2) `safety_state`
```json
{
  "schema_version": "1.1",
  "type": "safety_state",
  "timestamp_ms": 1796646700100,
  "estop_latched": false,
  "resume_required": false,
  "hardware_estop_active": false,
  "active_faults": [],
  "latched_by": "",
  "reason": "",
  "heartbeats": {
    "fms": { "received": true, "age_ms": 42.0, "healthy": true, "ok": true },
    "conveyor": { "received": true, "age_ms": 38.5, "healthy": true, "ok": true },
    "omx_pick": { "received": true, "age_ms": 45.1, "healthy": true, "safe_pose_verified": true, "ok": true },
    "omx_pack": { "received": true, "age_ms": 40.2, "healthy": true, "safe_pose_verified": true, "ok": true }
  },
  "conveyor_interlock_ready": true,
  "wait_clear_blocks": []
}
```

#### (3) `command_ack`
```json
{
  "schema_version": "1.1",
  "type": "command_ack",
  "timestamp_ms": 1796646700150,
  "request_id": "req-001",
  "command": "resume_operation",
  "accepted": true,
  "error_code": 0,
  "message": "Operation resumed by operator_console"
}
```

### 5.3 클라이언트 → 서버 명령 스키마 (전 명령 `timestamp_ms` 필수)

#### (1) `trigger_estop` (1급 SW E-Stop 발동)
```json
{
  "schema_version": "1.1",
  "type": "trigger_estop",
  "timestamp_ms": 1796646701000,
  "request_id": "req-estop-01",
  "operator_id": "operator_console",
  "reason": "Manual emergency stop from 3D console"
}
```

#### (2) `reset_estop` (ISO 13850 1단계: 래치 해제 → `resume_required=true` Hold 유지)
```json
{
  "schema_version": "1.1",
  "type": "reset_estop",
  "timestamp_ms": 1796646702000,
  "request_id": "req-reset-01",
  "operator_id": "operator_console",
  "confirm_clear": true,
  "reason": "Verified fault cleared and workspace safe"
}
```

#### (3) `resume_operation` (ISO 13850 2단계: 명시적 운전 재개 → `resume_required=false`)
```json
{
  "schema_version": "1.1",
  "type": "resume_operation",
  "timestamp_ms": 1796646703000,
  "request_id": "req-resume-01",
  "operator_id": "operator_console"
}
```

#### (4) `create_order` (`item_color` 정준 필드; 하위 호환 별칭 `sku_color` 허용, `pack_mode`: `RULE|TELEOP|ACT`)
```json
{
  "schema_version": "1.1",
  "type": "create_order",
  "timestamp_ms": 1796646704000,
  "request_id": "req-order-01",
  "item_color": "RED",
  "priority": 1,
  "pack_mode": "RULE"
}
```

#### (5) `inject_fault` (장애·자체 엣지 케이스 확정 18종: `M1~M6` + `E1~E12`)
```json
{
  "schema_version": "1.1",
  "type": "inject_fault",
  "timestamp_ms": 1796646705000,
  "request_id": "req-fault-01",
  "fault_code": "M1_ESTOP_TRIGGER",
  "target_id": "system",
  "params": { "duration_sec": 5.0 },
  "clear": false
}
```

| 그룹 | `fault_code` (18종 확정) | 시나리오 | 기대 안전 반응 및 검증 기준 |
|---|---|---|---|
| `MANDATORY_6` | `M1_ESTOP_TRIGGER` | 물리/SW E-Stop 발동 | 즉시 `estop_latched=true`, `resume_required=true`, 장애 clear + `reset_estop` + `resume_operation` 전 자동 재개 차단 |
| `MANDATORY_6` | `M2_HEARTBEAT_TIMEOUT` | Wi-Fi/하트비트 >500ms 단절 | 500ms 경과 즉시 Watchdog 만료 → `ESTOP_LATCHED` Fail-safe 정지 |
| `MANDATORY_6` | `M3_ARUCO_OCCLUSION` | ArUco 마커 가림 | 15s 타임아웃 후 안전 정지 → 스테이징 셀 복귀(`RECOVERING`) + 재시도 1회 |
| `MANDATORY_6` | `M4_CONVEYOR_JAM` | 컨베이어 출구 장애물/6초 타임아웃 | 6.0s 도달 시 `ConveyorBeltState.FAULT` + `ESTOP_LATCHED` + 경보 |
| `MANDATORY_6` | `M5_PACK_CONSECUTIVE_FAIL` | 패킹 연속 2회 실패 | `OrderState.FAILED` + `omx_pack` `SAFE_POSE` 복귀 + AMR `EVICTING` 강제 출차 |
| `MANDATORY_6` | `M6_WAIT_CLEAR_OCCUPIED` | 전방 스테이징 셀 점유 | `WAIT_CLEAR` 대기 유지 → 셀 클리어 후 원자적 Lock 및 정상 `UNDOCKING` |
| `EDGE_12` | `E1_BAY_CONTENTION` | 다중 AMR 베이·스테이징 셀 경합 | 베이 사전 예약 + `WAIT_PACK` 대기 분리 + ADG 셀 Lock 무충돌 처리 |
| `EDGE_12` | `E2_TRANSIT_CARGO_DROP` | 통로 주행(`NAV_TO_BAY / NAV_TO_WAIT`) 중 화물 낙하/미끄러짐 | `RECOVERING` 안전 정지 후 픽업 재시도 1회(`RECOVERING → NAV_TO_BAY`), 재실패 시 충전 복귀(`RECOVERING → NAV_TO_CHARGE`) + `OrderState.FAILED` (`EVICTING`은 베이 도킹 전용이므로 미사용) |
| `EDGE_12` | `E3_PICK_EMPTY_TRAY` | 상차 후(`DOCKED_PICK`) 빈 트레이 검증 실패 | `DOCKED_PICK`에서 `omx_pick` 재시도 1회 후 실패 시 `SAFE_POSE` + `EVICTING` 강제 출차 + `OrderState.FAILED` |
| `EDGE_12` | `E4_FMS_RESTART_RESYNC` | FMS/노드 재시작 및 상태 재동기화 | Fail-Closed 안전 정지 + Health/Pose Poll 후 상태머신 재동기화 |
| `EDGE_12` | `E5_LOW_SOC_CHAIN_BLOCK` | 저배터리 연속 배차 차단 | `SOC < next + return + 0.15` 판정 → 연속 배차 차단 후 `NAV_TO_CHARGE` 분기 |
| `EDGE_12` | `E6_CONVEYOR_ENTRY_FLICKER` | 컨베이어 입구 포토센서 채터링/이탈 | 래치 기반 `RUNNING` 유지(조기 정지 방지) → 출구 감지 또는 6s 타임아웃 정상 처리 |
| `EDGE_12` | `E7_WAIT_CLEAR_AGING_DEADLOCK` | `WAIT_CLEAR` 장기 정체(15s/30s) | >15s 우선순위 Aging 상향, >30s 교착 복구(`RECOVERING`) 가동 및 경보 |
| `EDGE_12` | `E8_CAMERA_POSE_DRIFT` | 고정 오버헤드 카메라 자세 드리프트 | 마커 ID `90` 기준 `>= 0.015 m` OR `>= 2.0°` 감지 시 `camera_drift_ok=false` 및 학습/패킹 차단 |
| `EDGE_12` | `E9_HIL_INTERVENTION_MASK` | HIL 원격 개입 프레임 마스킹 검증 | `is_human_intervention=true` 프레임·이벤트 태깅 및 DAgger-lite 데이터 무결성 확인 |
| `EDGE_12` | `E10_ARUCO_BLIND_LOW_LIGHT` | 근접 사각지대(`<20~25cm`) 및 저조도 마커 소실 | `<20~25cm` `odom` 직진 진입 전환 및 저조도 일시 소실 복구/안전 복귀 검증 |
| `EDGE_12` | `E11_WIFI_JITTER_DELAY` | 관제 평면 Wi-Fi 지터/버스트 지연 | 관제 평면 지연과 안전 하트비트 평면 분리 확인 및 >500ms 단절 시 오작동 없이 Fail-safe 정지 |
| `EDGE_12` | `E12_ADJACENT_BAY_ARM_MOTION` | 팔 동작 중 인접 베이(`PICK_A` 작업 중 `PICK_B`) AMR 진입 시도 | `can_enter_bay` Workspace Lock으로 스테이징 대기 차단 → 팔 `SAFE_POSE` 및 Lock 해제 후 진입 허가 |

#### (6) `set_pack_skill_mode` (3단계 안전 핫스왑: `RULE | TELEOP | ACT` + 시뮬레이션 도메인)
- **안전 핫스왑 불변식**: `omx_pack`이 유휴(`busy == false`) 및 `SAFE_POSE` 상태일 때만 즉시 `mode`를 전환한다. 팔이 동작 중이면 `act_telemetry.pending_skill_mode`에 예약해 두었다가 에피소드 종료 및 `SAFE_POSE` 도달 직후 원자적으로 전환한다.
```json
{
  "schema_version": "1.1",
  "type": "set_pack_skill_mode",
  "timestamp_ms": 1796646706000,
  "request_id": "req-mode-01",
  "mode": "ACT",
  "sim_domain": "degraded_real_sim"
}
```

#### (7) `hil_intervene` (3단계 DAgger-lite 실시간 원격 개입 마스킹)
- 활성 패킹 에피소드 중 `active: true` 수신 시 즉시 `TELEOP` 개입 상태로 전환하여 기록되는 모든 `/omx_pack/action` 프레임에 `source="TELEOP"`, `is_human_intervention=true`를 마스킹하고 `EpisodeEvent.is_human_intervention=true`에 반영한다. `active: false` 시 원래 스킬 모드로 복귀한다.
```json
{
  "schema_version": "1.1",
  "type": "hil_intervene",
  "timestamp_ms": 1796646707000,
  "request_id": "req-hil-01",
  "active": true,
  "delta_xyz_m": [0.0, 0.0, 0.0]
}
```

#### (8) `start_demo_30s` (3단계 30초 포트폴리오 쇼케이스 자동 시나리오 기동)
- 정확히 30초(`600 ticks @ 20Hz`) 동안 4단계 쇼케이스(`MULTI_FLEET_WHCA` 0~8s → `ACT_20HZ_UNSTRUCTURED_PACK` 8~19s → `HIL_AND_SAFETY_GUARD` 19~25s → `PORTFOLIO_SUMMARY` 25~30s → `COMPLETED`)를 끊김 없이 실시간 구동한다.
```json
{
  "schema_version": "1.1",
  "type": "start_demo_30s",
  "timestamp_ms": 1796646708000,
  "request_id": "req-demo-01"
}
```

---

## 6. 로컬 TCP/IPC 비동기 ACT 추론 프로토콜 (`schema_version: "1.2"`, 3단계 동결)

호스트 FMS(`ros2_ws/src/fms_bridge/act_async_client.py`, Python 3.12 stdlib + `numpy`)와 격리된 PyTorch/MuJoCo AI 추론 서버(`.venv` 내 `ai_pipeline/act_inference_server.py`) 간의 저지연 로컬 통신 규약이다.

### 6.1 전송 프레이밍 & 타이밍 예산
- **전송 계층**: `127.0.0.1` 루프백 TCP (`TCP_NODELAY = 1`)
- **프레임 구조**: 4바이트 Big-Endian `uint32` 길이 헤더(`struct.Struct("!I")`) + UTF-8 JSON 페이로드
- **비동기 제어/추론 분리**:
  - 제어 루프: **20 Hz (`50 ms`)** 비블로킹 Temporal Ensembling (`w_i = exp(-m * i)`, 기본 `m = 0.01`, 청크 길이 `K = 10`)
  - 저수준 안전 보간 래퍼: **100 Hz (`10 ms`, 5 substeps)** 관절 한계·각속도(`<= 2.5 rad/s`)·각가속도(`<= 35.0 rad/s²`, 가속·감속 모두 10ms 서브스텝 단위 적용; 작업영역·관절 한계 경계의 보호 정지만 즉시 정지)·3D 작업영역 경계(`z_tcp >= 0.08 m`, `r_tcp <= max_total_reach_m`) 클램프 및 ISO 13850 E-Stop 0ms 동결
  - 추론 지연 예산 (`PLAN.md` §6.3.3 / `ADR-007` §2, `P1-4`): 루프백 TCP 왕복 지연(`tcp_round_trip_ms`, 장면 렌더 포함, 20Hz 런당 `>= 600` 표본)이 **각 런 단독 `p99 <= 35.0 ms`** (다수 런 합산 판정 금지, 런별 `p50/p95/p99/max` 공개). 실시간 텔레메트리의 `infer_p95_ms`는 최근 200회 이동 창 참고 지표다.
  - 스파이크 보호: 지연이 `35.0 ms`를 넘어도 `100 ms` 이내면 유효 청크 잔여 스텝으로 앙상블을 유지한다(20Hz 루프·안전 하트비트 블로킹 `0건`). 서버 타임아웃 `> 100 ms` 또는 연결 단절 후 **유효 청크가 소진된 첫 틱**에 `failsafe_triggered = true`, `policy_version = "fallback"`으로 전환해 `SAFE_POSE` 감속 복귀(strict) 또는 내장 폴백 청크(FMS 기본)를 실행한다.

### 6.2 추론 요청 (`act_infer_request`)
- `obs_vector`: `omx_pack` 베이스 좌표계 기준 `[target_x_m, target_y_m, target_z_m, target_yaw_rad]`
  - §1.3 마운팅 규약에 따라 `omx_pack` `+X`축은 패킹–컨베이어 축 대비 `+90°` 회전 배치되므로, 정준 트레이 중심은 **`+Y: (0.000, +0.250)`** (`z ≈ 0.235 m`), 컨베이어 투입 중심은 **`-Y: (0.000, -0.240)`**이다.
- `overhead_rgb_b64`, `wrist_rgb_b64`: 선택 필드(빈 문자열일 경우 추론 서버가 `q_rad` + `obs_vector` 기반 오프스크린 렌더링 또는 상태 조건부 추론 수행)

```json
{
  "schema_version": "1.2",
  "type": "act_infer_request",
  "request_id": "act-req-0001",
  "timestamp_ms": 1796646800000,
  "episode_id": "EP-20261208-001-A1",
  "step_idx": 12,
  "domain": "degraded_real_sim",
  "q_rad": [0.0, -1.05, 0.35, 0.70],
  "q_vel_rad_s": [0.0, 0.0, 0.0, 0.0],
  "gripper_m": 0.056,
  "obs_vector": [0.015, 0.250, 0.235, 0.12],
  "overhead_rgb_b64": "",
  "wrist_rgb_b64": "",
  "chunk_size": 10
}
```

### 6.3 추론 응답 (`act_infer_response`)
- `action_chunk`: 길이 `K=10`인 `[q1, q2, q3, q4, gripper_m]` 2차원 배열
- 비동기 추론 타임아웃·지연·오류로 폴백 동작 시 폴백 청크는 정상 ACT Temporal Ensembling 버퍼에 적재하지 않고 분리 유지하며, 클라이언트 응답·텔레메트리의 `policy_version`에 `"fallback"`을 기록한다.

```json
{
  "schema_version": "1.2",
  "type": "act_infer_response",
  "request_id": "act-req-0001",
  "ok": true,
  "error_code": 0,
  "policy_version": "act_dr_finetune_dagger_v1",
  "model_backend": "pytorch_act_cvae_transformer",
  "infer_latency_ms": 4.82,
  "chunk_size": 10,
  "action_chunk": [
    [0.01, -0.98, 0.41, 0.65, 0.056]
  ]
}
```
