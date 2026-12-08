# PRJ-ROS2: 피지컬 AI 기반 병렬 스마트 물류 테스트베드 기획서 (v2.4)

> **문서 이력**: v1.0 초안 → v2.0 3개 봇 교차 검토 반영 → v2.1 3D 웹 관제 사이트·자체 실패/엣지 케이스 검증·Obsidian 진행/오전 6시 데일리 회고·크리티컬 Hard Stop 요구사항 추가 → v2.2 0단계 Gate 0 물리 기하(트레이 `+0.08m`, 픽업 `±50°~55°`/공칭 `±52.5°`, `SAFE_POSE`)·ISO 13850(`Reset ≠ Restart`, Fail-Closed 부팅)·학습 평면(`ArmActionTarget`, `success==True` 승격, ID:90 드리프트 임계값)·`ADR-005` 단계적 완료 조건 보정 반영 → v2.3 3단계 Gate 0 `ADR-006` 시뮬레이션 우선 완주(MuJoCo DR + `clean_sim`↔`degraded_real_sim` Sim-to-Sim 3단계 전이 + 비동기 ACT `K=10` 핫스왑/100Hz 안전 보간 + 3D 웹 관제 v3 30초 데모) 정합화 반영 → **v2.4 3단계 Gate 0 크로스체크 보정(`ADR-007`: 0~3단계 `2+1` 작업 슬롯 구조 공식 유지 및 원안 `3+3` 슬롯 3단계 완료 후 선택 과제 분리, `P1-4` 개별 런 단독 `p99 <= 35.0ms`[합산 희석 금지] + `max > 35ms` 스파이크 시 100Hz 안전 보간·100ms 타임아웃 Fail-safe 보호 필수화, `P1-5` `미보정 Rule`·`재보정 Rule` 공식 병기 + Zero-shot DR 우위 주장 엄격 한정 + 타깃 `5~20 데모` 저데이터 적응 비교 규격화, `P2-3` 3구간 비중첩 `mm/deg` 공식 오차 버킷 단일화) 확정 반영**
>
> **프로젝트 목표**: ROS 2 기반 다중 자율주행 물류 로봇(AMR), 고정형 로봇팔(OMX), 컨베이어, **실시간 3D 웹 관제 시스템(FMS)**이 유기적으로 동작하는 스마트 물류 테스트베드를 바닥부터 구축하고, **관제 평면·안전 평면·피지컬 AI 학습 데이터 평면을 분리해 자체 실패/엣지 케이스 및 Sim-to-Real까지 검증**하는 취업용 실전 포트폴리오.

---

## 1. 시스템 구성 및 하드웨어 스펙

### 1.1 장비 및 PC 구성
| 구분 | 장비 / 모델 | 수량 | ROS 2 네임스페이스 | 핵심 역할 및 물리 제약 반영 |
|---|---|---|---|---|
| **이동로봇 (AMR)** | TurtleBot3 Waffle (LiDAR + 전면 카메라 + 상부 트레이) | 3대 (실물 부족 시 실기 1 + 시뮬 2 Mixed-Reality 허용) | `/tb3_1`, `/tb3_2`, `/tb3_3` | 주문 이송, WHCA\* 계획 + 셀 Lock 주행, ArUco 정밀 도킹 (`laser_filters`로 트레이 기둥 마스킹) |
| **픽업 로봇팔** | OpenMANIPULATOR-X (4-DOF + 커스텀 핑거, 개구 폭 55~60mm) | 1대 (15~20cm 단상 고정) | `/omx_pick` | 정형 구간(고정 지그 공급대 → 로봇 트레이) 상차 담당 (해석적 4-DOF IK / `pick_ik`) |
| **패킹 로봇팔** | OpenMANIPULATOR-X (4-DOF + 커스텀 핑거 + 고정 카메라 + ≤30g 초경량 손목 카메라) | 1대 (15~20cm 단상 고정) | `/omx_pack` | **비정형 구간(트레이 위 변위 박스 → 컨베이어)** 하차 담당 (**Physical AI: LeRobot ACT**) |
| **텔레옵 수집 장치** | Leader OMX 1대 **또는** 게임패드/키보드 IK 텔레옵 인터페이스 | 1식 | `/teleop` | 실기 30~50 에피소드 데모 수집 및 실패 시 원격 개입(HIL / DAgger-lite) |
| **출고 컨베이어** | Stop-and-Go 컨베이어 + 입구/출구 포토센서 + 물리 E-Stop | 1대 | `/conveyor` | 래치 기반 이중 안전 인터록 출고 이송 |
| **중앙 관제 / 추론 PC** | 외장 NVIDIA GPU PC (USB 컨트롤러 포트 분리) | 1대 | `/fms` | FMS 배차·교통 제어, **실시간 3D 웹 관제 사이트(Three.js/WebGL)**, 비동기 ACT GPU 추론, 로컬 20Hz MCAP 저장 |

### 1.4 3D 웹 관제 사이트 & 자체 실패/엣지 케이스 시뮬레이터 요구사항
- **실시간 3D 관제 대시보드 (2D → 3D 업그레이드)**:
  - 브라우저에서 바로 동작하는 **Three.js / WebGL 기반 3D 스마트 물류 관제 사이트** 구축 (시점 회전·줌·탑뷰/쿼터뷰 전환 지원).
  - 3D 씬 구성: Waffle 3대(바퀴·LiDAR 스캔 링·적재 트레이·배터리 상태), 고정 OMX #1/#2(4-DOF 관절 실시간 움직임 + 작업 반경 표시), Stop-and-Go 컨베이어 + 포토센서, **`ADR-001` 공식 `2+1` 작업 베이(부채꼴 픽업 2슬롯 + 단일 패킹 1슬롯 + 전용 대기 셀)** 및 충전 3슬롯 + 벽면·기준 ArUco 마커(ID 01~21, 드리프트 기준 ID:90), WHCA\* 셀 점유(Lock) 상태 시각화.
  - WebSocket/FastAPI(또는 `rosbridge`) 게이트웨이를 통해 시뮬레이터(Gazebo/Python Sim) 및 실기 ROS 2 텔레메트리(`1~5Hz`)를 실시간 3D 동기화.
- **자체 실패·엣지 케이스 생성 및 검증 패널 (총 18종: 필수 장애 6종 `M1~M6` + 자체 엣지 12종 `E1~E12`)**:
  - 관제 UI 및 자동 테스트 러너에서 **코드·대시보드와 1:1 일치하는 18종 시나리오(`M1~M6`, `E1~E12`)를 버튼/스크립트로 직접 주입**하고 시스템의 안전 반응·복구(MTTR)·로그를 자동 검증한다.
  - **확정 자체 엣지 케이스 12종 (`E1~E12`)**:
    - `E1_BAY_CONTENTION`: 동시 베이 예약·주문 폭주 경합 → 대기 셀 유도
    - `E2_TRANSIT_CARGO_DROP`: 주행 중 화물 낙하 감지
    - `E3_PICK_EMPTY_TRAY`: 상차 후 빈 트레이 감지 → 1회 재시도 후 `EVICTING`
    - `E4_FMS_RESTART_RESYNC`: 노드/FMS 재시작 시 안전 정지 폴링 재동기화
    - `E5_LOW_SOC_CHAIN_BLOCK`: 연속 배차 배터리 마진 미달 → 충전 복귀 전환
    - `E6_CONVEYOR_ENTRY_FLICKER`: 컨베이어 입구 센서 채터링 시 래치 유지
    - `E7_WAIT_CLEAR_AGING_DEADLOCK`: `WAIT_CLEAR` 15초 에이징 / 30초 교착 복구
    - `E8_CAMERA_POSE_DRIFT`: 고정 카메라 기준 마커 `>=1.5cm / 2.0°` 드리프트 차단
    - `E9_HIL_INTERVENTION_MASK`: 원격 텔레옵 개입 `is_human_intervention` 프레임 마스킹
    - `E10_ARUCO_BLIND_LOW_LIGHT`: 근접 사각지대 `<20~25cm` `odom` 전환 및 저조도 마커 소실 복귀
    - `E11_WIFI_JITTER_DELAY`: 관제 Wi-Fi 지터·지연 시 안전 하트비트 분리 보호 검증
    - `E12_ADJACENT_BAY_ARM_MOTION`: 팔 동작 중 인접 베이 AMR 진입 시도 → Workspace Lock 스테이징 대기 차단

### 1.2 대상 물품 및 작업대 물리 규격 (4-DOF 손목 Yaw 부재 대응)
OMX는 4-DOF(Base Yaw, Shoulder/Elbow/Wrist Pitch)로 **손목 수평 회전(Wrist Yaw/Roll)이 불가능**하므로, 하드웨어 한계가 AI 성능 평가에 섞이지 않도록 물품 규격을 먼저 동결한다.
- **대상 물품**: 직경 **45~50mm 원통형 오브젝트(회전 불변)** 또는 한 변 **35~40mm 이하 소형 경량 큐브 + 고마찰 패드** (무게 ≤ 250g, OMX 정격 500g 대비 안전 여유 확보)
- **작업 배경**: MuJoCo–실기 RGB 도메인 갭 최소화를 위해 트레이 내부 및 패킹 작업대 배경은 **무광 단색**으로 통일
- **공급 장치**: 경사 중력 랙의 끼임(Jamming) 리스크를 피하기 위해 1차 실기에서는 **스토퍼/가이드가 있는 고정 지그(Jig) 3색 물품 공급 홈(빨강·파랑·초록; AMR 도킹 슬롯과 별개)**으로 정위치 공급

### 1.3 개발 환경 및 시뮬레이터 역할 분리 (0단계 첫 확정 항목)
- **Gazebo 고정**: Gazebo Classic(EOL) 배제 → **Gazebo Harmonic (`ros_gz`)** 고정
- **OS / ROS 2 단일안 확정 (`ADR-005` 기준 *안 A* 잠정 확정)**:
  - *안 A (채택 — 드라이버 안정성 우선)*: **Ubuntu 22.04 LTS (WSL2) + ROS 2 Humble + Gazebo Harmonic** (무단 설치 금지 준수: 사용자 설치 승인 전까지 Python 3.12 실행 미러 기반 0~2단계 코어 자율 개발 선행)
  - *안 B (대안 참고)*: Ubuntu 24.04 LTS + ROS 2 Jazzy + Gazebo Harmonic (`opennav_docking` 지원)
- **Python 환경 격리**: ROS 2(시스템 Python)와 LeRobot/PyTorch/MuJoCo(별도 venv 또는 Docker)를 분리하고 로컬 **ZMQ/gRPC 브리지**로 연결해 의존성 충돌 차단
- **시뮬레이터 역할 분리 (실시간 Co-Sim 금지)**:
  - **Gazebo Harmonic**: 창고 월드, Waffle 3대 Nav2/WHCA\*, ArUco 도킹, 컨베이어 인터록, FMS 통합 검증 전담
  - **MuJoCo**: `omx_pack` 접촉 물리, 스크립트 전문가 기반 합성 데이터 + Domain Randomization 사전학습, 정책 사전 검증 전담

---

## 2. 공간 레이아웃 및 무충돌 병렬 아키텍처

### 2.1 OMX 작업 반경을 반영한 현실적 베이 배치 (`ADR-001` `2+1` 작업 슬롯 유지) + 전 지점 ArUco 마커
고정 OMX의 유효 하향 파지 반경(적응 피치 48~90° 하향 파지 포함)은 **22~30cm**이므로, 1열 3슬롯(1.4m) 대신 **0~3단계 전 과정의 공식 작업 베이 레이아웃을 `ADR-001`의 `2+1 작업 슬롯 구조`(부채꼴 픽업 2슬롯 `픽업A`·`픽업B` + 단일 패킹 1슬롯 `패킹A` + 전용 대기 셀; 충전 3슬롯 `충전1~3` 별도)**로 확정·유지한다(리니어 레일 제외; **최초 원안의 `3+3` 작업 슬롯[픽업 3 + 패킹 3] 레이아웃은 3단계 완료 후 별도 선택 과제[향후 확장]**로 명확히 분리).

```text
                [고정 지그 공급대: 빨강 · 파랑 · 초록]
                     └─ 고정 OMX #1 (/omx_pick, 단상) ─┘
                   [픽업A] ID:11      [픽업B] ID:12       (트레이 중심 반경 26~28cm[공칭 27cm], ±50°~55°[공칭 ±52.5°] 부채꼴 정면 도킹)
                      ▲▼                  ▲▼
  [충전1] ID:01 ◄► ┌──────────────────────────────┐
  [충전2] ID:02 ◄► │ 자유 양방향 통로 (셀 75~80cm) │ ◄► [대기 스테이징] ◄► [패킹 슬롯] ID:21 ─ 고정 OMX #2 ─▶ [컨베이어]
  [충전3] ID:03 ◄► └──────────────────────────────┘                       (단일 고정 시점: ACT 최적화)
```

- **AMR 상부 트레이 TF 오프셋 규격 (`ADR-001`)**: Waffle 차체(`28.1cm × 30.6cm`) 2대 동시 도킹 시 차체 간섭을 원천 해소하기 위해 `tb3_i/base_footprint → tb3_i/tray_center_frame` 전방 오프셋을 **`+0.08 m`**(`dx=+0.08m, dy=0.0m, dz=+0.22m`)로 공식 규격화한다.
- **픽업 존 (`/omx_pick`)**: OMX 베이스 원점 대비 **AMR 트레이 중심(`tray_center_frame`, `tray_offset=+0.08m`) 기준 반경 `26~28cm` (공칭 `27cm`)** 원호 위에 **2슬롯(`픽업A` ID:11, `픽업B` ID:12)을 부채꼴 반각 `±50°~55°` (공칭 `±52.5°`)**로 배치한다. 두 슬롯 모두 OMX 정면 방향으로 도킹되어 OMX 4-DOF IK 100% 도달 및 `joint1` 한계 여유(`17~22°`)를 확보하고, Waffle 2대 동시 도킹 시 `omx_kinematics` OBB/SAT 실측 기준 공칭 차체 간격 **`+10.9 ~ +18.4 cm`**, 최악 도킹 오차(`±1.5cm, ±3°`) 하 최소 간격 **`+8.74 ~ +16.3 cm`** 무충돌 여유 및 더블 버퍼링(0초 전환)을 보장한다.
- **OMX 공식 홈 자세 (`SAFE_POSE`)**: `/omx_pick`, `/omx_pack` 공통 공식 홈 자세 기준값을 **`(0.0, -1.05, 0.35, 0.70) rad`**로 확정한다(전 관절 오차 **`±0.03 rad` 이내** AND `ExecuteSkill` `IDLE` 시 `SAFE_POSE` 인정).
- **패킹 존 (`/omx_pack`)**: LeRobot ACT가 단일 고정 카메라 시점 내 물체 변위 보정에 집중할 수 있도록 **단일 작업 슬롯 1개(`패킹A`, ID:21) + 별도 대기 셀(Waiting Cell, `WAIT_PACK`)**로 분리하여 0~3단계까지 동일하게 유지한다. *(원안의 `3+3` 다중 작업 슬롯 확장은 0~3단계 공식 범위에서 제외하며, 3단계 완료 후 별도 선택 과제로 분류)*
- **충전 존**: 1열 밀착 3슬롯(`충전1~3`, ID:01~03, 슬롯 중심 간격 50cm 이상).

### 2.2 계획(WHCA\*)과 실행(셀 Lock + FollowPath) 분리 및 2단계 ArUco 도킹
1. **격자 크기 & 실행 계층 분리**:
   - Waffle 외접원(44cm) + AMCL 오차(±5~10cm) + Nav2 여백을 고려해 통로 격자 셀 크기는 최소 **75~80cm**로 설계한다.
   - 중앙 FMS는 **WHCA\***로 경로와 방문 순서를 계획하되, 실행 계층은 절대 시간 `t` 추종이 아니라 **실측 포즈 기반 셀 점유 Lock/Unlock 핸드셰이크(ADG)**로 제어한다.
   - 이동로봇 액션은 `NavigateToPose` 대신 FMS 격자 경로 세그먼트를 그대로 추종하는 **`/tb3_i/follow_path` (`FollowPath`) + `RegulatedPurePursuitController`**를 사용하고, 타 로봇 근접 시 로컬 플래너의 **임의 우회 금지·제자리 대기(Wait)** + **LiDAR 근접 정지 안전 계층**을 적용한다.
2. **제어권 분리 (`twist_mux`) & 2구간 ArUco 도킹**:
   - `/tb3_i/cmd_vel` 우선순위: **`estop > dock_aruco > nav2`**.
   - 마커 규격: `DICT_4X4_50`, 벽면 고정 높이 부착, 카메라 `camera_info` 캘리브레이션 필수.
   - **근접 사각지대(Blind Spot) 대응**: 스테이징 셀 → 마커 전방 20~25cm까지는 ArUco 비주얼 서보잉(`y`, `yaw` 정렬), 최종 20~25cm 근접 구간은 마지막 추정 포즈 기반 `odom` 직선 진입(목표 도킹 정지 오차 **±1.5cm, ±3°**).
   - **후진 이탈(`UNDOCKING`)**: 전면 카메라가 벽면 ArUco를 계속 바라보므로 **ArUco 역방향 직진 보정**으로 이탈해 옆면 접촉 방지.
3. **맞교착 방지 & `WAIT_CLEAR` 원자적 출차 인터록**:
   - **베이 사전 예약 규칙**: 목적지 베이를 FMS에서 먼저 예약받은 로봇만 해당 베이의 진입 스테이징 셀로 이동한다. 베이 만석 시 전용 **대기 셀(Waiting Cell)**에서 대기해 스테이징 셀 맞교착을 원천 차단한다.
   - **출차(`UNDOCKING`) 3중 허가 조건** (모두 충족 시 전방 셀을 예약 테이블에 **원자적 Lock** 후 후진):
     1. 해당 베이 로봇팔 **`SAFE_POSE` 실측 확정** (기준 홈 자세 `(0.0, -1.05, 0.35, 0.70) rad` 대비 전 관절 오차 ±0.03 rad 이내 AND `ExecuteSkill` IDLE)
     2. 전방 스테이징 셀 **실측 비어 있음 + 타 로봇 Lock 없음**
     3. 로봇 자체 **후방 LiDAR 섹터(150~210°, 반경 0.8m) 실시간 클리어**
   - `WAIT_CLEAR` 장기 대기(예: 15초 초과) 시 우선순위 에이징(Aging) 상향, 30초 초과 시 교착 복구 절차 가동.
4. **연속 배차(Chain Dispatch) 배터리 기준**:
   - 단순 고정값 대신 `현재 SOC >= 다음 주문 예상 소모량 + 충전소 복귀 소모량 + 안전 마진(15%)`을 만족할 때만 패킹 완료 후 즉시 픽업으로 연속 배차한다.

---

## 3. 하이브리드 피지컬 AI & 다중 안전 인터록

### 3.1 규칙 기반(픽업) vs 피지컬 AI(패킹) 역할 분리
- **오차 원인 명확 분리 및 단일 공식 버킷 적용 (`P2-3` 확정)**:
  - **AMR 도킹 정지 오차**: ArUco 도킹으로 **±15.0 mm (±1.5 cm), ±3.0° 이내** 달성.
  - **패킹 비정형 오차**: 주행·제동 중 트레이 내부 물체 변위 및 의도적 외란으로 발생하는 **최대 `±40.0 mm (±4.0 cm), ±15.0°`** 복합 위치·회전 오차. 공식 평가는 §6.3에 정의된 **단일 3구간 비중첩 복합 오차 버킷(`A_1cm_5deg`: `0.0~10.0 mm / ±5.0°`, `B_3cm_10deg`: `10.0초과~30.0 mm / ±10.0°`, `C_4cm_15deg`: `30.0초과~40.0 mm / ±15.0°`)**을 일관되게 적용한다.
- **픽업 OMX #1 (`/omx_pick`)**: 고정 지그에서 정위치 파지 → **해석적 4-DOF IK / `pick_ik` (`RULE`)**로 고속·고신뢰 상차.
- **패킹 OMX #2 (`/omx_pack`) & 공식 이중 베이스라인·우위 주장 경계 (`P1-5` 확정)**: 비정형 트레이 위 박스 파지 → **LeRobot ACT (20Hz 통일)** 정책으로 실시간 보정 파지 후 컨베이어 적재. 공정하고 과장 없는 비교를 위해 평가 시 **`미보정 Rule`(소스 `clean_sim` 공칭 좌표·보정 고정 베이스라인)**과 **`재보정 Rule`(타깃 도메인 오프셋 사전 보정 / 오라클 상한 베이스라인)** 2종을 반드시 병기하며, **ACT 정책의 Rule 대비 우위 주장은 오직 "타깃 도메인 수동 재보정 없이 투입되는 조건(Zero-shot DR 전이 vs 미보정 Rule)"으로 엄격히 한정**한다(잘 보정된 Rule 대비 무조건적 우위 등 과장 표현 금지).
- **`ExecuteSkill` 핫스왑, 비동기 추론 지연 및 스파이크 안전 보호 기준 (`P1-4` 확정)**:
  - **100Hz 저수준 안전 보간 래퍼 (`SafetyInterpolator100Hz`)**: `ros2_control`/시뮬레이터 하단에 **단일 100Hz(`10ms`, 5 substeps) 안전 보간 브리지(각속도 `<= 2.5 rad/s`, 각가속도 `<= 35.0 rad/s²`, URDF 관절·그리퍼 한계, 3D 작업공간 경계 `z_tcp >= 0.08 m`, ISO 13850 E-Stop/Hold 0ms 즉시 동결)**를 두고, 상위 `ExecuteSkill`이 `SAFE_POSE` 및 유휴(`IDLE`) 확인 후에만 입력 소스(`RULE | TELEOP | ACT`)를 원자적으로 스위칭한다.
  - **비동기 ACT 20Hz 추론 지연 합격선 (합산 희석 금지)**: 추론 서버 프로세스와 20Hz(`50ms`) `K=10` Action Chunk 큐/Temporal Ensembling 실행기를 비블로킹 구조로 분리한다. 루프백 TCP 왕복 추론 지연(장면 렌더 포함)은 **각 런(개별 실행, 런당 `≥ 600` 표본) 단독 기준 `p99 <= 35.0 ms`**를 모든 런에서 충족해야 한다(**여러 런의 표본을 합산[pooling]해 특정 런의 `p99 > 35.0 ms` 초과를 희석하는 판정 금지**).
  - **단발 스파이크(`max > 35.0 ms` / `> 100.0 ms`) 시 안전 평면 보호 필수 검증**: 비실시간 OS 스케줄링 지터 등 단발 스파이크로 **`max > 35.0 ms`(또는 IPC 타임아웃 `> 100.0 ms`)가 발생하더라도**: ① 20Hz 제어 루프 및 10Hz+ 안전 하트비트 평면의 **블로킹이 `0건`**이어야 하고, ② 유효 청크 잔여 스텝 보간 후 **`> 100.0 ms` 타임아웃(또는 연결 단절·청크 소진) 시 즉시 `100ms` 타임아웃 Fail-safe(`SAFE_POSE` 유지/감속 복귀 보호)가 작동**해야 하며, ③ 전 구간에서 **100Hz 안전 보간기가 작동하여 급격한 관절 점프 없이 안전 위반 `safety_violations == 0건`**을 유지함을 필수로 검증해야 한다.
  - **ACT 명시적 종료·실패 판정기**: 그리퍼 상태 + 컨베이어 입구 포토센서 + 최대 스텝 타임아웃 + 관절 토크/작업공간 이탈로 성공/실패를 명확히 판정한다. 연속 2회 실패 시 `FAILED` 전이 → 팔 `SAFE_POSE` 복귀 → **해당 AMR 강제 출차(Slot Eviction)**로 FIFO 정체를 방지한다.

### 3.2 로봇팔–AMR–컨베이어 안전 인터록 및 E-Stop (ISO 13850)
1. **로봇팔 ↔ AMR 상호 잠금**:
   - 팔 작업 시작 조건: `[AMR 도킹 완료] AND [AMR 정지 잠금(cmd_vel=0, brake/hold)]`
   - 팔 동작 중 인접 베이로의 AMR 진입/이탈 시 작업영역(Workspace) 상호배제 잠금 적용.
2. **컨베이어 Stop-and-Go 래치 기반 이중 인터록** (단일 안전 인터록 노드가 상호배제 관리):
   - **구동 시작(Latch)**: `[입구 포토센서 감지] AND [omx_pack SAFE_POSE 실측 확인(±0.03 rad & IDLE)] AND [E-Stop 미작동 및 운전 재개 승인(estop_latched=False & resume_required=False)]` → 벨트 `RUNNING` 상태 래치.
   - **정상 구동 정지**: `[출구 포토센서 감지]` → 벨트 `STOPPED` 복귀 (입구 센서 이탈 즉시 멈추는 오동작 방지).
   - **이송 타임아웃 / 걸림 장애(`> 6초`)**: 벨트 즉시 `FAULT` 전이 및 안전 평면 `ESTOP_LATCHED` 비상정지 래치 발동 + 관제 알림.
   - **팔 적재 차단**: 컨베이어가 `STOPPED` 상태가 아니면 `omx_pack` 적재 스킬 실행 금지.
3. **E-Stop, Reset ≠ Restart 분리 및 Fail-Closed 부팅 (ISO 13850 / `ADR-002`)**:
   - **안전 하트비트 분리 & Fail-Closed 부팅**: 관제 평면(1~5Hz)과 물리적으로 분리된 **안전 하트비트 전용 채널(10Hz+, 4개 필수 노드: `fms` `/fms/heartbeat`, `conveyor` `/conveyor/heartbeat`, `omx_pick` `/omx_pick/heartbeat`, `omx_pack` `/omx_pack/heartbeat`)**로 **500ms Watchdog**를 감시한다. 시스템 초기 기동 시 모든 필수 하트비트(4노드: `fms`, `conveyor`, `omx_pick`, `omx_pack`)가 정상 실수신되기 전에는 전 장비의 기동을 차단하는 **Fail-Closed 부팅 원칙**을 적용한다.
   - **ISO 13850 비상정지 래치 & Reset ≠ Restart (운전 재개 분리)**: 하트비트 단절(>500ms), 물리 E-Stop, `/safety/estop`, 컨베이어 타임아웃 발동 시 즉시 `ESTOP_LATCHED` 상태로 래치되어 AMR·OMX 2대·컨베이어 전원/구동을 차단한다. 장애 제거 후 비상정지 해제(`ResetEStop` / WS `reset_estop`)를 실행하더라도 **래치만 해제될 뿐 시스템은 `resume_required=True`(재개 대기 Hold) 상태를 유지**하며, 별도의 **명시적 운전 재개 명령(`ResumeOperation` / WS `resume_operation`) 및 상태 재동기화(`RECOVERING`)** 전에는 AMR·로봇팔·컨베이어가 자동 기동하지 않는다.

---

## 4. 3-평면 분리 아키텍처 & 데이터 파이프라인

| 평면 | 주기 / 경로 | 수집·전송 항목 | 목적 |
|---|---|---|---|
| **안전 평면 (Safety)** | **10~20Hz** (유선/저지연 전용) | `/safety/estop`(`estop_latched`, `resume_required`), 4노드 하트비트(500ms Watchdog, Fail-Closed 부팅), 팔 `SAFE_POSE` 실측 상태 | 비상정지, `Reset ≠ Restart` 인터록, Fail-Closed 보호 |
| **관제 평면 (Telemetry)** | **1~5Hz** (네트워크 → FMS/Web) | 주문/로봇 상태, 2D 포즈, SOC, ArUco 도킹 오차, 셀 Lock 상태, `order_id`/`episode_id` 요약 | 배차, 모니터링, KPI 대시보드 (Wi-Fi 보호) |
| **학습 평면 (Physical AI)** | **20Hz 통일** (OMX #2 로컬 SSD 직접 기록) | `CompressedImage`(고정/손목 RGB), `/omx_pack/joint_states`(위치·속도·전류 `effort`), **20Hz 목표 명령 `/omx_pack/action` (`ArmActionTarget`)**, `/omx_pack/episode_event` 메타데이터 | 연속 `rosbag2(MCAP)` 기록 + 이벤트 기반 오프라인 자동 분할 → **LeRobot(Parquet+MP4)** 변환 |

- **1:1 추적성 (`order_id` ↔ `episode_id`)**: `ExecuteSkill` Goal에 `order_id`, `episode_id`, `robot_id`, `bay_id`, `attempt`를 필수 포함하여 관제 DB와 MCAP 메타데이터를 1:1 연결한다(주문 1건당 재시도 포함 다수 에피소드 허용).
- **에피소드 무결성 & HIL 기록**:
  - `rosbag2_py` API 또는 연속 녹화 + `/omx_pack/episode_event`(`START | END | ABORT`, `success`, `success_source`, `policy_version`, `git_commit`, `env: mujoco|real`) 및 20Hz 목표 명령 토픽 `/omx_pack/action`(`ArmActionTarget`: `stamp`, `episode_id`, `position[5]`, `source`, `is_human_intervention`) 동시 기록으로 앞뒤 프레임 손실 방지.
  - HIL 원격 개입 구간은 프레임 단위 `is_human_intervention` 플래그로 마스킹해 DAgger-lite 재학습에 활용.
  - **시간 동기화 & Sanity Check 승격 기준**: 실기 로컬 NTP/Chrony(수 ms 이내), 시뮬 `/clock` 통일. 20Hz 기준 타임스탬프 스큐(`≤25ms`), 프레임 드롭률(`≤1%`), `effort` 비어있음/NaN 여부를 자동 검사하고, **`END` 이벤트 중 `success == True`인 에피소드만 모방학습 데이터셋으로 기본 승격**한다(`success == False` 및 `ABORT` 에피소드는 학습셋에서 제외하고 반려 기록으로 남김).
  - **카메라 자세 드리프트 점검**: 고정 오버헤드 카메라 시야 내 기준 ArUco 마커(**ID:90**)를 상시 감시하여, 초기 캘리브레이션 대비 **`평행이동 >= 1.5 cm (0.015 m)` 또는 `회전 >= 2.0°`** 드리프트 감지 시 실행 전 차단 및 재캘리브레이션 경보를 발령한다.

---

## 5. ROS 2 인터페이스 & 분리된 상태머신

### 5.1 TF 및 DDS 기준 (0단계 동결)
- **TF 구조**: 단일 글로벌 `/tf`, `/tf_static` + 공통 `map` + 로봇별 `frame_prefix` (`tb3_i/odom`, `tb3_i/base_footprint`, `tb3_i/tray_center_frame` [`dx=+0.08m, dy=0.0m, dz=+0.22m`], `tb3_i/camera_rgb_optical_frame` 등), 기동 시 충전 베이 좌표로 `initialpose` 자동 주입.
- **DDS & 시뮬레이션 부하 보호**: `ROS_DOMAIN_ID` 고정 + CycloneDDS unicast(또는 FastDDS Discovery Server). Gazebo 내 AMR 도킹 카메라는 640×480 @ 15Hz 상한 및 비도킹 구간 처리 스킵으로 RTF 보호.

### 5.2 상태머신 분리 (주문 상태 vs 로봇 상태)
패킹 완료 후 컨베이어 출고(`CONVEYOR_OUT`)가 로봇의 후진 대기(`WAIT_CLEAR_PACK`)에 블로킹되지 않도록 **주문 상태**와 **로봇 상태**를 분리한다.

- **주문 상태 (`OrderState`)**:
  `CREATED → ASSIGNED → PICKING → IN_TRANSIT → PACKING → CONVEYOR_OUT → COMPLETED`
  *(예외: 어느 단계든 취소 시 `CANCELLED`, 최대 재시도 초과 시 `FAILED`)*
- **로봇 상태 (`RobotState`)**:
  `CHARGING → WAIT_CLEAR → UNDOCKING → NAV_TO_WAIT / NAV_TO_BAY → DOCKING → DOCKED_PICK / DOCKED_PACK → WAIT_CLEAR → UNDOCKING → (연속 배차 or NAV_TO_CHARGE)`
  *(예외: `RECOVERING`, `EVICTING`(실패 슬롯 강제 퇴거), `ESTOP_LATCHED`, `FAULT`)*
- **핵심 예외 복구 정책**:
  - **상차 직후 빈 트레이 감지(`E3_PICK_EMPTY_TRAY`, `DOCKED_PICK` 베이 도킹 중)**: 상부 카메라 또는 그리퍼 `effort`로 감지 → 재시도 1회 후 실패 시 베이 강제 퇴거(`DOCKED_PICK → EVICTING → WAIT_CLEAR → UNDOCKING → NAV_TO_CHARGE`) + 주문 `FAILED`.
  - **통로 주행 중 화물 낙하 감지(`E2_TRANSIT_CARGO_DROP`, `NAV_TO_BAY / NAV_TO_WAIT` 주행 중)**: `RECOVERING` 안전 정지 후 픽업 재시도 1회(`RECOVERING → NAV_TO_BAY`), 재실패 시 충전 복귀(`RECOVERING → NAV_TO_CHARGE`) + 주문 `FAILED`.
  - ArUco 분실 / 도킹 타임아웃(15초): 안전 정지 후 스테이징 셀 복귀 → 재시도 1회 후 관제 알림.
  - 노드 다운 / FMS 재시작 / E-Stop 복구: `ResetEStop` 후 `resume_required=True` 대기(Hold) 상태에서 각 장비 상태 조회(Health/Pose Poll) 및 명시적 `ResumeOperation` 승인을 거쳐 `RECOVERING`으로 상태머신 재동기화.

### 5.3 전용 인터페이스 패키지 (`prj_ros2_interfaces`) 핵심 스펙
- `/tb3_i/follow_path`: Nav2 `FollowPath` Action (FMS 셀 Lock 기반 경로 세그먼트 추종)
- `/tb3_i/dock_aruco`: Goal(`aruco_id`, `mode: DOCK|UNDOCK`, `target_dist_m`, `timeout_sec`) / Result(`success`, `lateral_err_m`, `yaw_err_rad`, `error_code`)
- `/omx_*/execute_skill`: Goal(`order_id`, `episode_id`, `robot_id`, `bay_id`, `attempt`, `skill_name`, `mode: RULE|TELEOP|ACT`, `task_prompt`, `timeout_sec`) / Feedback(`phase`, `step_count`, `is_human_intervention`) / Result(`success`, `error_code`, `duration_sec`)
- `/omx_pack/action`: 20Hz 목표 명령 Topic (`ArmActionTarget`: `stamp`, `episode_id`, `position[5]`, `source`, `is_human_intervention`)
- `/omx_pack/episode_event`: 에피소드 경계·승격 메타데이터 Topic (`EpisodeEvent`: `stamp`, `order_id`, `episode_id`, `robot_id`, `bay_id`, `attempt`, `event_type: START|END|ABORT`, `success`, `success_source`, `policy_version`, `git_commit`, `env`, `is_human_intervention`, `error_code`)
- `/conveyor/set_state` (Service), `/conveyor/sensor_state` (Topic: `entry_detected`, `exit_detected`, `state`)
- `/safety/estop` (Topic: `estop_latched`, `resume_required` 등), `/safety/reset_estop` (`ResetEStop` Service / WS `reset_estop`: 래치 해제 후 `resume_required=True` 유지), `/safety/resume_operation` (`ResumeOperation` Service / WS `resume_operation`: 명시적 운전 재개), 4노드 필수 하트비트 `/fms/heartbeat`, `/conveyor/heartbeat`, `/omx_pick/heartbeat`, `/omx_pack/heartbeat` (10Hz+, 500ms Watchdog, Fail-Closed 부팅)
- `/fms/robot_status` (1~5Hz: `robot_id`, `order_id`, `state`, `pose`, `battery_soc`, `dock_err`, `error_code`, `stamp`)

---

## 6. 단계별 로드맵, 제외 범위 및 검증 기준 (KPI)

### 6.1 4단계 구현 로드맵 및 단계별 완료 조건(Exit Criteria)
| 단계 | 핵심 구축 내용 | 완료 조건 (Exit Criteria) |
|---|---|---|
| **0단계 (스키마·기구학·안전 불변식 동결 & `ADR-005` 빌드 게이트)** | OS/ROS 2 단일안(`ADR-005`: WSL2 Ubuntu 22.04 + Humble + Gazebo Harmonic) 확정, `prj_ros2_interfaces` IDL·Python 미러, 트레이 `+0.08m` + 부채꼴 `±50°~55°`(공칭 `±52.5°`) 2슬롯 4-DOF IK·무충돌 기하 검증, Fail-Closed 부팅 및 ISO 13850(`Reset ≠ Restart`) 인터록, 로컬 IPC 브리지, 20Hz MCAP→LeRobot(`ArmActionTarget`) 스키마·Sanity Check 구축 | **① 0단계 코어 동결**: `prj_ros2_interfaces` IDL·Python 미러 동결, 4-DOF IK + Waffle 2대 동시 도킹 무충돌 검증(`omx_kinematics` OBB/SAT 실측 최악 도킹 오차 하 `+8.74 ~ +16.3 cm`, 공칭 `+10.9 ~ +18.4 cm` 여유) 통과, Fail-Closed ISO 13850 안전 인터록 검증, 로컬 IPC 지연 벤치마크, 20Hz MCAP→LeRobot 스키마·Sanity Check(`END & success==True` 승격) 통과, 물품·카메라(ID:90 드리프트 차단 임계값) 규격 확정<br>**② ROS 2 / 실기 하드웨어 빌드 게이트 (`ADR-005`)**: WSL2 ROS 2 Humble + Gazebo Harmonic 시스템 설치 **사용자 승인 직후** `colcon build` 컴파일 및 실기 OMX `joint_states.effort`·단상 파지 실측 수행 *(0~2단계 Python FMS·3D 웹 관제·18종[`M1~M6` + `E1~E12`] 장애/엣지 검증 자율 개발은 블로킹 없이 선행)* |
| **1단계 (MVP 단일 루프 + 데이터 개통)** | Gazebo `tb3_1` + `omx_pick`(IK) + `omx_pack`(Rule) + `fms_core` + 컨베이어 래치 인터록 + 로컬 20Hz MCAP→LeRobot 변환기 | 단일 주문 E2E 10회 연속 성공, MCAP→LeRobot 변환 및 Sanity Check(스큐 ≤25ms, 드롭 ≤1%) 100% 통과 |
| **2단계 (멀티플릿 + 무충돌 WHCA\* + ArUco)** | `tb3_1~3` 3대 + **`ADR-001` `2+1` 작업 슬롯**(부채꼴 픽업 2슬롯 + 단일 패킹 1슬롯 + 전용 대기 셀) + WHCA\*/셀 Lock(`FollowPath`) + ArUco 2구간 도킹 + `WAIT_CLEAR` 3중 인터록 + 장애·엣지 18종 주입 검증 | 연속 주문 20회 E2E 성공률 ≥90%, 충돌·데드락 0건, 아래 필수 장애 6종(`M1~M6`) 및 자체 엣지 12종(`E1~E12`) 총 18종 전부 통과 |
| **3단계 (패킹 AI & Sim-to-Sim / Sim-to-Real 전이 — `ADR-006`·`ADR-007`)** | `ADR-001` **`2+1` 작업 슬롯 유지** 하 로컬 격리 `.venv` 기반 MuJoCo 접촉 물리 DR 사전학습 + **Sim-to-Sim(`clean_sim` ↔ 마찰·조명·카메라 보정 오차·관절 백래시 열화 `degraded_real_sim` 가상 실기) 전이 및 타깃 저데이터(`5~20 데모`) 적응 검증** + DAgger-lite HIL 개입 + 로컬 TCP/IPC 비동기 `omx_pack` ACT 핫스왑(`K=10` Action Chunking + Temporal Ensembling @ 20Hz) + 저수준 100Hz 안전 보간 래퍼(`≤2.5 rad/s`, `≤35.0 rad/s²`, 한계·작업영역·ISO 13850 E-Stop/Hold 차단) 및 `100ms` 타임아웃 Fail-safe + **3D 웹 관제 v3**(실시간 ACT 텔레메트리·청크 궤적·KPI 비교 오버레이) 및 **30초 포트폴리오 데모** *(1월 이후 실기 하드웨어 게이트에서 실기 텔레옵 30~50회 파인튜닝 확장; 원안 `3+3` 슬롯 확장은 3단계 완료 후 별도 선택 과제)* | **① `ADR-006`·`ADR-007` 시뮬레이션 공식 완주 게이트**:<br>• **단일 3구간 비중첩 오차 버킷(`P2-3`)**: `A_1cm_5deg`(`0~10mm / ±5°`), `B_3cm_10deg`(`10초과~30mm / ±10°`), `C_4cm_15deg`(`30초과~40mm / ±15°`) 각 `N≥30회` 동일 시드 평가에서 **비정형 구간(`B+C` 합산 및 각 버킷) ACT 파지 성공률 `≥85.0%`** 달성<br>• **이중 베이스라인·우위 한정·저데이터 비교(`P1-5`)**: `미보정 Rule`(소스 공칭 고정) 및 `재보정 Rule`(타깃 오프셋 보정/오라클) 필수 병기, **ACT의 Rule 대비 우위 주장은 "타깃 수동 재보정 없는 조건(Zero-shot DR 전이 vs 미보정 Rule)"으로 엄격히 한정(과장 금지)**, 타깃 **저데이터(`5~20 데모`, 표준 `10 데모` 또는 `5/10/20` 곡선) `Target Scratch` vs `DR Pretrain + Fine-tune` 적응 이득 비교**를 `docs/experiments/KPI_LOG.md`에 정량 기록<br>• **추론 지연 & 스파이크 안전 보호(`P1-4`)**: 20Hz 비동기 추론 지연 **각 개별 런 단독 `p99 <= 35.0ms`(다수 런 합산 희석 금지)** 달성 + **`max > 35.0ms` 및 `>100.0ms` 스파이크 발생/주입 시 제어 루프 비블로킹·`100ms` 타임아웃 Fail-safe(`SAFE_POSE` 유지/복귀)·`100Hz` 안전 보간 위반 `0건`(급격한 관절 점프 `0건`)** 검증 통과<br>• **관제·데모**: 3D 웹 관제 v3 및 **30초 데모** 완성<br>**② 실기 Sim-to-Real 확장 게이트 (`ADR-005`/`ADR-006`, 1월 이후)**: WSL2 ROS 2 Humble + Gazebo Harmonic 및 실기 OMX/Waffle 연결 후 실기 30~50회 파인튜닝 검증 |

### 6.2 1차 범위 명시적 제외 및 3단계 이후 선택 과제 분리 (중도 하차 방지)
1. 최초 원안의 **`3+3` 작업 슬롯 레이아웃(픽업 3슬롯 + 패킹 3슬롯)** 및 1축 리니어 레일 기반 고정 OMX 1대 1열 3슬롯(1.4m) 물리 커버 → **0~3단계 공식 레이아웃은 `ADR-001`의 `2+1` 작업 슬롯 구조(부채꼴 픽업 2슬롯 + 단일 패킹 1슬롯 + 전용 대기 셀; 충전 3슬롯 별도)로 일관되게 유지·동결**하며, 원안의 `3+3` 슬롯 확장은 **3단계 완료 후 별도 선택 과제(향후 확장)**로 명확히 분리
2. 실기 1cm 물리 접점 자동 충전 도킹 (→ 충전 베이 ArUco 도킹 + SOC 시뮬레이션 교대로 대체)
3. Gazebo–MuJoCo 실시간 양방향 동기화(Co-Sim) 및 비정형 다품종 범용 멀티태스크 VLA

### 6.3 면접 대비 정량 KPI 합격선 & 장애 주입 체크리스트 (`ADR-007` Gate 0 확정 규격)
- **정량 KPI (3단계 패킹 AI 평가는 아래 단일 공식 3구간 버킷별 각 `N ≥ 30회`[권장 `N = 50회`], 동일 고정 시드·동일 초기 외란 조건 기준)**:
  1. **단일 공식 오차 버킷 경계 정의 (`P2-3` 확정 — 4구간/3구간 혼용 폐기, 3구간 비중첩 `mm/deg` 단일화)**:
     - 기준 좌표계: `omx_pack` 작업대 내 `tray_center_frame` 공칭 중심 대비 물체 초기 평면 위치 오차 `(Δx, Δy)`의 체비쇼프 반폭 **`r_xy = max(|Δx|, |Δy|) [mm]`** 및 수평 회전 오차 **`|Δψ| [deg]`**. 하위 버킷과의 중첩 희석을 원천 차단하기 위해 **`r_xy` 구간을 상호 배타적(비중첩 사각 링, Disjoint Annular Box)으로 분할**한다.

     | 버킷 코드 ID (`BUCKETS`) | 리포트/표 호환 키 | 구간 역할 | 평면 위치 오차 경계 `r_xy = max(\|Δx\|, \|Δy\|)` | 회전(Yaw) 오차 경계 `\|Δψ\|` | 균등 샘플링 규격 | 비정형 KPI(`Unstructured`) 집계 | 최소 시행 수 |
     |---|---|---|---|---|---|---|---|
     | `A_1cm_5deg` | `±1cm` | 정형·도킹 잔류 대조군 | **`0.0 mm <= r_xy <= 10.0 mm`** (`0.0 ~ 1.0 cm`) | **`0.0° <= \|Δψ\| <= 5.0°`** | `[-10.0, +10.0]^2 mm` 균등 × `U(-5.0°, +5.0°)` | 제외 (정형 기준선) | `N >= 30` |
     | `B_3cm_10deg` | `±3cm` | 중위 비정형 구간 | **`10.0 mm < r_xy <= 30.0 mm`** (`1.0 초과 ~ 3.0 cm`) | **`0.0° <= \|Δψ\| <= 10.0°`** | `([-30.0, +30.0]^2 \ [-10.0, +10.0]^2) mm` 사각 링 균등 × `U(-10.0°, +10.0°)` | **포함 (`B + C` 합산)** | `N >= 30` |
     | `C_4cm_15deg` | `±4cm_15deg` | 고변위 비정형 구간 | **`30.0 mm < r_xy <= 40.0 mm`** (`3.0 초과 ~ 4.0 cm`) | **`0.0° <= \|Δψ\| <= 15.0°`** | `([-40.0, +40.0]^2 \ [-30.0, +30.0]^2) mm` 사각 링 균등 × `U(-15.0°, +15.0°)` | **포함 (`B + C` 합산)** | `N >= 30` |

     - **비정형 파지 합격선**: 공식 비정형 구간(`Unstructured = B_3cm_10deg + C_4cm_15deg` 합산, `10.0 mm < r_xy <= 40.0 mm`, 총 `2N >= 60회`) 및 `B_3cm_10deg`·`C_4cm_15deg` 각 버킷에서 최종 ACT 정책 성공률 **`≥ 85.0%`** 달성 (`docs/experiments/KPI_LOG.md`에 Wilson 95% 신뢰구간 `[lo, hi]` 필수 병기).

  2. **공식 이중 Rule 베이스라인 병기 · 우위 주장 한정 · Sim-to-Sim 저데이터 적응 비교 규격 (`P1-5` 확정)**:
     - **공식 베이스라인 2종 주 테이블 동등 병기 (보조 격하 금지)**:
       - **`Rule-Uncalibrated` (미보정 Rule — 소스 공칭 고정 베이스라인)**: 소스(`clean_sim`) 공칭 카메라 픽셀→미터 변환 및 기구학 파라미터를 고정 적용하고 타깃(`degraded_real_sim`) 수동 재보정을 수행하지 않은 비전 보정 IK 정책.
       - **`Rule-Recalibrated` (재보정 Rule — 타깃 오프셋 사전 보정 / 오라클 상한 베이스라인)**: 타깃(`degraded_real_sim`) 관측/데모로 카메라·작업대 변환 오프셋을 사전 재보정한 비전 보정 IK 정책.
     - **우위 주장 엄격 한정 (과장 금지 규칙)**: ACT 정책의 Rule 대비 우위 주장은 오직 **"타깃 도메인 수동 재보정 없이 투입되는 조건(Zero-shot DR 전이: `ACT-DR-ZeroShot` vs `Rule-Uncalibrated`)"**으로만 한정한다. 타깃 오프셋을 사전 보정한 `Rule-Recalibrated` 대비 무조건적 우위를 주장하거나 일반화하는 표현을 문서·대시보드·데모 전반에서 금지한다.
     - **공식 평가 테이블 필수 비교군 규격 (`docs/experiments/KPI_LOG.md` 주 테이블 표준 행)**:
       | 비교군 ID | 공식 표기명 | 사전학습 / 타깃 데이터·보정 조건 | 필수 검증 목적 |
       |---|---|---|---|
       | `rule_ik` | **미보정 Rule (소스 공칭 고정 베이스라인)** | 학습 없음 / 소스 `clean_sim` 공칭 보정 고정 (타깃 데이터 `0`) | 수동 재보정 없는 조건의 공칭 Rule 기준선 |
       | `rule_ik_target_recalibrated` | **재보정 Rule (타깃 오프셋 보정 / 오라클 베이스라인)** | 학습 없음 / 타깃 도메인 오프셋 사전 보정 적용 | 기하학적 파지 가능 상한(Oracle) 병기 기준선 |
       | `act_zero_shot` | **ACT Clean Zero-shot** | `clean_sim` 단독 학습 → 타깃 데이터 `0` | 순수 Sim-to-Sim 도메인 열화 폭 정량 확인 |
       | `act_dr_pretrain_only` | **ACT DR Zero-shot (수동 재보정 없음)** | MuJoCo 접촉 물리 DR 사전학습 → **타깃 데이터 `0`** | **미보정 Rule 대비 무보정 전이 우위 핵심 검증군** |
       | `act_scratch_low` | **ACT Target Scratch (저데이터 `5~20 데모`)** | 사전학습 없음 → 타깃 단독 **`N_low ∈ [5, 20]` 데모** *(표준 `10 데모`, 선택 시 `5/10/20` 병기)* | 저데이터 구간 타깃 단독 학습 한계 측정 |
       | `act_dr_finetune_low` | **ACT DR + Target Fine-tune (저데이터 `5~20 데모`)** | MuJoCo DR 사전학습 → 타깃 **`act_scratch_low`와 동일 `N_low` 데모** 파인튜닝 | **40데모 포화 이전 DR 사전학습의 실질적 샘플 효율·적응 이득 입증** |
       | `act_scratch` | **ACT Target Scratch (충분 데이터 `40~50 데모`)** | 사전학습 없음 → 타깃 단독 `40~50` 데모 | 타깃 충분 데이터 수렴 기준선 |
       | `act_dr_finetune` | **ACT DR + Target Fine-tune (`40~50 데모`)** | MuJoCo DR 사전학습 → 타깃 `40~50` 데모 파인튜닝 | 충분 데이터 파인튜닝 수렴 확인 |
       | `act_dr_finetune_dagger` | **ACT DR + Fine-tune + DAgger-lite HIL (Final)** | MuJoCo DR + 타깃 파인튜닝 + HIL 개입 데이터 *(개입 수집 분포 명시 필수)* | 최종 통합 정책 및 3D 웹 관제 v3 / 30초 데모 구동 |
     - **실기 Sim-to-Real 확장 기준 (1월 이후 실기 연결 시)**: 위 표 규격을 실기 도메인으로 동일 확장(미보정/재보정 Rule 병기 + 실기 저데이터 `5~20회` 및 `30~50회` Scratch vs MuJoCo DR 파인튜닝 비교).

  3. **비동기 20Hz ACT 추론 지연 및 스파이크 안전 평면 보호 합격 기준 (`P1-4` 확정)**:
     - **개별 런 단독 지연 기준 (합산 희석 금지)**: 루프백 TCP 왕복 추론 지연(`tcp_round_trip_ms`, 장면 렌더 포함, 20Hz 주기 `≥ 600` 표본/런, 반복 측정 시 **모든 개별 런 각각**)에서 **`각 런(개별 실행) 단독 p99 <= 35.0 ms`**를 전원 통과해야 한다(다수 런 표본 합산 평균/백분위수로 개별 런의 `p99 > 35.0 ms` 초과를 가리는 판정 금지; 런별 `p50 / p95 / p99 / max` 전수 기록).
     - **단발 스파이크(`max > 35.0 ms` / `> 100.0 ms`) 안전 보호 필수 검증**: OS 스케줄링 등 단발 지연 스파이크로 `max > 35.0 ms`가 발생하거나 인위적 타임아웃(`> 100.0 ms`)을 주입한 시험에서 **① 20Hz 제어 루프 및 안전 하트비트 블로킹 `0건`, ② 유효 청크 소진 및 `> 100.0 ms` 지연 시 `100ms` 타임아웃 Fail-safe(`SAFE_POSE` 유지/감속 복귀) 즉시 작동, ③ 100Hz 안전 보간기(`SafetyInterpolator100Hz`: `≤ 2.5 rad/s`, `≤ 35.0 rad/s²`, 관절·작업영역 한계, ISO 13850 E-Stop 0ms 동결)에 의한 급격한 관절 점프 차단 및 `safety_violations == 0건`**을 모두 충족해야 합격으로 판정한다.

  4. **FMS 무중단 안정성**: 연속 주문 20~30건 테스트 E2E 성공률 ≥ 90%, 분당 처리량(Orders/min), 충돌 0건, 데드락(30초 이상 정체 기준) 0건, ArUco 도킹 오차 ≤ ±1.5cm, 장애 복구 시간(MTTR) 기록
- **필수 장애 주입(Fault Injection) 검증 6종 (`M1~M6`)**:
  - `M1` (①): 물리/소프트웨어 E-Stop 발동 및 `ResetEStop` 후에도 `resume_required=True` 유지(명시적 `ResumeOperation` 전 자동 재개 차단) 확인
  - `M2` (②): Wi-Fi/하트비트 단절(>500ms) 시 Fail-safe 정지 확인
  - `M3` (③): ArUco 마커 가림 시 타임아웃 및 안전 복귀 확인
  - `M4` (④): 컨베이어 출구 장애물/타임아웃 시 비상정지 및 알림 확인
  - `M5` (⑤): 패킹 연속 2회 실패 시 `SAFE_POSE` 복귀 + 슬롯 강제 퇴거(`EVICTING`) 확인
  - `M6` (⑥): 전방 스테이징 셀 점유 상태에서 `WAIT_CLEAR` 대기 및 클리어 후 정상 출차 확인
- **확정 자체 엣지 케이스(Self-Edge Cases) 검증 12종 (`E1~E12`, 필수 장애 6종 포함 총 18종)**:
  - `E1_BAY_CONTENTION` (동시 베이 예약·주문 폭주 경합 → 대기 셀 유도)
  - `E2_TRANSIT_CARGO_DROP` (주행 중 화물 낙하 감지)
  - `E3_PICK_EMPTY_TRAY` (상차 후 빈 트레이 감지 → 1회 재시도 후 `EVICTING`)
  - `E4_FMS_RESTART_RESYNC` (노드/FMS 재시작 시 안전 정지 폴링 재동기화)
  - `E5_LOW_SOC_CHAIN_BLOCK` (연속 배차 배터리 마진 미달 → 충전 복귀 전환)
  - `E6_CONVEYOR_ENTRY_FLICKER` (컨베이어 입구 센서 채터링 시 래치 유지)
  - `E7_WAIT_CLEAR_AGING_DEADLOCK` (`WAIT_CLEAR` 15초 에이징 / 30초 교착 복구)
  - `E8_CAMERA_POSE_DRIFT` (고정 카메라 기준 마커 `>=1.5cm / 2.0°` 드리프트 차단)
  - `E9_HIL_INTERVENTION_MASK` (원격 텔레옵 개입 `is_human_intervention` 프레임 마스킹)
  - `E10_ARUCO_BLIND_LOW_LIGHT` (근접 사각지대 `<20~25cm` `odom` 전환 및 저조도 마커 소실 복귀)
  - `E11_WIFI_JITTER_DELAY` (관제 Wi-Fi 지터·지연 시 안전 하트비트 분리 보호 검증)
  - `E12_ADJACENT_BAY_ARM_MOTION` (팔 동작 중 인접 베이 AMR 진입 시도 → Workspace Lock 스테이징 대기 차단)
