# PRJ-ROS2 핵심 의사결정 기록 (ADR — Architecture Decision Records)

---

## ADR-001: OMX 물리 배치, AMR 트레이 오프셋 및 대상 물품 규격 (Gate 0 기하 보정)
- **결정일**: 2026-12-07 (Gate 0 SAT 기하 검증 보정 승인)
- **상태**: 확정
- **결정**:
  - **보정 배경**: Waffle 차체(`28.1cm × 30.6cm`) 2대가 반경 `26~28cm, ±35~40°`에 동시 도킹할 경우 트레이 오프셋 부재 시 차체가 `6.7~9.3cm` 충돌하며, 전방 `+8cm` 오프셋만 적용해도 최악 도킹 오차(`±1.5cm, ±3°`)에서 `-0.77~-3.11cm` 간섭이 발생함을 확인함.
  - **AMR 상부 트레이 TF 공식 규격화**: `tb3_i/base_footprint → tb3_i/tray_center_frame` 정적 오프셋을 전방 **`+0.08 m`**(`dx=+0.08m, dy=0.0m, dz=+0.22m`)로 확정.
  - **존별 물리 배치 확정**:
    - **픽업 (`픽업A` ID:11, `픽업B` ID:12)**: 15~20cm 단상(공칭 `z=+0.18m`) 위 고정 OMX 기준, **AMR 트레이 중심(`tray_center_frame`, `tray_offset=+0.08m`) 반경 `26~28cm`(공칭 `27cm`)** 유지 + **부채꼴 반각을 `±50°~55°`(공칭 `±52.5°`)**로 확대 확정 (`omx_kinematics` OBB/SAT 실측 기준 공칭 차체 간격 **`+10.9 ~ +18.4 cm`**, 최악 도킹 오차 `±1.5cm, ±3°` 하 최소 간격 **`+8.74 ~ +16.3 cm`** 무충돌 여유 확보, OMX 4-DOF IK 100% 도달 및 `joint1` 한계 여유 `17~22°` 확보).
    - **패킹 (`패킹A` ID:21)**: ACT 단일 고정 시점용 단일 슬롯 + 별도 대기 셀 분리.
    - **충전 (`충전1~3` ID:01~03)**: 1열 3슬롯(슬롯 중심 간격 `≥50cm`).
  - **OMX 공식 홈 자세 (`SAFE_POSE`)**: `(0.0, -1.05, 0.35, 0.70) rad` (전 관절 오차 `±0.03 rad` 이내 AND `ExecuteSkill` `IDLE`).
  - **대상 물품**: **직경 45~50mm 원통형 오브젝트(회전 불변) 또는 ≤40mm 경량 큐브 + 고마찰 패드(≤250g)**, 손목 카메라 **≤30g**, 무광 단색 배경.

## ADR-002: 3-평면 아키텍처 분리 및 ISO 13850 안전 원칙 (Reset ≠ Restart & Fail-Closed)
- **결정일**: 2026-12-07 (Gate 0 안전·학습 스키마 보정 승인)
- **상태**: 확정
- **결정**:
  - **안전 평면(10Hz+, 500ms Watchdog, E-Stop 래치, Fail-Closed 부팅)** / **관제 평면(1~5Hz 경량)** / **학습 평면(로컬 20Hz MCAP→LeRobot, `/omx_pack/action` `ArmActionTarget` 포함)**을 물리적으로 분리.
  - **ISO 13850 Reset ≠ Restart (운전 재개 분리)**: E-Stop 해제(`ResetEStop` / WS `reset_estop`)는 비상정지 래치만 해제하고 시스템은 **`resume_required=True`(재개 대기 Hold)** 상태를 유지한다. 별도의 명시적 운전 재개 명령(`ResumeOperation` / WS `resume_operation`) 및 상태 재동기화(`RECOVERING`)가 완료되기 전에는 AMR·로봇팔·컨베이어가 자동 기동하지 않는다.
  - **Fail-Closed 부팅 원칙**: 초기 기동 시 4개 필수 안전 노드(`fms`, `conveyor`, `omx_pick`, `omx_pack`)의 하트비트가 모두 실수신되기 전에는 전 장비 기동을 차단한다.
  - **컨베이어 & 학습 데이터 무결성**: 컨베이어는 입구 센서 래치→출구/타임아웃(6초) 정지. 학습 평면 Sanity Check는 `END` 이벤트 중 `success == True` 에피소드만 기본 승격(`success == False` 및 `ABORT` 반려 기록)하며, 고정 카메라 기준 마커(ID:90) 드리프트 `평행이동 >= 1.5 cm (0.015 m)` 또는 `회전 >= 2.0°` 감지 시 실행 전 차단·경보한다.

## ADR-003: 실시간 3D 웹 관제 사이트 & 자체 실패/엣지 케이스 18종(`M1~M6` + `E1~E12`) 시뮬레이션
- **결정일**: 2026-12-07 (Gate 0 시나리오 코드 동기화 확정)
- **상태**: 확정 (사용자 지시)
- **결정**:
  - 2D 프리뷰에서 확장해 **Three.js / WebGL 기반 실시간 3D 웹 관제 사이트**를 공식 산출물로 포함.
  - 3D 관제 UI 및 자동 테스트 러너에서 코드·대시보드와 1:1 일치하는 **필수 장애 주입 6종(`M1~M6`) + 확정 자체 엣지 케이스 12종(`E1~E12`), 총 18종**을 직접 주입·검증하도록 구축:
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

## ADR-004: 하네스 거버넌스 — 주 AG + 서브 CL 및 총괄비서 단일 허브
- **결정일**: 2026-12-07
- **상태**: 확정 (사용자 지시)
- **결정**:
  - 전 단계(0~3단계) **주 개발 `[AG] 프로그래머`**, **서브 개발 `[CL] 프로그래머봇`**(디렉터리 소유권 물리 분리).
  - 모든 관리·진행상황 보고·질의 취합·사용자 보고 및 Obsidian 데일리 회고(매일 06:00 KST)는 **`[AG] 총괄비서`** 단일 허브로 일원화.
  - 크리티컬 이슈 발생 시 즉시 **Hard Stop(전체 중단) → 사용자 알림 후 대기**.

## ADR-005: 개발 OS / ROS 2 단일안 및 로컬 환경 실측 결과
- **결정일**: 2026-12-07
- **상태**: 잠정 확정 (**Ubuntu 22.04 LTS (WSL2) + ROS 2 Humble + Gazebo Harmonic**)
- **로컬 환경 실측 결과**:
  - Windows 호스트: `Python 3.12` 설치됨 (`node`/`docker` 미설치)
  - WSL2: `Ubuntu-22.04` 및 `/usr/bin/python3` 설치됨, `/opt/ros` 미설치(`NO_ROS`)
- **개발 전략 및 0단계 단계적 완료 게이트 (`PLAN.md` §6.1 정합화, 무단 설치 금지 준수)**:
  1. **0단계 코어 동결 (즉시 구축·검증)**: 추가 전역 설치 없이 즉시 실행 가능한 **`prj_ros2_interfaces` IDL·Python 미러 동결, 4-DOF IK + Waffle 2대 동시 도킹 무충돌 기하 검증(`omx_kinematics` OBB/SAT 실측 최악 도킹 오차 하 `+8.74 ~ +16.3 cm`, 공칭 `+10.9 ~ +18.4 cm` 여유), Fail-Closed 부팅 및 ISO 13850(`Reset ≠ Restart`) 안전 인터록 검증, 로컬 IPC 지연 벤치마크, 20Hz MCAP→LeRobot(`ArmActionTarget`) 스키마·Sanity Check(`END & success==True` 승격)**를 완료해 0단계 스키마·기구학·안전 불변식을 동결하고, **0~2단계 Python FMS·실시간 3D 웹 관제·18종(`M1~M6` + `E1~E12`) 장애/엣지 검증 자율 개발을 블로킹 없이 선행**한다.
  2. **ROS 2 / 실기 하드웨어 빌드 게이트 (`ADR-005`)**: WSL2 `Ubuntu-22.04`에 ROS 2 Humble + Gazebo Harmonic 시스템 설치에 대한 **사용자 승인(Hard Stop 해제) 직후** `colcon build` 컴파일 및 실기 OMX `joint_states.effort`·단상 파지 실측을 수행한다.


## ADR-006: 3단계 착수 및 Git 자동화·시뮬레이션 우선 승인 (2026-12-08 Hard Stop 해제)
- **결정일**: 2026-12-08
- **상태**: 확정 (사용자 명시 승인)
- **결정**:
  1. **Git 커밋/푸시 및 자동화 승인**: 0~2단계 산출물을 `SuYang/setup-git-repository`에 커밋·푸시하며, 이후 **3시간마다 자동 커밋·푸시** 및 **매일 23:00 KST `SuYang/setup-git-repository` → `master` PR 생성 및 머지 업로드**를 자동화한다.
  2. **3단계 Python 가상환경(`.venv`) 설치 승인**: 로컬 `.venv`에 `mujoco`, `lerobot`(또는 호환 ACT 의존성), `pyarrow`/영상 코덱 설치를 승인한다.
  3. **WSL2 ROS 2 + Gazebo 보류**: 3단계 `Python + MuJoCo`를 먼저 완성하며, WSL2 ROS 2 Humble + Gazebo Harmonic 설치는 이후 단계로 이연한다.
  4. **시뮬레이션 전용 검증 우선 (실기 1월 이후)**: 실제 OMX/Waffle 하드웨어 연결 테스트는 1월 이후 예정이므로, 그전까지는 **MuJoCo 접촉 물리 DR + Sim-to-Sim(가상 실기 노이즈/마찰 열화 전이) + ACT 20Hz 핫스왑 KPI 비교 + 3D 웹 관제 30초 데모** 완성을 3단계 공식 목표로 확정한다.
