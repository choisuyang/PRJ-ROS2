# PRJ-ROS2 단계별 통과 게이트 & 승인 로그 (STAGE GATES)

> `[AG] 총괄비서`가 관리하는 공식 마일스톤 현황판입니다. 각 단계는 Gate 2(교차 검수) → Gate 3(`[AG] 개발총괄봇`) → Gate 4(`[CL] 문서관리봇`) 전원 PASS 후 완료 처리합니다.

---

## 0단계: 환경 · 물리 · 스키마 동결 (코어 스키마·기구학·안전 불변식 동결)
- **상태**: `완료 (2026-12-07 — Gate 2 · Gate 3 · Gate 4 전원 PASS, 코어 동결 완료)`
- **담당**: 주 `[AG] 프로그래머` / 서브 `[CL] 프로그래머봇`
- [x] 로컬 환경 확인 및 OS/ROS 2 단일안 확정 (`Ubuntu 22.04 WSL2 + ROS 2 Humble` 기준 확인, `docs/DECISIONS.md` ADR-005 기록)
- [x] `prj_ros2_interfaces` 패키지 스캐폴딩 및 메시지/액션/서비스 스키마 동결 (`docs/INTERFACES.md` v1.1+, 14종 IDL ↔ Python 미러 1:1 검증 완료)
- [x] TF 트리(`frame_prefix`, `tray_center_frame` `+0.08m`) · DDS(`ROS_DOMAIN_ID=42`) · 3-평면 토픽 네이밍 및 정준 `cell_id` 좌표 확정
- [x] OMX 4-DOF IK(부채꼴 2슬롯 반경 26~28cm, `±50~55°`/공칭 `±52.5°` 42/42 100% + Waffle 2대 OBB/SAT 최악 횡·각도 공차 `+8.74~+16.3cm`, 반경 복합 최악 `+6.44cm` 무충돌 / 단일 패킹 슬롯 `±4cm·±15°` 52/52 100%) 기구학 검증 스크립트 통과
- [x] 로컬 TCP IPC 브리지 지연 벤치마크(20Hz `p99=0.332ms`, 100Hz `p99=0.241ms`) 및 20Hz MCAP→LeRobot 스키마·Sanity Check(`END+success=True` 승격, 드리프트 `>=1.5cm/2.0°` 차단) 통과 (`unittest 67/67 PASS`)
- [x] Gate 2 (`[CL] 검증봇` `[VERDICT: PASS]` + `[AG] 비평가` `[VERDICT: PASS]`) PASS
- [x] Gate 3 (`[AG] 개발총괄봇` `[VERDICT: PASS]`) PASS
- [x] Gate 4 (`[CL] 문서관리봇` `[VERDICT: PASS]`) PASS
- *(ADR-005 별도 승인 게이트)* `[ ]` WSL2 ROS 2 Humble + Gazebo Harmonic 설치 사용자 승인 후 `colcon build` 컴파일 및 실기 OMX `joint_states.effort`·단상 파지 실측 (0~2단계 Python FMS·3D 웹 관제·장애/엣지 자동 검증 자율 개발은 블로킹 없이 선행)

## 1단계: MVP 단일 루프 + 3D 관제 프로토타입 + 데이터 개통
- **상태**: `완료 (2026-12-07 — Gate 2 · Gate 3 · Gate 4 전원 PASS, ADR-005 Python 폐루프 시뮬 기준)`
- [x] `fms_core` (`OrderState` / `RobotState` 분리) + 단일 로봇 `tb3_1` + `omx_pick`(IK) + `omx_pack`(Rule) + 컨베이어 래치 이중 인터록 구현 (전 단계 E-Stop·Hold 재래치 연속 후진 복구 완료)
- [x] **3D 웹 관제 사이트 v1** (Three.js/WebGL 실시간 3D 뷰어 + HTTP `is_relative_to`/RFC 6455 WebSocket 실시간 텔레메트리 게이트웨이 + 헤드리스 브라우저 CDP 검증, JS 오류 0건) 구동 확인
- [x] 로컬 20Hz MCAP(`episode_event`) → LeRobot 변환기 & Sanity Check(파이프라인 합성 타임스탬프 기준 스큐 `0.0001ms <= 25ms`, 드롭 `0% <= 1%`, 수식 모델 `effort` 유효, 더미 JPEG 매직 바이트·그리퍼 범위 유효, `order_id`↔`episode_id` 1:1 매칭, 716프레임) `10/10` 100% 통과
- [x] 단일 주문 E2E **10회 연속 성공** (`10/10 COMPLETED`, 충돌 0건, 불법 전이 0건, `stage1_e2e_report.json` 시뮬 폐루프 잔류 도킹 오차 `횡방향 0.291cm / 직선 1.261cm / 각도 2.278°`, 전체 단위·통합 스위트 `116/116 PASS`)
- [x] Gate 2 (`[CL] 검증봇` `[VERDICT: PASS]` + `[AG] 비평가` `[VERDICT: PASS]`) → Gate 3 (`[AG] 개발총괄봇` `[VERDICT: PASS]`) → Gate 4 (`[CL] 문서관리봇` `[VERDICT: PASS]`) PASS (`[AG] 하네스엔지니어` 0→1 전환 감사 `[HARNESS_AUDIT: PASS]` 완료)

## 2단계: 멀티플릿(3대) + 무충돌 WHCA* + ArUco + 3D 관제 실패/엣지 케이스 검증
- **상태**: `완료 (2026-12-08 — Gate 2 3자 · Gate 3 · Gate 4 전원 PASS, ADR-005 Python 3대 멀티플릿 폐루프 시뮬 기준)`
- [x] `tb3_1~3` 3대 + WHCA\* 계획 + 실측 셀 Lock(`FollowPath`, 우회 금지 Wait) + `twist_mux` + ArUco 2구간 도킹/역방향 보정 후진 + `WAIT_CLEAR` 3중 인터록 구현 (`whca_planner.py`, 비대칭 전순서 우선순위 교행·Traffic Arbiter·베이 물리 점유-예약 불변식, 연속 `yaw` 제어, 연속 배차 17회·`WAIT_PACK`·물리 동시 도킹 더블 버퍼링 159틱 작동)
- [x] **3D 웹 관제 사이트 v2**: 3대 로봇·OMX 2대·컨베이어·ArUco 마커·WHCA\* 예약 경로 리본·2구간 도킹 가이드 빔·실시간 플릿 KPI/MTTR 스코어보드 + **18종 실패/엣지 케이스 주입·해제 제어판** 완성 (누적 단위·통합·브라우저·적대적 회귀 스위트 `161/161 PASS`)
- [x] 연속 주문 20회 E2E 성공률 **≥90%** (`stage2_fleet_report.json`: `20/20 = 100%`, `3.726 orders/min`), 2D OBB/SAT 충돌 **0건**(`최소 차체 간격 13.79cm`), 데드락(30초+) **0건**, 도킹 오차 **≤±1.5cm / ±3°** (`최대 직선 1.417cm / 각도 2.531°`, MCAP Sanity `20/20` 1,410프레임 승격)
- [x] **필수 장애 주입 6종(`M1~M6`) + 자체 엣지 케이스 12종(`E1~E12`, 총 18종)** 자동화 검증 전원 PASS (`18/18 PASS`, 실측 MTTR 계측 및 ISO 13850 E-Stop 래치·Reset≠Restart 포함)
- [x] Gate 2 (`[CL] 검증봇` `[VERDICT: PASS]` + `[AG] 비평가` `[VERDICT: PASS]` + `[AG] 기획봇` `[VERDICT: PASS]`) → Gate 3 (`[AG] 개발총괄봇` `[VERDICT: PASS]`) → Gate 4 (`[CL] 문서관리봇` `[VERDICT: PASS]`) PASS (`[AG] 하네스엔지니어` 1→2 전환 감사 `[HARNESS_AUDIT: PASS]` 완료)

## 3단계: 패킹 AI(LeRobot ACT) & Sim-to-Sim(ADR-006 가상 실기 열화 전이) + 정량 KPI · 30초 데모
- **상태**: `진행중 (2026-12-08 ADR-006 Hard Stop 해제 승인 — 로컬 .venv Python + MuJoCo + ACT 시뮬레이션 우선 착수; 실기·WSL2 ROS 2/Gazebo는 1월 이후 별도 게이트)`
- [x] 로컬 IPC / 비동기 ACT 추론 요청·응답 스키마 `docs/INTERFACES.md` §6 동결 및 Gate 0(`[AG] 기획봇` `PLAN.md` v2.3 `ADR-006` 정합화 `[VERDICT: PASS]`) 승인
- [ ] 로컬 `.venv` 격리 구축 및 MuJoCo 접촉 물리·합성 데이터 + DR 사전학습 파이프라인 구축 (`ai_pipeline/`, Parquet+MP4 확장)
- [x] `omx_pack` `ExecuteSkill` `ACT` 플러그인 핫스왑(`RULE | TELEOP | ACT`) + 비동기 추론↔20Hz Temporal Ensembling 실행기 + 저수준 100Hz 안전 보간 래퍼(위반 0건) + DAgger-lite HIL 개입 통합 *(주 개발 `[AG] 프로그래머` 완료 — 실 PyTorch ACT 서버 통합 검증 대기)*
- [ ] 비정형 오차(`±1/±3/±4cm`, `±15°`) 구간별 **비전 보정 Rule(IK) vs ACT** 공정 비교 (목표: 비정형 구간 ACT **≥85%**, 각 구간 ≥30회 시행, 추론 지연 **≤35ms**)
- [ ] Sim-to-Sim 3단계 전이 비교(가상 실기 `degraded_real_sim` Scratch vs `clean_sim` Zero-shot vs MuJoCo DR+파인튜닝 + DAgger-lite) 및 열화·실패 모드 솔직 기록 `docs/experiments/KPI_LOG.md` 완성
- [ ] 3D 웹 관제 사이트 v3(실시간 ACT 추론 지연·청크 궤적·KPI 비교 오버레이 + 원클릭 30초 포트폴리오 데모) 완성
- [ ] Gate 2(3자 병렬) → Gate 3 → Gate 4 → 하네스 감사 → Gate 5 (`[AG] 총괄비서` 최종 완료 보고)

---

## 단계별 Gate 승인 로그
| 날짜 | 단계 / 작업 | 커밋/브랜치 | Gate 2 (`[CL] 검증봇` / `[AG] 비평가`) | Gate 3 (`[AG] 개발총괄봇`) | Gate 4 (`[CL] 문서관리봇`) | 비고 |
|---|---|---|---|---|---|---|
| 2026-12-07 | 사전 기획 & 하네스 구축 | `SuYang/setup-git-repository` | `PLAN.md` v2.0 교차 검토 완료 | 해당없음 | 해당없음 | v2.1~2.2 3D관제·하네스 반영 완료 |
| 2026-12-07 | 0단계 코어 동결 (`INTERFACES.md`, 14 IDL, 4-DOF IK/SAT, ISO 13850, 3D UI 초안, 67 tests) | `SuYang/setup-git-repository` (`9fd3fb8`) | PASS / PASS | PASS | PASS | 전 게이트 P1 0건 완료 (`ADR-005` ROS2/실기 빌드는 별도 게이트) |
| 2026-12-07 | 1단계 MVP 단일 루프 + 실시간 3D 관제 v1 + 20Hz MCAP 10회 연속 개통 (`116/116 tests`) | `SuYang/setup-git-repository` (`9fd3fb8`) | PASS / PASS | PASS | PASS | `10/10 E2E`, `10/10 Sanity`, WebGL LIVE 검증 완료 (`ADR-005` Python 시뮬) |
| 2026-12-08 | 2단계 3대 멀티플릿 WHCA* + 실시간 3D 관제 v2 + 연속 20회 E2E + 18종 장애·엣지 검증 (`161/161 tests`) | `SuYang/setup-git-repository` (`9fd3fb8`) | PASS / PASS (+기획봇 PASS) | PASS | PASS | `20/20 E2E(3.726/min)`, OBB 충돌 0(`13.79cm`), 데드락 0, `18/18` 장애 PASS |

## P2 백로그
- **[3단계 패킹 AI(LeRobot ACT) · Sim-to-Real · ADR-005 ROS 2/실기 게이트 반영]**
  1. `ai_pipeline/` & `fms_simulator.py`: MuJoCo 접촉 물리·합성 데이터 DR 사전학습 + 비동기 GPU 추론↔20Hz ACT Action Chunk/Temporal Ensembling 실행기 핫스왑(`SkillMode.ACT`) 및 비정형 오차(`±1/±3/±4cm, ±15°`) Rule(IK) vs ACT 공정 비교 KPI(`docs/experiments/KPI_LOG.md`) 구축
  2. `fms_simulator.py` / `whca_planner.py` / `ws_gateway.py` 경미 개선: WHCA* 계획 요청에 복합 순위 튜플 `(tier, order_seq, robot_id)` 전달, `SafetyLatchController._cell_locks`와 `GridLockManager` 단일 락 테이블 통합, 도킹 1회 재시도 후 허용치 초과 시 `FAULT`/알림 전환, `ws_gateway.py` `--help` 및 `--host` README 문구 동기화, 초기 미측정 `last_mttr_sec`/`min_inter_robot_clearance_m` 표시 정교화
  3. `ADR-005` ROS 2 Humble / Gazebo Harmonic / 실기 게이트(사용자 설치 승인 후): `prj_ros2_interfaces_py` CMake 설치 등록 및 `colcon build`, 640×480 RGB 2스트림 Shared Memory 링버퍼 IPC, 실기/Gazebo 실제 카메라·센서 기반 스큐/드롭/`effort` 실측 및 Waffle 바퀴축-차체 중심 TF 보정, `pyarrow`/코덱 설치 시 Parquet+MP4 출력 확장
