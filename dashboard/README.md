# 3D 물류 관제 대시보드 (3단계 v3)

## 3단계 v3: Physical AI (ACT) 와 30초 데모

ACT 추론 서버(격리 `.venv`, PyTorch)를 먼저 띄우고, 게이트웨이에 `--act-server` 로 연결한다.

```powershell
# 터미널 1: PyTorch ACT 추론 서버 (127.0.0.1:18765)
.\.venv\Scripts\python.exe -m ai_pipeline.act_inference_server
# 터미널 2: FMS 게이트웨이
$env:PYTHONPATH = "ros2_ws/src"; python -m fms_core.ws_gateway --multifleet --act-server 127.0.0.1:18765
```

`http://127.0.0.1:8080/` 에서 헤더의 **▶ 30초 포트폴리오 데모** 를 누르면 3대 배차 → ACT 비정형 패킹 →
HIL·안전 가드 순서로 30초 동안 진행하고, 상단 배너에 단계와 진행률을 표시한다.

- **Physical AI 패널**: `RULE`/`TELEOP(HIL)`/`ACT` 전환(팔이 바쁘면 점선 = 전환 대기), 도메인 선택,
  HIL 원격 개입 토글, 추론 지연/35ms 게이지, 청크 진행, Temporal Ensembling, 100Hz 안전 클램프·위반,
  트레이 비정형 오차, Sim-to-Sim 공식 비교군 9종(미보정 Rule·재보정 Rule 동등 병기, 저데이터 Scratch vs DR+Fine-tune 포함)
  비정형(B+C) 성공률 막대. ACT 의 Rule 대비 우위는 타깃 도메인 수동 재보정 없이 투입되는 조건(ACT DR Zero-shot vs
  미보정 Rule)으로 한정해 표기한다.
- **3D 화면**: ACT/TELEOP 모드에서 앞으로 실행할 청크의 TCP 점열을 하늘색 궤적으로, HIL 개입 중에는
  `omx_pack` 주위에 주황·자홍 링을 그린다.
- 성공률 막대는 서버 `kpi_comparison` 을 우선하고, 없으면 `js/kpi_data.js`
  (`python -m ai_pipeline.eval_kpi_benchmark` 가 생성, 직접 고치지 않는다)를 쓴다. 수치는 모두 MuJoCo 가상 실기 측정이다.
- ACT 서버가 없으면 패널에 `ACT 서버 미연결` 로 표시하고 지연값은 비운다. 오프라인 프리뷰의 ACT 화면은 모의이며
  신경망을 쓰지 않는다.
- `act_telemetry` 가 없는 서버에서도 나머지 화면은 그대로 동작한다.


## 실행

LIVE 연동은 FMS 게이트웨이를 띄우고 `http://127.0.0.1:8080/` 로 접속한다. 설치는 필요 없다.

```powershell
$env:PYTHONPATH = "ros2_ws/src"; python -m fms_core.ws_gateway --multifleet   # 3대 운용, HTTP 8080 + WS 8765
```

### 게이트웨이 CLI 옵션

| 옵션 | 기본값 | 의미 |
|---|---|---|
| `--host` | `127.0.0.1` | HTTP/WebSocket 바인드 주소 (인증 기능이 없으므로 기본 루프백 유지 권장) |
| `--http-port` | `8080` | 대시보드 정적 서버 포트. `0` 이면 빈 포트를 골라 시작 로그에 출력 |
| `--ws-port` | `8765` | WebSocket 포트. **바꾸면 페이지는 자동으로 따라가지 않으므로** `?ws=` 를 붙인다 |
| `--auto-orders` | 꺼짐 | 대기 주문이 2건 아래로 내려가면 자동 발주 (데모용) |
| `--multifleet` | 꺼짐 | `tb3_1~3` 3대 WHCA\* 멀티플릿 운용. 없으면 1대만 움직인다 |
| `--pack-mode` | `RULE` | 초기 `omx_pack` 스킬 모드 (`RULE`, `TELEOP`, `ACT`) |
| `--sim-domain` | `clean_sim` | 초기 패킹 시뮬레이션 도메인 (`clean_sim`, `degraded_real_sim`) |
| `--packing-eval-mode` | `fms_scenario` | 패킹 성패 평가 소스 (`fms_scenario`, `mujoco_physics`, `auto`) |
| `--act-server` | 없음 (`None`) | 로컬 TCP ACT 추론 서버 주소 `HOST:PORT` (예: `127.0.0.1:18765`) |
| `--allow-null-origin` | 꺼짐 | `Origin: null`·`file://` WebSocket 허용 (로컬 `file://` 시험 때만) |

```powershell
python -m fms_core.ws_gateway --multifleet --http-port 9090 --ws-port 9765 --auto-orders
# 접속: http://127.0.0.1:9090/?ws=ws://127.0.0.1:9765/ws
```

### Origin 보안 정책

게이트웨이는 `Origin` 헤더가 루프백(`127.0.0.1`·`localhost`·`::1`)의 `http(s)` 가 아니면 WebSocket 핸드셰이크를
**`403 Forbidden`** 으로 거부한다. 외부 웹페이지가 브라우저를 통해 명령 소켓(E-Stop 해제 포함)을 여는 것을 막는다.
`null`·`file://` 도 기본 거부이며 `--allow-null-origin` 은 sandbox iframe 도 통과시키므로 상시 사용하지 않는다.
`Origin` 이 없는 비브라우저 클라이언트(테스트 러너 등)는 허용한다. 인증 기능은 없으므로 루프백 밖에 노출하지 않는다.

## 2단계 v2 기능

- **예약 경로**: `planned_paths` 의 로봇별 남은 경로를 로봇 색 리본과 목표 마커로 바닥에 그린다
  (`tb3_1` 하늘색, `tb3_2` 주황, `tb3_3` 보라).
- **ArUco 도킹 빔**: `DOCKING`/`UNDOCKING` 로봇과 베이 마커 보드 사이. 베이 정지점까지 22cm 초과 구간은
  녹색(비주얼 서보잉), 22cm 이하는 청색(odom 직진).
- **베이 예약·출차 대기**: `bay_reservations`(`PICK_A`, `PICK_B`, `WAIT_PACK`, `PACK_A`, `CHG_1..3`)는 로봇 색 링과
  `예약 tb3_N` 배지, `WAIT_CLEAR` 로봇은 머리 위 경고.
- **KPI 스코어보드**: `fleet_kpis` 의 완료/실패, 처리량, 연속 배차, OBB 충돌·최소 간격, 데드락, 최대 도킹 오차, MTTR.
  서버가 주지 않은 값은 `-` 로 두며, 충돌·데드락·도킹 허용치를 넘으면 카드가 붉어진다.
- **발주**: 색상(자동/지정)과 패킹 모드(`RULE` 기본, `ACT` 는 Physical AI)를 골라 `주문 추가` 또는
  `연속 발주 (×5 멀티플릿)`.
- **장애 제어판**: 활성 장애는 서버 `active_faults` 에 맞춰 강조·배지 표시하고, 다시 누르면 해제한다. 서버 반영
  전(최대 1.5초)에는 같은 버튼의 중복 전송을 막는다. `conveyor:timeout` 은 M4 로 표시한다.

위 세 필드가 없는 서버(1단계 스키마)에서도 나머지 화면은 그대로 동작한다.

`index.html` 을 파일로 직접 열면 오프라인 프리뷰만 쓴다(`?ws=off` 권장). 게이트웨이는 기본적으로
`null`·`file://` Origin 의 WebSocket 을 거부한다.

| 쿼리 | 의미 |
|---|---|
| `?renderer=2d` | Canvas 2.5D 폴백 강제 |
| `?ws=off` | 게이트웨이 접속 시도 안 함 (콘솔의 접속 실패 로그 제거) |
| `?ws=ws://호스트:포트/ws` | 게이트웨이 주소 변경 |

Three.js 는 `cdn.jsdelivr.net` 의 `three@0.160.0` 을 쓴다. 인터넷이 없거나 WebGL 을 못 만들면
자동으로 2.5D 화면이 된다.

## 구성

| 파일 | 역할 |
|---|---|
| `js/telemetry_ws.js` | `docs/INTERFACES.md` §5 (schema_version 1.1) 메시지 스키마·검증·재접속 |
| `js/fault_panel.js` | FaultCode 18종 버튼 (필수 M1~M6, 자체 엣지 E1~E12) |
| `js/live_model.js` | 팔 상태 정규화·폴백, 컨베이어 박스 보간, 장애 문구 |
| `js/act_panel.js` | Physical AI 패널, 30초 데모 배너, 프리뷰 모의 `act_telemetry` |
| `js/kpi_data.js` | 벤치마크가 생성하는 KPI 값 |
| `js/warehouse3d.js` | 동결 치수(`GEOMETRY`)·정준 좌표(`CELLS`), Three.js 렌더러, 2.5D 폴백 |
| `js/app.js` | 프리뷰 시뮬레이션, HUD, 라이브 반영 |

## 모드

- **재연결 대기 (오프라인 프리뷰)**: 게이트웨이에 붙기 전. 1초부터 최대 5초 간격으로 재접속한다. 로봇 3대·팔 2대·컨베이어·셀 Lock 을 브라우저 안에서
  모의한다. 장애 버튼의 반응도 모의이며 **실제 FMS·안전 인터록의 검증이 아니다.**
- **LIVE 연결됨**: 수신한 `telemetry_tick`/`safety_state` 만 그린다. 첫 프레임 전에는 `미수신(대기)`.
  활성 상태인 장애 버튼을 다시 누르면 `inject_fault` 를 `clear: true` 로 보내 해제한다.
- **재연결 대기 (연결 끊김)**: LIVE 였다가 끊기면 마지막 화면을 유지하고 재접속한다. 가짜 프리뷰로 돌아가지 않는다.

## LIVE 표시 규칙

- `arms.omx_pick` / `arms.omx_pack` 은 `joint_positions, gripper_width_m, safe_pose_verified, skill_idle, active_mode`
  (INTERFACES §5.2) 와 축약형 `q, gripper_m, safe_pose, busy, mode` 를 모두 받는다. 없으면 로봇·주문 상태로 추정하고
  표에 `추정` 이라고 표시한다. E-Stop·Hold·끊김 중에는 추정 자세를 멈춘다.
- 컨베이어 박스는 `running_elapsed_sec / 1.8s`(FMSSimulator 이송 시간) 위치이며 프레임 사이는 최대 0.4초까지만 보간한다.
- `active_faults`·`wait_clear_blocks` 원소는 문자열(`FaultCode`, `watchdog:fms`)과 객체를 모두 표시한다.

## 비상정지 3단계 (ISO 13850 Reset ≠ Restart)

1. **E-Stop 발동** → `trigger_estop`
2. **명시적 Reset 확인** → `reset_estop` (작업자 ID + 안전 확인). 해제 후에도 `resume_required` 로 정지 유지
3. **운전 재개** → `resume_operation`

세 명령의 `operator_id` 는 작업자 ID 입력칸 값(기본 `op_console_1`)이다. 칸이 비어도 E-Stop 은 기본값으로 나간다.

## 추가 엣지 시나리오 (프리뷰 동작)

- `E10` 저조도로 ArUco 를 3초 잃었다가 다시 찾고, 베이까지 22cm 미만이면 odom 직진으로 전환
- `E11` 5초 동안 500ms 이내 지터(주행 유지), 이어서 800ms 공백(ESTOP_LATCHED)
- `E12` `omx_pick` 동작 중 다음 로봇은 `STAGE_PICK_*` 에서 대기, 팔이 SAFE_POSE 로 돌아오면 진입

프리뷰의 E-Stop 은 `ESTOP_LATCHED` → Reset `RECOVERING`(정지 유지) → Resume 후 직전 작업으로 돌아간다.
도킹 중이던 로봇은 `NAV_TO_BAY` → `DOCKING` 재확인, 출차 중이던 로봇은 `WAIT_CLEAR` 를 다시 거친다.

화면 버튼은 소프트웨어 정지이며 물리 E-Stop 을 대신하지 않는다.

## 배치 (INTERFACES §1)

- Waffle L 0.281 × W 0.306 m, 트레이 중심은 base_footprint 전방 +0.08 m
- 픽업 2슬롯: 트레이 반경 0.27 m, 차체 중심 반경 0.35 m, ±52.5° (두 차체 간격 약 15 cm)
- OMX `SAFE_POSE` = `[0.0, -1.05, 0.35, 0.70]` rad
- OMX 원점: `omx_pick` (1.60, 2.75), `omx_pack` (4.00, 0.80). 정준 셀 쌍은 모두 0.55 m 이상 떨어진다.
- 프리뷰는 일방통행 순환로를 쓴다(`CORR_1_1` 미사용). 프리뷰의 경로 리본·KPI 는 모의값이며 실제 WHCA\* 계획이 아니다.
- 마커 그림은 장식 패턴이며 실제 `DICT_4X4_50` 비트열이 아니다.
