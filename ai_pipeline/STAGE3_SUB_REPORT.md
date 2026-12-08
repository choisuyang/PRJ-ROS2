# 3단계 Gate 1 서브 개발 완료 보고 (2026-12-08)

> **이 보고서는 Gate 0 보정(`ADR-007`) 이전 측정의 기록이다.** 아래 KPI 표는 중첩 버킷(`[-h, +h]^2` 전체 상자)과
> 합산 지연 판정으로 잰 옛 값이며 공식 수치가 아니다. 공식 수치는 비중첩 3구간 버킷·9종 비교군(미보정 Rule 과
> 재보정 Rule 동등 병기)·런 단독 p99 판정으로 다시 잰 `docs/experiments/KPI_LOG.md` 를 본다.

## 파일

- 신규 `ai_pipeline/`: `mujoco_omx_pack_env.py`, `scripted_policies.py`, `act_model.py`, `collect_demos.py`,
  `dataset_pipeline.py`, `train_act.py`, `act_inference_server.py`, `eval_kpi_benchmark.py`,
  `kpi_benchmark_report.json`, `kpi_analysis_notes.md`, 이 보고서. 체크포인트·데이터(`checkpoints/*.pt`, `outputs/`)는 gitignore.
- 확장 `tools/mcap_to_lerobot.py` (Parquet + MP4). `tools/sanity_check.py` 는 수정하지 않았다.
- 대시보드: `js/act_panel.js`, `js/kpi_data.js`(생성물), `index.html`, `css/style.css`, `js/app.js`, `js/warehouse3d.js`, `README.md`.
- `docs/experiments/KPI_LOG.md`, `tests/test_stage3_act_and_sim2sim.py`.

`.venv`: torch 2.6.0+cu124, mujoco 4.1.0, pyarrow 26.0.1, imageio 2.38.2, imageio-ffmpeg 0.8.2, numpy 2.0.2, Pillow 13.0.0.

## KPI (degraded_real_sim, 버킷당 N=50, 상세는 KPI_LOG.md)

| 정책 | ±1cm | ±3cm | ±4cm/±15° |
|---|---|---|---|
| Rule (IK) | 46% | 42% | 32% |
| ACT clean zero-shot | 0% | 2% | 2% |
| ACT target scratch (40) | 100% | 100% | 98% |
| ACT DR + finetune | 100% | 100% | 100% |
| ACT DR + finetune + DAgger (최종) | 100% | 100% | 100% |
| Rule 타깃 재보정 (재보정 Rule) | 100% | 100% | 100% |

지연(CPU, TCP 왕복, 3000회): p50 12.1 / p95 16.1 / p99 34.8 / max 202.5 ms. 35ms 초과 30회. safety_violations 0.

## 테스트

- `.venv`: `Ran 177 tests ... OK` (skip 0)
- 호스트 python: `Ran 177 tests ... OK (skipped=15)` — 건너뛴 것은 mujoco·pyarrow 가 필요한 3단계 항목

## 해석 제한

- 시뮬레이션 결과다. 파인튜닝·DAgger 의 추가 이득은 측정되지 않았고, 재보정한 Rule 도 100% 다.
- DAgger 에피소드는 평가 범위에서 개입이 생기지 않아 ±6.5cm/±25° 에서 수집했다.
- 지연 p99 는 예산에 거의 붙어 있고 최대값은 35ms 를 보장하지 않는다.

## 통합 시 주 개발 확인 필요 (`ros2_ws`·`docs`, 이번에 수정하지 않음)

1. `fms_simulator.py` 의 패킹 성공/실패는 각본이며 MuJoCo 물리 결과가 아니다.
2. ACT 에피소드를 90스텝에서 끊는다. 학습 궤적은 약 103스텝(놓기 약 81스텝)이다.
3. `_kpi_comparison_cache` 초기값이 하드코딩 값이다. 보고서 JSON 이 없으면 실측처럼 보인다.
4. `act_async_client.py` 는 서버 청크가 아직 없으면(에피소드 첫 틱 등) 폴백 궤적을 같은 앙상블 버퍼에 섞는다.
5. `docs/INTERFACES.md` §6.2 예시 `obs_vector` 와 폴백 생성기 기본값의 좌표계가 실제 FMS(트레이 +Y)와 다르다.

## 기타

작업 중 2026-12-08 14:07 에 이 브랜치에 `f3cf075` "auto-save" 커밋이 생겼다(이 워커가 만들지 않음).
그 이후 변경분은 커밋되지 않은 상태다.
