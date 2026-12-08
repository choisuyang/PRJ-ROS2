/* 3단계 v3: Physical AI(ACT 20Hz) 패널 + 30초 포트폴리오 데모.
 * telemetry_tick.act_telemetry 가 없는 서버에서는 '미수신' 으로 두고 나머지 화면은 그대로 동작한다.
 * KPI 는 서버 kpi_comparison, 없으면 eval_kpi_benchmark.py 가 만든 js/kpi_data.js 를 쓴다. */
(function () {
  "use strict";
  const PRJ = (window.PRJ = window.PRJ || {});

  const CHUNK_DEFAULT = 10;
  const BUDGET_DEFAULT_MS = 35.0;
  const DEMO_SEC = 30;
  const PHASES = {
    MULTI_FLEET_WHCA: "1/4 · 3대 WHCA* 멀티플릿 배차 + ArUco 도킹",
    ACT_20HZ_UNSTRUCTURED_PACK: "2/4 · ACT 20Hz 청크 + 100Hz 안전 래퍼로 비정형 패킹",
    HIL_AND_SAFETY_GUARD: "3/4 · HIL 개입 마스킹 + 안전 가드",
    PORTFOLIO_SUMMARY: "4/4 · 결과 요약",
    COMPLETED: "30초 데모 완료",
  };
  // PLAN §6.3.2 공식 비교군 9종 (비정형 B+C 성공률). 두 Rule 베이스라인은 같은 지위로 맨 위에 둔다.
  const KPI_ROWS = [
    ["unstructured_rule_success_rate", "미보정 Rule (공칭 고정)"],
    ["rule_recalibrated_success_rate", "재보정 Rule (오라클)"],
    ["zero_shot_success_rate", "ACT Clean Zero-shot"],
    ["dr_zero_shot_success_rate", "ACT DR Zero-shot (재보정 없음)"],
    ["scratch_low_success_rate", "ACT Scratch (저데이터 N)"],
    ["dr_finetune_low_success_rate", "ACT DR+FT (저데이터 N)"],
    ["scratch_success_rate", "ACT Scratch (40)"],
    ["dr_finetune_success_rate", "ACT DR+FT (40)"],
    ["unstructured_act_success_rate", "ACT DR+FT+DAgger (Final)"],
  ];
  const FINAL_KPI_KEY = "unstructured_act_success_rate";

  const $ = (id) => document.getElementById(id);
  const isNumber = (v) => typeof v === "number" && Number.isFinite(v);
  const text = (id, value) => { $(id).textContent = value; };
  const fixed = (v, digits, unit) => (isNumber(v) ? v.toFixed(digits) + (unit || "") : "-");

  /** 프리뷰 전용 모의 act_telemetry. 지연 같은 측정값은 만들지 않는다. */
  function createPreview(motion) {
    const state = { mode: "RULE", domain: "clean_sim", hil: false, demoAt: null, t: 0 };
    return {
      state,
      command(type, body, now) {
        if (type === "set_pack_skill_mode") { state.mode = body.mode; state.domain = body.sim_domain; }
        else if (type === "hil_intervene") state.hil = body.active;
        else if (type === "start_demo_30s") { state.demoAt = now; state.mode = "ACT"; state.domain = "degraded_real_sim"; state.hil = false; }
      },
      telemetry(now, packArm) {
        state.t = packArm && packArm.skill_idle === false ? state.t + 1 : 0;
        const elapsed = state.demoAt === null ? 0 : Math.min(DEMO_SEC, (now - state.demoAt) / 1000);
        const phase = state.demoAt === null ? "IDLE" : elapsed < 8 ? "MULTI_FLEET_WHCA"
          : elapsed < 19 ? "ACT_20HZ_UNSTRUCTURED_PACK" : elapsed < DEMO_SEC ? "HIL_AND_SAFETY_GUARD" : "COMPLETED";
        const hil = state.hil || (phase === "HIL_AND_SAFETY_GUARD" && elapsed > 20 && elapsed < 22.5);
        const chunk = [];
        if (state.mode === "ACT" && packArm && packArm.skill_idle === false && motion) {
          const progress = Math.min(1, state.t / 360);
          for (let k = 1; k <= CHUNK_DEFAULT; k += 1) chunk.push(motion("omx_pack", 0, Math.min(1, progress + k * 0.012)));
        }
        return {
          skill_mode: hil ? "TELEOP" : state.mode, pending_skill_mode: null, policy_version: "preview_mock",
          model_backend: "preview_mock", sim_domain: state.domain, packing_eval_source: "preview_mock",
          result_source: "preview_mock", ipc_connected: false, infer_latency_ms: null,
          infer_p95_ms: null, latency_budget_ms: BUDGET_DEFAULT_MS, chunk_size: CHUNK_DEFAULT,
          chunk_step_index: chunk.length ? state.t % CHUNK_DEFAULT : 0, temporal_ensemble_k: 0.01,
          active_chunk_preview: chunk, active_chunk_tcp_xyz: [], safety_clamp_count: null, safety_violations: null,
          hil_intervention_active: hil, hil_frames_masked: null, target_perturbation: null,
          demo_30s: { active: state.demoAt !== null && elapsed < DEMO_SEC, phase, elapsed_sec: elapsed, duration_sec: DEMO_SEC, headline: "" },
          kpi_comparison: null,
        };
      },
    };
  }

  /** options: send(type, body) → boolean, isPreview(), log(level, message), onDemoStart() */
  function createActPanel(options) {
    let current = null;

    function issue(type, body, note) {
      if (options.send(type, body)) options.log("info", note);
      else options.log("error", type + " 전송 실패: 게이트웨이 미연결");
    }

    for (const button of document.querySelectorAll("[data-skill]")) {
      button.addEventListener("click", () => issue("set_pack_skill_mode",
        { mode: button.dataset.skill, sim_domain: $("act-domain").value }, "패킹 스킬 전환 요청: " + button.dataset.skill));
    }
    $("act-domain").addEventListener("change", () => {
      const mode = (current && (current.pending_skill_mode || current.skill_mode)) || "RULE";
      issue("set_pack_skill_mode", { mode, sim_domain: $("act-domain").value }, "도메인 전환 요청: " + $("act-domain").value);
    });
    $("btn-hil").addEventListener("click", () => {
      const active = !(current && current.hil_intervention_active);
      issue("hil_intervene", { active, delta_xyz_m: [0, 0, 0] }, "HIL 원격 개입 " + (active ? "시작" : "해제") + " 요청");
    });
    $("btn-demo30").addEventListener("click", () => {
      issue("start_demo_30s", {}, "30초 포트폴리오 데모 시작 요청");
      if (options.onDemoStart) options.onDemoStart();
    });

    function evalSourceLabel(src, preview) {
      if (preview || src === "preview_mock") return "프리뷰 모의 (preview_mock)";
      if (src === "mujoco_physics") return "MuJoCo 접촉 물리 실측 (mujoco_physics)";
      if (src === "kpi_eval") return "MuJoCo KPI 실측 (kpi_eval)";
      if (src === "fms_scenario") return "FMS 시나리오 시뮬레이션 (fms_scenario)";
      return "평가 출처 미수신";
    }

    function renderKpi(live) {
      const serverUnmeasured = !!(live && live.status === "unmeasured");
      const file = serverUnmeasured ? null : (PRJ.kpiReport || null);
      const hasLiveData = !!(live && !serverUnmeasured && KPI_ROWS.some(([key]) => isNumber(live[key])));
      const rows = KPI_ROWS.map(([key, label]) => {
        const serverVal = live && !serverUnmeasured && isNumber(live[key]) ? live[key] : null;
        const value = serverVal !== null ? serverVal : (!hasLiveData && file && isNumber(file[key]) ? file[key] : null);
        const demos = live && !serverUnmeasured && isNumber(live.low_data_demos) ? live.low_data_demos
          : (!hasLiveData && file && isNumber(file.low_data_demos) ? file.low_data_demos : null);
        return { key, label: label.replace("저데이터 N", demos === null ? "저데이터" : "저데이터 " + demos), value };
      });
      const host = $("act-kpi-bars");
      if (host.children.length !== rows.length) {
        host.replaceChildren(...rows.map(() => {
          const row = document.createElement("li");
          row.innerHTML = '<span></span><i><b></b></i><em></em>';
          return row;
        }));
      }
      rows.forEach((row, i) => {
        const node = host.children[i];
        node.children[0].textContent = row.label;
        node.children[1].firstChild.style.width = (row.value === null ? 0 : row.value * 100) + "%";
        node.children[1].firstChild.classList.toggle("final", row.key === FINAL_KPI_KEY);
        node.children[2].textContent = row.value === null ? "미측정" : (row.value * 100).toFixed(1) + "%";
      });
      if (serverUnmeasured) {
        text("act-kpi-source", "미측정 · 실측 KPI 리포트 미로드 (status: unmeasured)");
      } else if (hasLiveData) {
        const src = live.report_source || "서버 kpi_comparison";
        const ts = live.measured_at || "시각 미상";
        text("act-kpi-source", "출처: " + src + " · 측정 시각: " + ts + " · MuJoCo KPI 실측 (kpi_eval)");
      } else if (file) {
        const ts = file.generated_at || "시각 미상";
        text("act-kpi-source", "출처: dashboard/js/kpi_data.js · 측정 시각: " + ts + " · MuJoCo KPI 실측 (kpi_eval)");
      } else {
        text("act-kpi-source", "미측정");
      }
    }

    function renderDemo(demo) {
      const active = !!demo && demo.active;
      const phase = demo && demo.phase;
      const shown = !!demo && phase !== "IDLE";
      $("demo-banner").hidden = !shown;
      $("btn-demo30").disabled = active;
      if (!shown) return;
      const duration = demo.duration_sec || DEMO_SEC;
      const elapsed = isNumber(demo.elapsed_sec) ? demo.elapsed_sec : 0;
      $("demo-progress").value = Math.min(1, elapsed / duration);
      $("demo-banner").dataset.phase = phase;
      text("demo-phase", phase + " · " + (PHASES[phase] || "") + (options.isPreview() ? " (모의)" : ""));
      text("demo-time", elapsed.toFixed(1) + " / " + duration + " s");
      text("demo-headline", demo.headline || "");
    }

    return {
      render(act) {
        current = act || null;
        const a = act || {};
        const preview = options.isPreview();
        text("act-status", !act ? "act_telemetry 미수신" : preview ? "프리뷰 모의 (신경망 미사용)"
          : a.ipc_connected ? "PyTorch ACT 서버 연결" : "ACT 서버 미연결 (FMS 내장 폴백)");
        $("act-status").className = "badge " + (act && a.ipc_connected ? "live" : "preview");
        const evalEl = $("act-eval-source");
        if (evalEl) {
          const evalSrc = a.packing_eval_source || a.result_source || "";
          evalEl.textContent = !act ? "평가 출처 미수신" : evalSourceLabel(evalSrc, preview);
          evalEl.className = "badge " + (evalSrc === "mujoco_physics" || evalSrc === "kpi_eval" ? "live" : "preview");
        }
        text("act-policy", act ? a.policy_version + " · " + a.model_backend : "-");
        for (const button of document.querySelectorAll("[data-skill]")) {
          button.setAttribute("aria-pressed", String(a.skill_mode === button.dataset.skill));
          button.classList.toggle("pending", a.pending_skill_mode === button.dataset.skill);
        }
        text("act-pending", a.pending_skill_mode ? "전환 대기: " + a.pending_skill_mode + " (SAFE_POSE 에서 적용)" : "");
        if (a.sim_domain && document.activeElement !== $("act-domain")) $("act-domain").value = a.sim_domain;
        const hil = !!a.hil_intervention_active;
        $("btn-hil").setAttribute("aria-pressed", String(hil));
        text("btn-hil", hil ? "HIL 개입 중 · 해제" : "HIL 원격 개입 (is_human_intervention)");

        const budget = isNumber(a.latency_budget_ms) ? a.latency_budget_ms : BUDGET_DEFAULT_MS;
        // 서버 미연결(폴백) 값은 신경망 추론 지연이 아니므로 표시하지 않는다.
        const latency = isNumber(a.infer_latency_ms) && a.ipc_connected && !preview ? a.infer_latency_ms : null;
        $("act-latency-bar").style.width = (latency === null ? 0 : Math.min(100, (latency / budget) * 100)) + "%";
        $("act-latency-bar").classList.toggle("over", latency !== null && latency > budget);
        text("act-latency", fixed(latency, 1, " ms") + " / " + budget.toFixed(1) + " ms · p95 " + fixed(latency === null ? null : a.infer_p95_ms, 1, " ms"));

        const size = a.chunk_size || CHUNK_DEFAULT;
        const step = isNumber(a.chunk_step_index) ? a.chunk_step_index : 0;
        const cells = $("act-chunk");
        if (cells.children.length !== size) cells.replaceChildren(...Array.from({ length: size }, () => document.createElement("i")));
        Array.from(cells.children).forEach((cell, i) => cell.classList.toggle("on", !!act && i <= step));
        text("act-chunk-text", act ? step + " / " + size : "-");
        text("act-ensemble", isNumber(a.temporal_ensemble_k) ? "Temporal Ensembling ON (m=" + a.temporal_ensemble_k + ")" : "-");
        text("act-safety", "클램프 " + (isNumber(a.safety_clamp_count) ? a.safety_clamp_count : "-")
          + " · 위반 " + (isNumber(a.safety_violations) ? a.safety_violations : "-"));
        $("act-safety").classList.toggle("alert", isNumber(a.safety_violations) && a.safety_violations > 0);
        text("act-hil-frames", isNumber(a.hil_frames_masked) ? String(a.hil_frames_masked) : "-");
        const p = a.target_perturbation;
        text("act-perturb", p ? "dx " + fixed(p.dx_cm, 1, "cm") + " · dy " + fixed(p.dy_cm, 1, "cm") + " · dyaw " + fixed(p.dyaw_deg, 1, "°") : "-");
        renderDemo(a.demo_30s);
        renderKpi(preview ? null : a.kpi_comparison);
      },
    };
  }

  PRJ.act = { createActPanel, createPreview, PHASES };
})();
