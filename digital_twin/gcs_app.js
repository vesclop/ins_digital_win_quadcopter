(() => {
  "use strict";

  const $ = selector => document.querySelector(selector);
  const $$ = selector => [...document.querySelectorAll(selector)];
  const esc = value => String(value ?? "").replace(/[&<>"']/g, char => ({
    "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;"
  })[char]);
  const state = {
    bootstrap: null,
    mission: null,
    preview: null,
    results: [],
    result: null,
    compareResult: null,
    match: null,
    activeTab: "mission",
    viewer: null,
    viewerRunId: null,
    viewerLoadSequence: 0,
    matchTimer: null,
    matchSequence: 0,
    calculationTimer: null,
    calculating: false,
    toastTimer: null,
  };

  async function api(path, body, method = "POST") {
    const response = await fetch(path, method === "GET" ? undefined : {
      method,
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    const data = await response.json();
    if (!response.ok || data.error) throw new Error(data.error || `HTTP ${response.status}`);
    return data;
  }

  function toast(message, error = false) {
    const element = $("#toast");
    element.textContent = message;
    element.classList.toggle("error", error);
    element.style.display = "block";
    clearTimeout(state.toastTimer);
    state.toastTimer = setTimeout(() => { element.style.display = "none"; }, error ? 7000 : 3500);
  }

  function formatDuration(seconds) {
    const safe = Math.max(0, Number(seconds) || 0);
    return `${String(Math.floor(safe / 60)).padStart(2, "0")}:${(safe % 60).toFixed(1).padStart(4, "0")}`;
  }

  function formatDate(value) {
    const date = new Date(value);
    return Number.isNaN(date.getTime()) ? "Дата неизвестна" : date.toLocaleString("ru-RU");
  }

  function featureNames(features) {
    const names = {
      barometer: "BMP390", magnetometer: "IST8310", doppler_radar: "IWR6843AOP",
      vio: "VIO", radar_altimeter: "Радиовысотомер", landmark_correction: "Ориентиры",
    };
    return Object.entries(features || {}).filter(([, enabled]) => enabled).map(([key]) => names[key] || key).join(", ") || "Только IMU";
  }

  function switchTab(tab) {
    state.activeTab = tab;
    $$("[data-tab]").forEach(button => button.classList.toggle("active", button.dataset.tab === tab));
    $$(".tab-page").forEach(page => page.classList.toggle("active", page.id === `tab-${tab}`));
    if (state.viewer) {
      state.viewer.setActive(tab === "visualization");
      if (tab !== "visualization") state.viewer.pause();
    }
    if (tab === "visualization" && state.result && state.viewerRunId !== state.result.run_id) mountViewer();
    if (tab === "calculation") scheduleMatch();
  }

  function metric(label, value) {
    return `<div class="metric"><div class="label">${esc(label)}</div><div class="value">${esc(value)}</div></div>`;
  }

  function renderMissionSummary() {
    const mission = state.mission;
    if (!mission) return;
    const scene = state.preview;
    const summary = [
      ["Контрольные точки", mission.waypoints.length],
      ["Препятствия", mission.obstacles.length],
      ["Крейсерская AGL", `${Number(mission.settings.cruise_agl_m).toFixed(0)} м`],
      ["Скорость", `${Number(mission.settings.cruise_speed_m_s).toFixed(1)} м/с`],
      ["Длина маршрута", scene ? `${(scene.ideal_length_m / 1000).toFixed(3)} км` : "Проверка…"],
      ["Оценка времени", scene ? `${scene.estimated_duration_min.toFixed(1)} мин` : "—"],
    ];
    $("#mission-summary-name").textContent = mission.name;
    $("#calculation-mission-name").textContent = mission.name;
    $("#mission-summary").innerHTML = summary.map(([label, value]) => metric(label, value)).join("");
    $("#calculation-mission-summary").innerHTML = summary.map(([label, value]) => metric(label, value)).join("");
    $("#btn-calculate").disabled = state.calculating || !scene;
    $("#mission-validation").textContent = scene
      ? "Геометрия маршрута проверена. Полный расчёт ещё не выполнялся."
      : "Выполняется проверка геометрии маршрута…";
  }

  function renderMissions() {
    const missions = state.bootstrap?.saved_missions || [];
    const demo = state.bootstrap?.default_mission;
    const entries = [
      ...(demo ? [{ filename: "", name: demo.name, description: "Демонстрационный полигон по ТЗ", config: demo }] : []),
      ...missions.map(item => ({ ...item, description: item.filename })),
    ];
    $("#mission-list").innerHTML = entries.length ? entries.map(item => `
      <button class="mission-choice ${state.mission?.name === item.name ? "active" : ""}" data-mission-file="${esc(item.filename)}">
        <strong>${esc(item.name)}</strong><small>${esc(item.description)}</small>
      </button>`).join("") : '<div class="empty-state">Сохранённых миссий нет.</div>';
    $$('[data-mission-file]').forEach(button => {
      button.onclick = async () => {
        try {
          const filename = button.dataset.missionFile;
          if (!filename) {
            selectMission(state.bootstrap.default_mission);
          } else {
            const data = await api("/api/missions/load", { filename });
            selectMission(data.mission);
          }
        } catch (error) { toast(error.message, true); }
      };
    });
  }

  function resultLabel(result) {
    const status = result.failed ? "прерван" : "завершён";
    return `${result.name} · ${formatDate(result.created_at)} · seed ${result.seed} · ${status}`;
  }

  function renderResults() {
    const options = '<option value="">Выберите сохранённый расчёт</option>' + state.results.map(result =>
      `<option value="${esc(result.id)}">${esc(resultLabel(result))}</option>`
    ).join("");
    for (const selector of ["#result-select-visualization", "#result-select-statistics"]) {
      const select = $(selector);
      select.innerHTML = options;
      select.value = state.result?.run_id || "";
    }
    const compareSelect = $("#result-compare-statistics");
    if (compareSelect) {
      const compareCandidates = state.results.filter(item => item.id !== state.result?.run_id);
      compareSelect.innerHTML = '<option value="">Без сравнения</option>' + compareCandidates.map(result =>
        `<option value="${esc(result.id)}">${esc(resultLabel(result))}</option>`
      ).join("");
      const activeCompareId = compareCandidates.some(item => item.id === state.compareResult?.run_id)
        ? state.compareResult.run_id
        : "";
      if (!activeCompareId) state.compareResult = null;
      compareSelect.value = activeCompareId;
      compareSelect.disabled = !state.result || compareCandidates.length === 0;
    }
    $("#mission-results").innerHTML = state.results.length ? state.results.map(result => `
      <div class="card result-card">
        <div><strong>${esc(result.name)}</strong> <span class="pill ${result.failed ? "pill-err" : "pill-ok"}">${result.failed ? "Прерван" : "Завершён"}</span></div>
        <div class="meta">${esc(formatDate(result.created_at))}<br>Seed ${result.seed} · ${formatDuration(result.flight_time_s)} · ${result.frames_count} кадров<br>${esc(featureNames(result.features))}</div>
        <div class="actions"><button data-open-result="${esc(result.id)}" data-target="visualization" class="primary">3D</button><button data-open-result="${esc(result.id)}" data-target="statistics">Статистика</button><button data-delete-result="${esc(result.id)}" class="danger" title="Удалить сохранённый расчёт">Удалить</button></div>
      </div>`).join("") : '<div class="empty-state">Готовых расчётов пока нет. Выберите миссию и перейдите к расчёту.</div>';
    $$('[data-open-result]').forEach(button => {
      button.onclick = () => openResult(button.dataset.openResult, button.dataset.target);
    });
    $$('[data-delete-result]').forEach(button => {
      button.onclick = () => deleteResult(button.dataset.deleteResult);
    });
  }

  function selectMission(mission) {
    state.mission = JSON.parse(JSON.stringify(mission));
    state.preview = null;
    state.match = null;
    window.MissionEditor.setMission(state.mission);
    renderMissions();
    renderMissionSummary();
    scheduleMatch();
  }

  function currentFeatures() {
    const features = {};
    $$('[data-feature]').forEach(input => { features[input.dataset.feature] = input.checked; });
    return features;
  }

  function seedValue() {
    const value = Number($("#inp-seed").value);
    if (!Number.isInteger(value) || value < 0 || value > 99999) throw new Error("Seed должен быть целым числом от 0 до 99999");
    return value;
  }

  function scheduleMatch() {
    clearTimeout(state.matchTimer);
    state.matchSequence++;
    state.matchTimer = setTimeout(refreshMatch, 250);
  }

  async function refreshMatch() {
    if (!state.mission) return;
    const sequence = ++state.matchSequence;
    try {
      const data = await api("/api/results/match", {
        mission: state.mission,
        seed: seedValue(),
        ...currentFeatures(),
      });
      if (sequence !== state.matchSequence) return;
      state.match = data.match;
      const box = $("#calculation-match");
      if (state.match) {
        box.classList.remove("hidden");
        box.innerHTML = `<strong>Найден идентичный сохранённый расчёт</strong><br><span class="muted">${esc(formatDate(state.match.created_at))} · ${state.match.frames_count} кадров. Повторная физика не нужна.</span>`;
        $("#btn-calculate").textContent = "Открыть готовый результат";
        $("#btn-force-calculate").classList.remove("hidden");
      } else {
        box.classList.add("hidden");
        $("#btn-calculate").textContent = "Рассчитать";
        $("#btn-force-calculate").classList.add("hidden");
      }
    } catch (error) {
      if (sequence === state.matchSequence) toast(error.message, true);
    }
  }

  function setCalculationControls(disabled) {
    $$('[data-feature], #inp-seed').forEach(input => { input.disabled = disabled; });
    $("#btn-calculate").disabled = disabled || !state.preview;
    $("#btn-force-calculate").disabled = disabled;
  }

  function renderCalculation(status) {
    state.calculating = status.status === "running";
    const active = ["running", "ready", "error", "cancelled"].includes(status.status);
    $("#calculation-status").classList.toggle("hidden", !active);
    $("#calculation-stage").textContent = status.stage || "Ожидание";
    const progress = Math.max(0, Math.min(1, Number(status.progress) || 0));
    $("#calculation-progress-fill").style.width = `${progress * 100}%`;
    $("#calculation-progress-text").textContent = `${Math.floor(progress * 100)}%`;
    $("#calculation-elapsed").textContent = `Прошло: ${formatDuration(status.elapsed_s)}`;
    $("#calculation-error").textContent = status.error || "";
    $("#calculation-ready-actions").classList.toggle("hidden", status.status !== "ready");
    $("#calculation-open-3d").dataset.runId = status.run_id || "";
    $("#calculation-open-stats").dataset.runId = status.run_id || "";
    const isRunning = status.status === "running";
    const cancelButton = $("#btn-cancel-calculation");
    cancelButton.classList.toggle("hidden", !isRunning);
    cancelButton.disabled = !isRunning || status.stage === "Отмена расчёта…";
    setCalculationControls(isRunning);
    if (status.status === "ready") {
      $("#calculation-progress-fill").style.background = "var(--ok)";
      $("#calculation-progress-text").textContent = "100%";
    } else if (status.status === "cancelled") {
      $("#calculation-progress-fill").style.background = "var(--warn)";
    } else if (status.status === "error") {
      $("#calculation-progress-fill").style.background = "var(--err)";
    } else {
      $("#calculation-progress-fill").style.background = "var(--accent)";
    }
  }

  async function startCalculation() {
    try {
      const status = await api("/api/calculate", {
        mission: state.mission,
        seed: seedValue(),
        ...currentFeatures(),
      });
      renderCalculation(status);
      pollCalculation();
    } catch (error) { toast(error.message, true); }
  }

  async function cancelCalculation() {
    $("#btn-cancel-calculation").disabled = true;
    try {
      const status = await api("/api/calculation/cancel", {});
      renderCalculation(status);
      if (status.status === "running") pollCalculation();
    } catch (error) {
      toast(error.message, true);
      pollCalculation();
    }
  }

  function pollCalculation() {
    clearTimeout(state.calculationTimer);
    const update = async () => {
      try {
        const status = await api("/api/calculation/status", null, "GET");
        renderCalculation(status);
        if (status.status === "running") {
          state.calculationTimer = setTimeout(update, 500);
        } else if (status.status === "ready") {
          const data = await api("/api/results", null, "GET");
          state.results = data.results;
          renderResults();
          refreshMatch();
        } else if (status.status === "cancelled") {
          toast("Расчёт отменён");
        }
      } catch (error) {
        $("#calculation-error").textContent = error.message;
        setCalculationControls(false);
      }
    };
    update();
  }

  async function openResult(runId, targetTab = state.activeTab) {
    if (!runId) return;
    try {
      const data = await api("/api/results/load", { run_id: runId });
      state.result = data;
      if (state.compareResult?.run_id === data.run_id) state.compareResult = null;
      if (state.viewer && state.viewerRunId === data.run_id) {
        state.viewer.destroy();
        state.viewer = null;
        state.viewerRunId = null;
      }
      $("#header-run-name").textContent = `${data.scene.name} · seed ${data.seed}`;
      renderResults();
      renderDetailedReport(data);
      switchTab(targetTab);
    } catch (error) { toast(error.message, true); }
  }

  async function setCompareResult(runId) {
    if (!runId) {
      state.compareResult = null;
      if (state.result) renderDetailedReport(state.result);
      return;
    }
    try {
      const data = await api("/api/results/summary", { run_id: runId });
      state.compareResult = data;
      if (state.result) renderDetailedReport(state.result);
    } catch (error) {
      toast(error.message, true);
      $("#result-compare-statistics").value = state.compareResult?.run_id || "";
    }
  }

  function clearActiveResult() {
    if (state.viewer) {
      state.viewer.destroy();
      state.viewer = null;
      state.viewerRunId = null;
    }
    state.result = null;
    state.compareResult = null;
    $("#header-run-name").textContent = "Результат не выбран";
    $("#viewer-workspace").classList.add("hidden");
    $("#viewer-empty").classList.remove("hidden");
    $("#viewer-empty").textContent = "Выберите сохранённый расчёт или создайте новый на вкладке «Расчёт».";
    $("#report-content").classList.add("hidden");
    $("#report-content").innerHTML = "";
    $("#statistics-empty").classList.remove("hidden");
    $("#report-download").disabled = true;
    $("#report-open-3d").disabled = true;
    $("#report-delete").disabled = true;
  }

  async function deleteResult(runId) {
    if (!runId || !window.confirm("Удалить этот сохранённый расчёт?")) return;
    try {
      const data = await api("/api/results/delete", { run_id: runId });
      state.results = data.results || [];
      if (state.result?.run_id === runId) clearActiveResult();
      else if (state.compareResult?.run_id === runId) {
        state.compareResult = null;
        if (state.result) renderDetailedReport(state.result);
      }
      if ($("#calculation-open-3d").dataset.runId === runId) {
        $("#calculation-status").classList.add("hidden");
        $("#calculation-ready-actions").classList.add("hidden");
        $("#calculation-open-3d").dataset.runId = "";
        $("#calculation-open-stats").dataset.runId = "";
      }
      renderResults();
      refreshMatch();
      toast("Расчёт удалён");
    } catch (error) { toast(error.message, true); }
  }

  function loadScript(src) {
    return new Promise((resolve, reject) => {
      const script = document.createElement("script");
      script.src = src;
      script.onload = resolve;
      script.onerror = reject;
      document.head.appendChild(script);
    });
  }

  async function ensureThree() {
    if (window.THREE) return;
    for (const url of [
      "/three.min.js",
      "https://cdn.jsdelivr.net/npm/three@0.128.0/build/three.min.js",
      "https://unpkg.com/three@0.128.0/build/three.min.js",
    ]) {
      try { await loadScript(url); if (window.THREE) return; } catch (_) {}
    }
    throw new Error("Не удалось загрузить Three.js. Добавьте digital_twin/three.min.js для автономной 3D-работы.");
  }

  async function mountViewer() {
    if (!state.result) return;
    const sequence = ++state.viewerLoadSequence;
    $("#viewer-empty").classList.remove("hidden");
    $("#viewer-empty").textContent = "Загрузка 3D-визуализации…";
    $("#viewer-workspace").classList.add("hidden");
    try {
      await ensureThree();
      if (sequence !== state.viewerLoadSequence || !state.result) return;
      if (state.viewer) state.viewer.destroy();
      $("#viewer-workspace").classList.remove("hidden");
      state.viewer = window.createFlightViewer(state.result);
      state.viewerRunId = state.result.run_id;
      state.viewer.setActive(state.activeTab === "visualization");
      $("#viewer-empty").classList.add("hidden");
    } catch (error) {
      $("#viewer-empty").textContent = error.message;
      toast(error.message, true);
    }
  }

  function reportNumber(value, digits = 2, unit = "") {
    if (value === null || value === undefined || !Number.isFinite(Number(value))) return "—";
    return `${Number(value).toFixed(digits)}${unit ? ` ${unit}` : ""}`;
  }

  function reportMetric(label, value, deltaHtml = "") {
    return `<div class="metric"><div class="label">${esc(label)}</div><div class="value">${esc(value)}</div>${deltaHtml}</div>`;
  }

  function reportSection(title, metrics) {
    return `<section class="report-section"><h2>${esc(title)}</h2><div class="report-grid">${metrics.map(([label, value, deltaHtml = ""]) => reportMetric(label, value, deltaHtml)).join("")}</div></section>`;
  }

  function formatDelta(cur, base, digits = 2, unit = "", lowerIsBetter = true) {
    if (
      base === null || base === undefined || cur === null || cur === undefined
      || !Number.isFinite(Number(cur)) || !Number.isFinite(Number(base))
    ) {
      return "";
    }
    const c = Number(cur);
    const b = Number(base);
    const diff = c - b;
    const threshold = Math.pow(10, -digits) * 0.5;
    let cls = "delta-neutral";
    if (Math.abs(diff) >= threshold && lowerIsBetter !== null) {
      cls = (lowerIsBetter ? diff < 0 : diff > 0) ? "delta-good" : "delta-bad";
    }
    const sign = Math.abs(diff) < threshold ? "" : diff > 0 ? "+" : "−";
    const suffix = unit ? ` ${unit}` : "";
    const pctText = Math.abs(b) > 1e-6
      ? ` (${diff / b * 100 >= 0 ? "+" : ""}${(diff / b * 100).toFixed(1)}%)`
      : "";
    return `<div class="delta ${cls}">${esc(`${sign}${Math.abs(diff).toFixed(digits)}${suffix}${pctText} · было ${b.toFixed(digits)}${suffix}`)}</div>`;
  }

  function renderDetailedReport(data) {
    const s = data.statistics;
    const b = s.battery;
    const cmp = state.compareResult && state.compareResult.run_id !== data.run_id ? state.compareResult : null;
    const cs = cmp?.statistics || null;
    const cb = cs?.battery || null;
    const d = (cur, base, digits = 2, unit = "", lowerIsBetter = true) =>
      cs ? formatDelta(cur, base, digits, unit, lowerIsBetter) : "";
    const names = {
      barometer: "BMP390", magnetometer: "IST8310", doppler_radar: "IWR6843AOP",
      vio: "VIO", radar_altimeter: "Радиовысотомер", landmark_correction: "Ориентиры",
    };
    const features = Object.entries(s.enabled_features).map(([key, enabled]) =>
      `<span class="pill ${enabled ? "pill-ok" : "pill-info"}">${esc(names[key] || key)}: ${enabled ? "вкл." : "откл."}</span>`
    ).join("");
    const compareBanner = cmp ? `
      <div class="compare-banner">
        <div><strong>Сравнение с:</strong> ${esc(cmp.name)} · ${esc(formatDate(cmp.created_at))} · seed ${cmp.seed} · <span class="muted">${esc(featureNames(cs.enabled_features))}</span></div>
        <span class="spacer"></span>
        <button id="compare-clear">Сбросить сравнение</button>
      </div>` : "";
    const emergencyRows = s.failsafe_active ? [
      ["Перелёт на безопасную площадку", s.emergency_landing_relocated ? "Да" : "На месте"],
      ["Смещение площадки", reportNumber(s.emergency_landing_shift_m, 1, "м"), d(s.emergency_landing_shift_m, cs?.emergency_landing_shift_m, 1, "м", null)],
      ["Посадка вне воды", s.emergency_landing_over_water ? "Нет (вода)" : "Да (суша)"],
    ] : [];
    const events = s.events.length ? `<div class="table-scroll"><table class="report-table"><thead><tr><th>Препятствие</th><th>Требуется</th><th>Расчётная геометрия</th><th>Прямо, м</th><th>Обход, м</th></tr></thead><tbody>${s.events.map(event =>
      `<tr><td>#${event.number} ${esc(event.name)}</td><td>${reportNumber(event.required_extra_percent, 2, "%")}</td><td>${reportNumber(event.route_extra_percent, 3, "%")}</td><td>${reportNumber(event.direct_length_m, 2)}</td><td>${reportNumber(event.detour_length_m, 2)}</td></tr>`
    ).join("")}</tbody></table></div>` : "<p class='muted'>На прямых участках контрольных точек препятствия не обнаружены.</p>";
    $("#report-content").innerHTML = `
      <div class="page-title"><div><h1>${esc(data.scene.name)}</h1><p>Сохранённый расчёт ${esc(data.run_id)} · ${esc(formatDate(data.created_at))} · seed ${data.seed}</p></div></div>
      ${compareBanner}
      ${reportSection("Итог выполнения", [
        ["Результат", s.failed ? "Миссия прервана" : s.completed ? "Успешно завершена" : "Не завершена"],
        ["Причина", s.completion_reason || "—"],
        ["Время полёта", `${reportNumber(s.flight_time_s, 3, "с")} (${reportNumber(s.flight_time_s / 60, 2, "мин")})`, d(s.flight_time_s, cs?.flight_time_s, 2, "с", null)],
        ["Записано кадров", data.frames_count],
        ["Длительность исходного расчёта", reportNumber(data.calculation_time_s, 2, "с")],
        ["Период кадров", reportNumber(data.frame_period_s, 3, "с")],
        ["Аварийный режим", s.failsafe_active ? "Да" : "Нет"],
        ["ГНСС", "Отключена"],
        ...emergencyRows,
      ])}
      ${reportSection("Маршрут, скорость и безопасность", [
        ["Идеальный маршрут", reportNumber(s.ideal_route_length_m, 2, "м")],
        ["Фактически пройдено", reportNumber(s.actual_route_length_m, 2, "м"), d(s.actual_route_length_m, cs?.actual_route_length_m, 2, "м", null)],
        ["Средняя скорость", reportNumber(s.mean_ground_speed_m_s, 3, "м/с"), d(s.mean_ground_speed_m_s, cs?.mean_ground_speed_m_s, 2, "м/с", null)],
        ["Максимальная скорость", reportNumber(s.max_ground_speed_m_s, 3, "м/с")],
        ["СКО отклонения 3D", reportNumber(s.route_error_rms_m, 3, "м"), d(s.route_error_rms_m, cs?.route_error_rms_m, 2, "м", true)],
        ["Макс. отклонение 3D", reportNumber(s.route_error_max_m, 3, "м"), d(s.route_error_max_m, cs?.route_error_max_m, 2, "м", true)],
        ["СКО отклонения в горизонтали", reportNumber(s.horizontal_route_error_rms_m, 3, "м"), d(s.horizontal_route_error_rms_m, cs?.horizontal_route_error_rms_m, 2, "м", true)],
        ["Макс. командное ускорение", reportNumber(s.max_commanded_acceleration_m_s2, 3, "м/с²")],
        ["Минимальная AGL", reportNumber(s.minimum_agl_m, 3, "м")],
        ["Минимальная AGL на маршруте", reportNumber(s.minimum_en_route_agl_m, 3, "м"), d(s.minimum_en_route_agl_m, cs?.minimum_en_route_agl_m, 2, "м", false)],
        ["Отдельные входы в запретные зоны", s.no_fly_zone_violations, d(s.no_fly_zone_violations, cs?.no_fly_zone_violations, 0, "", true)],
        ["Минимальный запас под декой", reportNumber(s.bridge_deck_clearance_m, 3, "м"), d(s.bridge_deck_clearance_m, cs?.bridge_deck_clearance_m, 2, "м", false)],
        ["Мост пройден под пролётом", s.bridge_deck_clearance_m === null ? "Пролёта не было" : s.bridge_passed_under_deck ? "Да" : "Нет"],
      ])}
      ${reportSection("Точность БИНС / EKF15", [
        ["СКО ошибки навигации", reportNumber(s.navigation_error_rms_m, 3, "м"), d(s.navigation_error_rms_m, cs?.navigation_error_rms_m, 2, "м", true)],
        ["Максимальная ошибка навигации", reportNumber(s.navigation_error_max_m, 3, "м"), d(s.navigation_error_max_m, cs?.navigation_error_max_m, 2, "м", true)],
        ["Финальная ошибка навигации", reportNumber(s.final_navigation_error_m, 3, "м"), d(s.final_navigation_error_m, cs?.final_navigation_error_m, 2, "м", true)],
        ["СКО ошибки BMP390", s.enabled_features.barometer ? reportNumber(s.barometer_error_rms_m, 4, "м") : "Датчик отключён", s.enabled_features.barometer && cs?.enabled_features?.barometer ? d(s.barometer_error_rms_m, cs?.barometer_error_rms_m, 3, "м", true) : ""],
        ["СКО ошибки курса", reportNumber(s.heading_error_rms_deg, 3, "°"), d(s.heading_error_rms_deg, cs?.heading_error_rms_deg, 2, "°", true)],
        ["Макс. модуль ошибки курса", reportNumber(s.heading_error_max_abs_deg, 3, "°"), d(s.heading_error_max_abs_deg, cs?.heading_error_max_abs_deg, 2, "°", true)],
        ["Оценка смещения гироскопа", reportNumber(s.final_gyro_bias_estimate_deg_s, 4, "°/с"), d(s.final_gyro_bias_estimate_deg_s, cs?.final_gyro_bias_estimate_deg_s, 3, "°/с", true)],
        ["Оценка смещения акселерометра", reportNumber(s.final_accel_bias_estimate_m_s2, 4, "м/с²"), d(s.final_accel_bias_estimate_m_s2, cs?.final_accel_bias_estimate_m_s2, 3, "м/с²", true)],
      ])}
      <section class="report-section"><h2>Датчики и каналы коррекции</h2><div class="report-features">${features}</div><div class="report-grid">${[
        ["Обновления скорости EKF", s.velocity_updates, d(s.velocity_updates, cs?.velocity_updates, 0, "", null)],
        ["Обновления скорости VIO", s.vio_velocity_updates, d(s.vio_velocity_updates, cs?.vio_velocity_updates, 0, "", null)],
        ["Отбраковки / пропуски VIO", `${s.vio_rejections} / ${s.vio_dropped_frames}`],
        ["Коррекции наклонов по горизонту", s.horizon_updates, d(s.horizon_updates, cs?.horizon_updates, 0, "", null)],
        ["Коррекции курса / позиции по берегу", `${s.shore_heading_updates} / ${s.shore_position_updates}`],
        ["Время видимости берега", reportNumber(s.shoreline_active_s, 2, "с")],
        ["Отбраковано IST8310", s.magnetic_rejections, d(s.magnetic_rejections, cs?.magnetic_rejections, 0, "", null)],
        ["Попытки привязки по карте", s.map_fix_attempts], ["Успешные привязки", s.map_corrections],
        ["Неудачные привязки", s.failed_map_fixes], ["Видимых точек стереокамеры", reportNumber(s.landmark_mean_visible_points, 1)],
        ["Средняя дальность ориентира", reportNumber(s.landmark_mean_range_m, 1, "м")],
        ["Ошибка согласования 3D-точек", reportNumber(s.landmark_mean_reprojection_m, 3, "м")],
        ["Недоступность VIO", reportNumber(s.vio_outage_s, 2, "с")],
      ].map(([label, value, deltaHtml = ""]) => reportMetric(label, value, deltaHtml)).join("")}</div></section>
      ${reportSection("Аккумулятор 4S LiPo", [
        ["Начальный заряд", reportNumber(b.initial_soc_pct, 1, "%")],
        ["Остаток заряда", reportNumber(b.soc_pct, 2, "%"), d(b.soc_pct, cb?.soc_pct, 2, "%", false)],
        ["Конечное напряжение", reportNumber(b.voltage_v, 2, "В")], ["Конечный ток", reportNumber(b.current_a, 2, "А")],
        ["Конечная мощность", reportNumber(b.power_w, 1, "Вт")],
        ["Израсходовано", reportNumber(b.used_mah, 1, "мА·ч"), d(b.used_mah, cb?.used_mah, 1, "мА·ч", true)],
        ["Ёмкость", reportNumber(b.capacity_mah, 0, "мА·ч")],
        ["Температура", reportNumber(b.temp_c, 2, "°C"), d(b.temp_c, cb?.temp_c, 1, "°C", true)],
        ["Остаток энергии", reportNumber(b.energy_remaining_wh, 2, "Вт·ч")],
        ["Израсходовано энергии", reportNumber(b.energy_used_wh, 2, "Вт·ч"), d(b.energy_used_wh, cb?.energy_used_wh, 2, "Вт·ч", true)],
        ["Прогноз до разряда", reportNumber(b.remaining_min, 1, "мин")], ["Прогноз до критического заряда", reportNumber(b.usable_min, 1, "мин")],
        ["Резерв / критический", `${reportNumber(b.reserve_pct, 0, "%")} / ${reportNumber(b.critical_soc_pct, 0, "%")}`], ["Статус", b.status],
      ])}
      <section class="report-section"><h2>Соответствие удлинения маршрута заданию</h2>${events}</section>`;
    $("#compare-clear")?.addEventListener("click", () => {
      $("#result-compare-statistics").value = "";
      setCompareResult("");
    });
    $("#report-content").classList.remove("hidden");
    $("#statistics-empty").classList.add("hidden");
    $("#report-download").disabled = false;
    $("#report-open-3d").disabled = false;
    $("#report-delete").disabled = false;
  }

  function bindEvents() {
    $$('[data-tab]').forEach(button => { button.onclick = () => switchTab(button.dataset.tab); });
    $("#mission-to-calculation").onclick = () => switchTab("calculation");
    $("#calculation-back").onclick = () => switchTab("mission");
    $("#mission-new").onclick = () => window.MissionEditor.newMission();
    $("#mission-import").onclick = () => window.MissionEditor.importDialog();
    $$('[data-feature], #inp-seed').forEach(input => input.addEventListener("change", scheduleMatch));
    $("#btn-calculate").onclick = () => state.match ? openResult(state.match.id, "statistics") : startCalculation();
    $("#btn-force-calculate").onclick = startCalculation;
    $("#btn-cancel-calculation").onclick = cancelCalculation;
    $("#calculation-open-3d").onclick = event => openResult(event.target.dataset.runId, "visualization");
    $("#calculation-open-stats").onclick = event => openResult(event.target.dataset.runId, "statistics");
    for (const [selector, tab] of [["#result-select-visualization", "visualization"], ["#result-select-statistics", "statistics"]]) {
      $(selector).onchange = event => openResult(event.target.value, tab);
    }
    $("#result-compare-statistics").onchange = event => setCompareResult(event.target.value);
    $("#report-open-3d").onclick = () => switchTab("visualization");
    $("#report-delete").onclick = () => state.result && deleteResult(state.result.run_id);
    $("#report-download").onclick = () => {
      if (!state.result) return;
      const blob = new Blob([JSON.stringify(state.result.statistics, null, 2)], { type: "application/json;charset=utf-8" });
      const link = document.createElement("a");
      link.href = URL.createObjectURL(blob);
      link.download = `${state.result.run_id}_summary.json`;
      link.click();
      setTimeout(() => URL.revokeObjectURL(link.href), 1000);
    };
  }

  async function init() {
    bindEvents();
    try {
      const data = await api("/api/bootstrap", null, "GET");
      state.bootstrap = data;
      state.results = data.results || [];
      window.MissionEditor.init({
        root: $("#mission-editor-host"),
        defaultMission: data.default_mission,
        onMissionChange: mission => {
          state.mission = mission;
          state.preview = null;
          renderMissions();
          renderMissionSummary();
          scheduleMatch();
        },
        onPreview: (mission, scene) => {
          state.mission = mission;
          state.preview = scene;
          renderMissionSummary();
          $("#mission-validation").textContent = "Геометрия маршрута проверена. Изменения не запускают физический расчёт.";
        },
        onSaved: async () => {
          const bootstrap = await api("/api/bootstrap", null, "GET");
          state.bootstrap.saved_missions = bootstrap.saved_missions;
          renderMissions();
        },
        onError: message => {
          $("#mission-validation").textContent = `Ошибка: ${message}`;
          $("#btn-calculate").disabled = true;
          toast(message, true);
        },
      });
      state.mission = data.mission;
      window.MissionEditor.setMission(state.mission);
      renderMissions();
      renderResults();
      renderMissionSummary();
      if (["running", "ready"].includes(data.calculation?.status)) {
        renderCalculation(data.calculation);
        if (data.calculation.status === "running") pollCalculation();
      }
    } catch (error) {
      toast(`Инициализация: ${error.message}`, true);
    }
  }

  if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", init);
  else init();
})();
