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
    $("#mission-results").innerHTML = state.results.length ? state.results.map(result => `
      <div class="card result-card">
        <div><strong>${esc(result.name)}</strong> <span class="pill ${result.failed ? "pill-err" : "pill-ok"}">${result.failed ? "Прерван" : "Завершён"}</span></div>
        <div class="meta">${esc(formatDate(result.created_at))}<br>Seed ${result.seed} · ${formatDuration(result.flight_time_s)} · ${result.frames_count} кадров<br>${esc(featureNames(result.features))}</div>
        <div class="actions"><button data-open-result="${esc(result.id)}" data-target="visualization" class="primary">3D</button><button data-open-result="${esc(result.id)}" data-target="statistics">Статистика</button></div>
      </div>`).join("") : '<div class="empty-state">Готовых расчётов пока нет. Выберите миссию и перейдите к расчёту.</div>';
    $$('[data-open-result]').forEach(button => {
      button.onclick = () => openResult(button.dataset.openResult, button.dataset.target);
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
    const active = ["running", "ready", "error"].includes(status.status);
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
    setCalculationControls(status.status === "running");
    if (status.status === "ready") {
      $("#calculation-progress-fill").style.background = "var(--ok)";
      $("#calculation-progress-text").textContent = "100%";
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

  function reportMetric(label, value) {
    return `<div class="metric"><div class="label">${esc(label)}</div><div class="value">${esc(value)}</div></div>`;
  }

  function reportSection(title, metrics) {
    return `<section class="report-section"><h2>${esc(title)}</h2><div class="report-grid">${metrics.map(([label, value]) => reportMetric(label, value)).join("")}</div></section>`;
  }

  function renderDetailedReport(data) {
    const s = data.statistics;
    const b = s.battery;
    const names = {
      barometer: "BMP390", magnetometer: "IST8310", doppler_radar: "IWR6843AOP",
      vio: "VIO", radar_altimeter: "Радиовысотомер", landmark_correction: "Ориентиры",
    };
    const features = Object.entries(s.enabled_features).map(([key, enabled]) =>
      `<span class="pill ${enabled ? "pill-ok" : "pill-info"}">${esc(names[key] || key)}: ${enabled ? "вкл." : "откл."}</span>`
    ).join("");
    const events = s.events.length ? `<div class="table-scroll"><table class="report-table"><thead><tr><th>Препятствие</th><th>Требуется</th><th>Расчётная геометрия</th><th>Прямо, м</th><th>Обход, м</th></tr></thead><tbody>${s.events.map(event =>
      `<tr><td>#${event.number} ${esc(event.name)}</td><td>${reportNumber(event.required_extra_percent, 2, "%")}</td><td>${reportNumber(event.route_extra_percent, 3, "%")}</td><td>${reportNumber(event.direct_length_m, 2)}</td><td>${reportNumber(event.detour_length_m, 2)}</td></tr>`
    ).join("")}</tbody></table></div>` : "<p class='muted'>На прямых участках контрольных точек препятствия не обнаружены.</p>";
    $("#report-content").innerHTML = `
      <div class="page-title"><div><h1>${esc(data.scene.name)}</h1><p>Сохранённый расчёт ${esc(data.run_id)} · ${esc(formatDate(data.created_at))} · seed ${data.seed}</p></div></div>
      ${reportSection("Итог выполнения", [
        ["Результат", s.failed ? "Миссия прервана" : s.completed ? "Успешно завершена" : "Не завершена"],
        ["Причина", s.completion_reason || "—"],
        ["Время полёта", `${reportNumber(s.flight_time_s, 3, "с")} (${reportNumber(s.flight_time_s / 60, 2, "мин")})`],
        ["Записано кадров", data.frames_count],
        ["Длительность исходного расчёта", reportNumber(data.calculation_time_s, 2, "с")],
        ["Период кадров", reportNumber(data.frame_period_s, 3, "с")],
        ["Аварийный режим", s.failsafe_active ? "Да" : "Нет"],
        ["ГНСС", "Отключена"],
      ])}
      ${reportSection("Маршрут, скорость и безопасность", [
        ["Идеальный маршрут", reportNumber(s.ideal_route_length_m, 2, "м")],
        ["Фактически пройдено", reportNumber(s.actual_route_length_m, 2, "м")],
        ["Средняя скорость", reportNumber(s.mean_ground_speed_m_s, 3, "м/с")],
        ["Максимальная скорость", reportNumber(s.max_ground_speed_m_s, 3, "м/с")],
        ["СКО отклонения 3D", reportNumber(s.route_error_rms_m, 3, "м")],
        ["Макс. отклонение 3D", reportNumber(s.route_error_max_m, 3, "м")],
        ["СКО отклонения в горизонтали", reportNumber(s.horizontal_route_error_rms_m, 3, "м")],
        ["Макс. командное ускорение", reportNumber(s.max_commanded_acceleration_m_s2, 3, "м/с²")],
        ["Минимальная AGL", reportNumber(s.minimum_agl_m, 3, "м")],
        ["Минимальная AGL на маршруте", reportNumber(s.minimum_en_route_agl_m, 3, "м")],
        ["Отдельные входы в запретные зоны", s.no_fly_zone_violations],
        ["Минимальный запас под декой", reportNumber(s.bridge_deck_clearance_m, 3, "м")],
        ["Мост пройден под пролётом", s.bridge_deck_clearance_m === null ? "Пролёта не было" : s.bridge_passed_under_deck ? "Да" : "Нет"],
      ])}
      ${reportSection("Точность БИНС / EKF15", [
        ["СКО ошибки навигации", reportNumber(s.navigation_error_rms_m, 3, "м")],
        ["Максимальная ошибка навигации", reportNumber(s.navigation_error_max_m, 3, "м")],
        ["Финальная ошибка навигации", reportNumber(s.final_navigation_error_m, 3, "м")],
        ["СКО ошибки BMP390", s.enabled_features.barometer ? reportNumber(s.barometer_error_rms_m, 4, "м") : "Датчик отключён"],
        ["СКО ошибки курса", reportNumber(s.heading_error_rms_deg, 3, "°")],
        ["Макс. модуль ошибки курса", reportNumber(s.heading_error_max_abs_deg, 3, "°")],
        ["Оценка смещения гироскопа", reportNumber(s.final_gyro_bias_estimate_deg_s, 4, "°/с")],
        ["Оценка смещения акселерометра", reportNumber(s.final_accel_bias_estimate_m_s2, 4, "м/с²")],
      ])}
      <section class="report-section"><h2>Датчики и каналы коррекции</h2><div class="report-features">${features}</div><div class="report-grid">${[
        ["Обновления скорости EKF", s.velocity_updates], ["Отбраковано IST8310", s.magnetic_rejections],
        ["Попытки привязки по карте", s.map_fix_attempts], ["Успешные привязки", s.map_corrections],
        ["Неудачные привязки", s.failed_map_fixes], ["Недоступность VIO", reportNumber(s.vio_outage_s, 2, "с")],
      ].map(([label, value]) => reportMetric(label, value)).join("")}</div></section>
      ${reportSection("Аккумулятор 4S LiPo", [
        ["Начальный заряд", reportNumber(b.initial_soc_pct, 1, "%")], ["Остаток заряда", reportNumber(b.soc_pct, 2, "%")],
        ["Конечное напряжение", reportNumber(b.voltage_v, 2, "В")], ["Конечный ток", reportNumber(b.current_a, 2, "А")],
        ["Конечная мощность", reportNumber(b.power_w, 1, "Вт")], ["Израсходовано", reportNumber(b.used_mah, 1, "мА·ч")],
        ["Ёмкость", reportNumber(b.capacity_mah, 0, "мА·ч")], ["Температура", reportNumber(b.temp_c, 2, "°C")],
        ["Остаток энергии", reportNumber(b.energy_remaining_wh, 2, "Вт·ч")], ["Израсходовано энергии", reportNumber(b.energy_used_wh, 2, "Вт·ч")],
        ["Прогноз до разряда", reportNumber(b.remaining_min, 1, "мин")], ["Прогноз до критического заряда", reportNumber(b.usable_min, 1, "мин")],
        ["Резерв / критический", `${reportNumber(b.reserve_pct, 0, "%")} / ${reportNumber(b.critical_soc_pct, 0, "%")}`], ["Статус", b.status],
      ])}
      <section class="report-section"><h2>Соответствие удлинения маршрута заданию</h2>${events}</section>`;
    $("#report-content").classList.remove("hidden");
    $("#statistics-empty").classList.add("hidden");
    $("#report-download").disabled = false;
    $("#report-open-3d").disabled = false;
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
    $("#calculation-open-3d").onclick = event => openResult(event.target.dataset.runId, "visualization");
    $("#calculation-open-stats").onclick = event => openResult(event.target.dataset.runId, "statistics");
    for (const [selector, tab] of [["#result-select-visualization", "visualization"], ["#result-select-statistics", "statistics"]]) {
      $(selector).onchange = event => openResult(event.target.value, tab);
    }
    $("#report-open-3d").onclick = () => switchTab("visualization");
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
