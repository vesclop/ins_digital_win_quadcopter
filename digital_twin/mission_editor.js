/**
 * Редактор карты и миссии единой наземной станции.
 *
 * Файл отвечает за создание и перетаскивание КТ и препятствий, настройки ландшафта,
 * скорости и АКБ, 2D-предпросмотр безопасного маршрута, импорт/экспорт и сохранения.
 * Он не рассчитывает физику: команда применения карты ждёт полный серверный расчёт,
 * после чего станция показывает итоговый отчёт и записанную 3D-визуализацию.
 */
(() => {
  "use strict";

  const state = {
    mission: null,
    defaultMission: null,
    preview: null,
    tool: "select",
    selected: null,
    dragging: null,
    previewTimer: null,
    previewSequence: 0,
  };

  /** Создаёт глубокую JSON-копию, чтобы редактирование не меняло исходный объект. */
  const clone = value => JSON.parse(JSON.stringify(value));
  /** Сокращённый поиск единственного DOM-элемента по CSS-селектору. */
  const $ = selector => document.querySelector(selector);
  /** Экранирует пользовательский текст перед безопасной вставкой в HTML. */
  const esc = value => String(value).replace(/[&<>"']/g, char => ({
    "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;"
  })[char]);

  /** Читает вложенный параметр миссии по пути вида `settings.cruise_speed_m_s`. */
  function getPath(object, path) {
    return path.split(".").reduce((value, key) => value[key], object);
  }

  /** Записывает отредактированное значение во вложенное поле конфигурации миссии. */
  function setPath(object, path, value) {
    const keys = path.split(".");
    const last = keys.pop();
    const target = keys.reduce((item, key) => item[key], object);
    target[last] = value;
  }

  /** Выполняет JSON-запрос к серверу и превращает HTTP/API-ошибки в понятное исключение. */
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

  /** Показывает состояние сохранения, проверки или расчёта в нижней строке редактора. */
  function status(text, error = false) {
    const element = $("#editor-status");
    element.textContent = text;
    element.style.color = error ? "#f87171" : "#7dd3fc";
  }

  /** Создаёт редактор, стили, кнопки и обработчики, связывая его с общей станцией. */
  function buildUI() {
    const style = document.createElement("style");
    style.textContent = `
      #topbar { overflow-x: auto; }
      #btn-editor { border-color: #10b981; white-space: nowrap; }
      .editor-overlay { display:none; position:fixed; inset:0; z-index:100; background:rgba(2,6,23,.82); backdrop-filter:blur(8px); padding:22px; }
      .editor-overlay.open { display:flex; }
      .editor-shell { width:100%; max-width:1500px; margin:auto; height:100%; min-height:0; display:flex; flex-direction:column; background:#0d1524; color:#e2e8f0; border:1px solid #334155; border-radius:14px; overflow:hidden; box-shadow:0 24px 80px #0008; font-family:var(--sans); }
      .editor-header { display:flex; align-items:center; gap:12px; padding:12px 16px; background:#111e32; border-bottom:1px solid #334155; }
      .editor-header h2 { font-size:17px; white-space:nowrap; }
      .editor-header input { flex:1; min-width:180px; font-size:15px; font-weight:600; }
      .editor-shell input, .editor-shell select { width:100%; min-width:0; cursor:text; }
      .editor-shell select { cursor:pointer; }
      .editor-shell button.small { padding:4px 7px; }
      .editor-actions { display:flex; flex-wrap:wrap; align-items:center; gap:7px; padding:9px 14px; border-bottom:1px solid #26364d; background:#0b1423; }
      .editor-actions .grow { flex:1; min-width:190px; display:flex; gap:6px; }
      .editor-body { flex:1; min-height:0; display:grid; grid-template-columns:minmax(500px,1fr) 420px; }
      .editor-map-column { min-width:0; min-height:0; display:flex; flex-direction:column; padding:12px; gap:9px; }
      .editor-tools { display:flex; flex-wrap:wrap; gap:5px; }
      .editor-tools button.active { background:#075985; border-color:#38bdf8; }
      #editor-canvas { width:100%; flex:1; min-height:300px; display:block; background:#101b28; border:1px solid #334155; border-radius:9px; cursor:crosshair; touch-action:none; }
      .editor-map-info { display:flex; gap:18px; flex-wrap:wrap; color:#94a3b8; font:12px var(--mono); }
      .editor-side { min-height:0; overflow-y:auto; padding:11px; border-left:1px solid #334155; background:#101a2b; }
      .editor-section { margin-bottom:13px; padding:10px; border:1px solid #293b53; border-radius:9px; background:#0c1626; }
      .editor-section h3 { font-size:12px; color:#bae6fd; margin-bottom:8px; text-transform:uppercase; letter-spacing:.04em; }
      .editor-form-grid { display:grid; grid-template-columns:repeat(3,1fr); gap:7px; }
      .editor-field label { display:block; font-size:10px; color:#8ea0bc; margin-bottom:3px; }
      .editor-field input { padding:4px 6px; }
      .editor-list { display:flex; flex-direction:column; gap:7px; }
      .editor-row { padding:7px; border:1px solid #2a3c54; border-radius:7px; background:#111d30; }
      .editor-row.selected { border-color:#38bdf8; box-shadow:0 0 0 1px #38bdf844; }
      .editor-row-head { display:flex; align-items:center; gap:5px; margin-bottom:6px; }
      .editor-row-head strong { flex:1; font-size:11px; overflow:hidden; text-overflow:ellipsis; white-space:nowrap; }
      .editor-row-grid { display:grid; grid-template-columns:repeat(4,1fr); gap:5px; }
      .editor-row-grid label { font-size:9px; color:#7f93af; }
      .editor-row-grid input, .editor-row-grid select { display:block; margin-top:2px; padding:3px 4px; font-size:11px; }
      #editor-compliance { max-height:130px; overflow:auto; font:10.5px var(--mono); color:#a7f3d0; line-height:1.45; }
      #editor-status { margin-left:auto; font:11px var(--mono); }
      .editor-help { color:#8ea0bc; font-size:11px; line-height:1.4; }
      @media (max-width:1000px) { .editor-body { grid-template-columns:1fr 350px; } .editor-overlay { padding:6px; } .editor-header h2 { display:none; } }
    `;
    document.head.appendChild(style);

    const openButton = document.createElement("button");
    openButton.id = "btn-editor";
    openButton.textContent = "Карта и миссия";
    openButton.title = "Создание, выбор и сохранение карты с маршрутом";
    $("#btn-reset").after(openButton);
    openButton.onclick = openEditor;

    const overlay = document.createElement("div");
    overlay.id = "mission-editor";
    overlay.className = "editor-overlay";
    overlay.innerHTML = `
      <div class="editor-shell">
        <div class="editor-header">
          <h2>Редактор карты и миссии</h2>
          <input id="editor-name" data-path="name" data-type="string" value="" aria-label="Название миссии">
          <button id="editor-close">Закрыть</button>
        </div>
        <div class="editor-actions">
          <div class="grow"><select id="editor-saved"><option value="">Сохранённые миссии...</option></select><button id="editor-load">Выбрать</button></div>
          <button id="editor-demo">Демо по ТЗ</button><button id="editor-new">Новая карта</button>
          <button id="editor-import">Импорт</button><button id="editor-export">Экспорт JSON</button>
          <button id="editor-save">Сохранить</button><button id="editor-apply" class="primary">Сохранить и открыть в 3D</button>
          <input id="editor-file" type="file" accept=".json,application/json" hidden>
        </div>
        <div class="editor-body">
          <div class="editor-map-column">
            <div class="editor-tools">
              <button data-tool="select" class="active">Выбор / перемещение</button><button data-tool="waypoint">+ Контрольная точка</button>
              <button data-tool="no_fly">+ Запретная зона</button><button data-tool="vertical">+ Облёт сверху</button>
              <button data-tool="horizontal">+ Горизонтальный облёт</button><button data-tool="bridge">+ Мост</button>
            </div>
            <canvas id="editor-canvas" width="1000" height="600"></canvas>
            <div class="editor-map-info"><span id="editor-length">Длина: —</span><span id="editor-time">Оценка времени: —</span><span>Зелёные: КТ · синий: сглаженный маршрут</span></div>
            <div class="editor-help">Выберите инструмент и нажмите на карту. В режиме выбора объекты можно перетаскивать. Высоты КТ задаются над рельефом (AGL). Запретные зоны обходятся по кратчайшей касательной дуге с заданным запасом; на манёврах скорость снижается.</div>
            <div id="editor-compliance"></div>
          </div>
          <aside class="editor-side">
            <section class="editor-section"><h3>Ландшафт и полёт</h3><div class="editor-form-grid">
              ${inputField("Основание Z, м", "terrain.base_height_m")}
              ${inputField("Волны, м", "terrain.relief_amplitude_m")}
              ${inputField("Детали, м", "terrain.detail_amplitude_m")}
              ${inputField("Крейсерская AGL, м", "settings.cruise_agl_m")}
              ${inputField("Скорость, м/с", "settings.cruise_speed_m_s")}
              ${inputField("Запас, м", "settings.clearance_m")}
              ${inputField("X min", "bounds.x_min")}${inputField("X max", "bounds.x_max")}
              ${inputField("Y min", "bounds.y_min")}${inputField("Y max", "bounds.y_max")}
            </div></section>
            <section class="editor-section"><h3>Батарея и безопасность</h3><div class="editor-form-grid">
              ${inputField("Начальный заряд, %", "settings.initial_soc_pct")}
              ${inputField("Резерв, %", "settings.reserve_pct")}
              ${inputField("Аварийная посадка, %", "settings.critical_soc_pct")}
            </div><p class="editor-help" style="margin-top:7px">При резерве выдаётся предупреждение. При критическом заряде маршрут прекращается, и дрон вертикально садится с ограниченной скоростью.</p></section>
            <section class="editor-section"><h3>Контрольные точки (<span id="editor-wp-count">0</span>)</h3><div id="editor-waypoints" class="editor-list"></div></section>
            <section class="editor-section"><h3>Препятствия (<span id="editor-obstacle-count">0</span>)</h3><div id="editor-obstacles" class="editor-list"></div></section>
          </aside>
        </div>
        <div class="editor-actions"><span class="editor-help">Файл содержит ландшафт, КТ, препятствия, настройки полёта и АКБ.</span><span id="editor-status">Готово</span></div>
      </div>`;
    document.body.appendChild(overlay);

    $("#editor-close").onclick = closeEditor;
    $("#editor-demo").onclick = () => setMission(clone(state.defaultMission));
    $("#editor-new").onclick = newMission;
    $("#editor-save").onclick = async () => {
      try { await saveMission(); } catch (error) { status(error.message, true); }
    };
    $("#editor-apply").onclick = saveAndApply;
    $("#editor-load").onclick = loadSaved;
    $("#editor-export").onclick = exportMission;
    $("#editor-import").onclick = () => $("#editor-file").click();
    $("#editor-file").onchange = importMission;
    document.querySelectorAll("[data-tool]").forEach(button => {
      button.onclick = () => {
        state.tool = button.dataset.tool;
        document.querySelectorAll("[data-tool]").forEach(item => item.classList.toggle("active", item === button));
        $("#editor-canvas").style.cursor = state.tool === "select" ? "default" : "crosshair";
      };
    });
    document.querySelectorAll(".cfg-input, #editor-name").forEach(input => {
      input.addEventListener("change", () => {
        setPath(state.mission, input.dataset.path, input.dataset.type === "number" ? Number(input.value) : input.value);
        schedulePreview();
      });
    });
    bindCanvas();
    document.addEventListener("keydown", event => {
      if (event.key === "Escape") closeEditor();
    });
  }

  /** Создаёт числовое поле настройки, связанное с путём в JSON миссии. */
  function inputField(label, path) {
    return `<div class="editor-field"><label>${label}</label><input class="cfg-input" data-path="${path}" data-type="number" type="number" step="any"></div>`;
  }

  /** Загружает текущую и демонстрационную миссии, сохранения и первый 2D-предпросмотр. */
  async function init() {
    buildUI();
    try {
      const data = await api("/api/init", null, "GET");
      state.mission = data.mission;
      state.defaultMission = data.default_mission;
      state.preview = data.scene;
      renderConfig();
      renderSaved(data.saved_missions || []);
      drawMap();
      updateSummary();
    } catch (error) {
      status(error.message, true);
    }
  }

  /** Открывает редактор, ставит воспроизведение на паузу и обновляет предпросмотр. */
  function openEditor() {
    $("#mission-editor").classList.add("open");
    window.dispatchEvent(new Event("mission-editor-open"));
    renderConfig();
    schedulePreview();
  }

  /** Скрывает редактор без удаления введённых, но ещё не применённых данных. */
  function closeEditor() {
    $("#mission-editor").classList.remove("open");
  }

  /** Заменяет редактируемую миссию и заново строит элементы управления и маршрут. */
  function setMission(mission) {
    state.mission = mission;
    state.selected = null;
    renderConfig();
    schedulePreview();
  }

  /** Создаёт простую пользовательскую карту со стартом, посадкой и пустым списком препятствий. */
  function newMission() {
    const mission = clone(state.defaultMission);
    mission.scenario = "custom";
    mission.name = "Новая карта";
    mission.terrain = { base_height_m: 100, relief_amplitude_m: 9, detail_amplitude_m: 5, slope_m_per_m: 0 };
    mission.bounds = { x_min: -300, x_max: 2500, y_min: -650, y_max: 650 };
    mission.settings.initial_soc_pct = 100;
    mission.waypoints = [
      { x: 0, y: 0, agl: 2, speed: 0, label: "Старт" },
      { x: 2000, y: 0, agl: 2, speed: 2.5, label: "Посадка" },
    ];
    mission.obstacles = [];
    setMission(mission);
  }

  /** Переносит значения JSON в поля и обновляет списки и 2D-карту. */
  function renderConfig() {
    if (!state.mission) return;
    document.querySelectorAll(".cfg-input, #editor-name").forEach(input => {
      input.value = getPath(state.mission, input.dataset.path);
    });
    renderLists();
    drawMap();
  }

  /** Отрисовывает редактируемые КТ и препятствия и назначает действия каждой строке. */
  function renderLists() {
    const mission = state.mission;
    $("#editor-wp-count").textContent = mission.waypoints.length;
    $("#editor-obstacle-count").textContent = mission.obstacles.length;
    const waypoints = $("#editor-waypoints");
    waypoints.innerHTML = mission.waypoints.map((point, index) => `
      <div class="editor-row ${state.selected?.kind === "waypoint" && state.selected.index === index ? "selected" : ""}" data-wp-row="${index}">
        <div class="editor-row-head"><strong>${index + 1}. ${esc(point.label || `КТ ${index + 1}`)}</strong>
          <button class="small" data-wp-action="up" data-index="${index}" title="Переместить выше">↑</button><button class="small" data-wp-action="down" data-index="${index}" title="Переместить ниже">↓</button>
          <button class="small" data-wp-action="delete" data-index="${index}">Удалить</button></div>
        <div class="editor-row-grid">
          ${rowInput("Название", "label", point.label, index, "wp", "text")}
          ${rowInput("X, м", "x", point.x, index, "wp")}${rowInput("Y, м", "y", point.y, index, "wp")}
          ${rowInput("AGL, м", "agl", point.agl, index, "wp")}${rowInput("V, м/с", "speed", point.speed, index, "wp")}
        </div></div>`).join("");
    waypoints.querySelectorAll("[data-wp-field]").forEach(input => {
      input.onchange = () => {
        const index = Number(input.dataset.index);
        mission.waypoints[index][input.dataset.wpField] = input.dataset.wpField === "label" ? input.value : Number(input.value);
        markCustom();
        renderLists();
        schedulePreview();
      };
    });
    waypoints.querySelectorAll("[data-wp-action]").forEach(button => {
      button.onclick = () => waypointAction(button.dataset.wpAction, Number(button.dataset.index));
    });
    waypoints.querySelectorAll("[data-wp-row]").forEach(row => {
      row.onclick = event => {
        if (event.target.closest("button,input")) return;
        selectObject("waypoint", Number(row.dataset.wpRow));
      };
    });

    const obstacles = $("#editor-obstacles");
    obstacles.innerHTML = mission.obstacles.map((obstacle, index) => `
      <div class="editor-row ${state.selected?.kind === "obstacle" && state.selected.index === index ? "selected" : ""}" data-ob-row="${index}">
        <div class="editor-row-head"><strong>#${index + 1} ${esc(obstacle.name)}</strong><button class="small" data-ob-delete="${index}">Удалить</button></div>
        <div class="editor-row-grid">
          ${rowInput("Название", "name", obstacle.name, index, "ob", "text")}
          <label>Тип<select data-ob-field="kind" data-index="${index}">${["no_fly", "vertical", "horizontal", "bridge"].map(kind => `<option value="${kind}" ${kind === obstacle.kind ? "selected" : ""}>{kindLabel(kind)}</option>`).join("")}</select></label>
          ${rowInput("X, м", "x", obstacle.x, index, "ob")}${rowInput("Y, м", "y", obstacle.y, index, "ob")}
          ${rowInput("Радиус, м", "radius_m", obstacle.radius_m, index, "ob")}${rowInput("Высота, м", "height_m", obstacle.height_m, index, "ob")}
          ${rowInput("Удлинение, %", "extra_pct", (obstacle.extra_path_fraction || 0) * 100, index, "ob")}
          <label>Сторона<select data-ob-field="side" data-index="${index}">${["auto", "left", "right"].map(side => `<option value="${side}" ${side === obstacle.side ? "selected" : ""}>${side}</option>`).join("")}</select></label>
        </div></div>`).join("");
    obstacles.querySelectorAll("[data-ob-field]").forEach(input => {
      input.onchange = () => {
        const obstacle = mission.obstacles[Number(input.dataset.index)];
        const field = input.dataset.obField;
        if (field === "extra_pct") obstacle.extra_path_fraction = Number(input.value) / 100;
        else obstacle[field] = ["name", "kind", "side"].includes(field) ? input.value : Number(input.value);
        markCustom();
        renderLists();
        schedulePreview();
      };
    });
    obstacles.querySelectorAll("[data-ob-delete]").forEach(button => {
      button.onclick = () => {
        mission.obstacles.splice(Number(button.dataset.obDelete), 1);
        state.selected = null;
        markCustom();
        renderLists();
        schedulePreview();
      };
    });
    obstacles.querySelectorAll("[data-ob-row]").forEach(row => {
      row.onclick = event => {
        if (event.target.closest("button,input,select")) return;
        selectObject("obstacle", Number(row.dataset.obRow));
      };
    });
  }

  /** Создаёт поле отдельного свойства контрольной точки или препятствия. */
  function rowInput(label, field, value, index, prefix, type = "number") {
    return `<label>${label}<input type="${type}" step="any" data-${prefix}-field="${field}" data-index="${index}" value="${esc(value ?? "")}"></label>`;
  }

  /** Возвращает русское название типа препятствия для интерфейса. */
  function kindLabel(kind) {
    return { no_fly: "Запретная зона", vertical: "Сверху", horizontal: "Горизонтально", bridge: "Мост" }[kind];
  }

  /** Удаляет КТ либо меняет её порядок и запускает новый расчёт геометрии. */
  function waypointAction(action, index) {
    const points = state.mission.waypoints;
    if (action === "delete" && points.length > 2) points.splice(index, 1);
    if (action === "up" && index > 0) [points[index - 1], points[index]] = [points[index], points[index - 1]];
    if (action === "down" && index < points.length - 1) [points[index + 1], points[index]] = [points[index], points[index + 1]];
    state.selected = null;
    markCustom();
    renderLists();
    schedulePreview();
  }

  /** Помечает изменённое демо как пользовательскую миссию, отключая жёсткие узлы ТЗ. */
  function markCustom() {
    if (state.mission.scenario === "assignment") state.mission.scenario = "custom";
  }

  /** Откладывает проверку маршрута, объединяя серию быстрых изменений в один запрос. */
  function schedulePreview() {
    clearTimeout(state.previewTimer);
    status("Пересчёт маршрута...");
    drawMap();
    state.previewTimer = setTimeout(refreshPreview, 300);
  }

  /** Проверяет маршрут на сервере и игнорирует устаревшие ответы более ранних запросов. */
  async function refreshPreview() {
    const sequence = ++state.previewSequence;
    try {
      const data = await api("/api/preview", { mission: state.mission });
      if (sequence !== state.previewSequence) return;
      state.preview = data.scene;
      updateSummary();
      drawMap();
      status("Маршрут проверен");
    } catch (error) {
      status(error.message, true);
    }
  }

  /** Показывает длину, оценку времени и фактическое удлинение каждого облёта. */
  function updateSummary() {
    if (!state.preview) return;
    $("#editor-length").textContent = `Длина: ${(state.preview.ideal_length_m / 1000).toFixed(3)} км`;
    $("#editor-time").textContent = `Оценка времени: ${state.preview.estimated_duration_min.toFixed(1)} мин`;
    const assignment = state.mission.scenario === "assignment";
    $("#editor-compliance").innerHTML = state.preview.events.length
      ? state.preview.events.map(event => `${event.number}. ${esc(event.name)}: ${event.actual_pct.toFixed(2)}%${assignment ? ` / требуется ${event.required_pct.toFixed(0)}%` : ""}`).join("<br>")
      : "Препятствий на прямых участках не найдено.";
  }

  /** Создаёт взаимные преобразования между пикселями Canvas и метрами карты. */
  function mapTransform() {
    const canvas = $("#editor-canvas");
    const bounds = state.mission.bounds;
    const pad = 28;
    const width = canvas.width - pad * 2;
    const height = canvas.height - pad * 2;
    return {
      x: x => pad + (x - bounds.x_min) / (bounds.x_max - bounds.x_min) * width,
      y: y => canvas.height - pad - (y - bounds.y_min) / (bounds.y_max - bounds.y_min) * height,
      point: (px, py) => ({
        x: bounds.x_min + (px - pad) / width * (bounds.x_max - bounds.x_min),
        y: bounds.y_min + (canvas.height - pad - py) / height * (bounds.y_max - bounds.y_min),
      }),
    };
  }

  /** Повторяет аналитическую формулу рельефа для быстрого 2D-предпросмотра без симуляции. */
  function terrainHeight(x, y) {
    const mission = state.mission;
    const terrain = mission.terrain;
    let height = terrain.base_height_m + terrain.relief_amplitude_m * Math.sin(x / 450) + terrain.detail_amplitude_m * Math.cos(y / 180) + (terrain.slope_m_per_m || 0) * x;
    if (mission.scenario === "assignment") {
      height += 16 * Math.exp(-Math.pow((x - 1200) / 120, 2) - Math.pow(y / 150, 2));
      height += 20 * Math.exp(-Math.pow((x - 1800) / 130, 2) - Math.pow(y / 170, 2));
      height += 13 * Math.exp(-Math.pow((x - 2400) / 110, 2) - Math.pow(y / 140, 2));
      height -= 28 * Math.exp(-Math.pow((x - 4800) / 105, 2) - Math.pow(y / 850, 2));
    } else {
      for (const obstacle of mission.obstacles) {
        if (obstacle.kind === "vertical") height += obstacle.height_m * .45 * Math.exp(-Math.pow((x - obstacle.x) / Math.max(obstacle.radius_m * 3, 60), 2) - Math.pow((y - obstacle.y) / Math.max(obstacle.radius_m * 3, 60), 2));
        if (obstacle.kind === "bridge") height -= 28 * Math.exp(-Math.pow((x - obstacle.x) / 105, 2) - Math.pow((y - obstacle.y) / 850, 2));
      }
    }
    return height;
  }

  /** Рисует высотную заливку, сетку, маршрут, КТ, препятствия и текущее выделение. */
  function drawMap() {
    if (!state.mission) return;
    const canvas = $("#editor-canvas");
    const ctx = canvas.getContext("2d");
    const transform = mapTransform();
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    const cellsX = 55, cellsY = 30;
    const bounds = state.mission.bounds;
    const heights = [];
    let minHeight = Infinity, maxHeight = -Infinity;
    for (let iy = 0; iy <= cellsY; iy++) {
      for (let ix = 0; ix <= cellsX; ix++) {
        const x = bounds.x_min + ix / cellsX * (bounds.x_max - bounds.x_min);
        const y = bounds.y_min + iy / cellsY * (bounds.y_max - bounds.y_min);
        const h = terrainHeight(x, y);
        heights.push(h); minHeight = Math.min(minHeight, h); maxHeight = Math.max(maxHeight, h);
      }
    }
    for (let iy = 0; iy < cellsY; iy++) {
      for (let ix = 0; ix < cellsX; ix++) {
        const h = heights[iy * (cellsX + 1) + ix];
        const t = (h - minHeight) / Math.max(maxHeight - minHeight, 1);
        ctx.fillStyle = `rgb(${Math.round(24 + t * 65)},${Math.round(65 + t * 45)},${Math.round(49 + t * 25)})`;
        const x0 = transform.x(bounds.x_min + ix / cellsX * (bounds.x_max - bounds.x_min));
        const x1 = transform.x(bounds.x_min + (ix + 1) / cellsX * (bounds.x_max - bounds.x_min));
        const y0 = transform.y(bounds.y_min + iy / cellsY * (bounds.y_max - bounds.y_min));
        const y1 = transform.y(bounds.y_min + (iy + 1) / cellsY * (bounds.y_max - bounds.y_min));
        ctx.fillRect(x0, y1, x1 - x0 + 1, y0 - y1 + 1);
      }
    }
    ctx.strokeStyle = "#94a3b822"; ctx.lineWidth = 1;
    for (let i = 0; i <= 10; i++) {
      const x = 28 + i / 10 * (canvas.width - 56);
      ctx.beginPath(); ctx.moveTo(x, 28); ctx.lineTo(x, canvas.height - 28); ctx.stroke();
    }
    for (let i = 0; i <= 6; i++) {
      const y = 28 + i / 6 * (canvas.height - 56);
      ctx.beginPath(); ctx.moveTo(28, y); ctx.lineTo(canvas.width - 28, y); ctx.stroke();
    }
    if (state.preview?.route) {
      ctx.strokeStyle = "#e0f2fe"; ctx.lineWidth = 4; ctx.globalAlpha = .8;
      ctx.beginPath();
      state.preview.route.forEach((point, index) => index ? ctx.lineTo(transform.x(point.x), transform.y(point.y)) : ctx.moveTo(transform.x(point.x), transform.y(point.y)));
      ctx.stroke();
      ctx.strokeStyle = "#0284c7"; ctx.lineWidth = 2; ctx.globalAlpha = 1; ctx.stroke();
    }
    for (const [index, obstacle] of state.mission.obstacles.entries()) {
      const x = transform.x(obstacle.x), y = transform.y(obstacle.y);
      const rx = Math.abs(transform.x(obstacle.x + obstacle.radius_m) - x);
      const ry = Math.abs(transform.y(obstacle.y + obstacle.radius_m) - y);
      const colors = { no_fly: "#ef4444", vertical: "#f59e0b", horizontal: "#38bdf8", bridge: "#c084fc" };
      ctx.strokeStyle = colors[obstacle.kind]; ctx.fillStyle = colors[obstacle.kind] + "44"; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.ellipse(x, y, Math.max(4, rx), Math.max(4, ry), 0, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
      ctx.fillStyle = "#fff"; ctx.font = "bold 12px Segoe UI"; ctx.textAlign = "center"; ctx.fillText(String(index + 1), x, y + 4);
      if (state.selected?.kind === "obstacle" && state.selected.index === index) {
        ctx.strokeStyle = "#fff"; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(x, y, Math.max(rx, ry) + 6, 0, Math.PI * 2); ctx.stroke();
      }
    }
    state.mission.waypoints.forEach((point, index) => {
      const x = transform.x(point.x), y = transform.y(point.y);
      ctx.fillStyle = index === 0 ? "#22c55e" : index === state.mission.waypoints.length - 1 ? "#eab308" : "#86efac";
      ctx.strokeStyle = state.selected?.kind === "waypoint" && state.selected.index === index ? "#fff" : "#052e16";
      ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(x, y, 8, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
      ctx.fillStyle = "#052e16"; ctx.font = "bold 10px Segoe UI"; ctx.textAlign = "center"; ctx.fillText(String(index + 1), x, y + 3.5);
    });
    ctx.fillStyle = "#e2e8f0"; ctx.font = "12px monospace"; ctx.textAlign = "left";
    ctx.fillText(`X ${bounds.x_min.toFixed(0)}…${bounds.x_max.toFixed(0)} м · Y ${bounds.y_min.toFixed(0)}…${bounds.y_max.toFixed(0)} м`, 34, 20);
  }

  /** Переводит координаты указателя в пиксели внутреннего буфера Canvas. */
  function canvasPosition(event) {
    const canvas = $("#editor-canvas");
    const rect = canvas.getBoundingClientRect();
    return { x: (event.clientX - rect.left) * canvas.width / rect.width, y: (event.clientY - rect.top) * canvas.height / rect.height };
  }

  /** Выделяет КТ или препятствие и синхронно обновляет список и карту. */
  function selectObject(kind, index) {
    state.selected = { kind, index };
    renderLists();
    drawMap();
  }

  /** Добавляет создание, выбор и перетаскивание объектов мышью или пером. */
  function bindCanvas() {
    const canvas = $("#editor-canvas");
    canvas.addEventListener("pointerdown", event => {
      const pixel = canvasPosition(event);
      const world = mapTransform().point(pixel.x, pixel.y);
      if (state.tool === "waypoint") {
        const index = state.mission.waypoints.length;
        state.mission.waypoints.push({ x: world.x, y: world.y, agl: state.mission.settings.cruise_agl_m, speed: state.mission.settings.cruise_speed_m_s, label: `КТ ${index + 1}` });
        markCustom(); selectObject("waypoint", index); schedulePreview(); return;
      }
      if (["no_fly", "vertical", "horizontal", "bridge"].includes(state.tool)) {
        const index = state.mission.obstacles.length;
        state.mission.obstacles.push({
          name: `${kindLabel(state.tool)} ${index + 1}`, kind: state.tool, x: world.x, y: world.y,
          radius_m: state.tool === "no_fly" ? 65 : 35, height_m: state.tool === "bridge" ? 35 : 40,
          deck_agl_m: 35, extra_path_fraction: state.tool === "no_fly" ? .2 : .05, side: "auto",
        });
        markCustom(); selectObject("obstacle", index); schedulePreview(); return;
      }
      const transform = mapTransform();
      let hit = null;
      state.mission.waypoints.forEach((point, index) => {
        if (Math.hypot(transform.x(point.x) - pixel.x, transform.y(point.y) - pixel.y) < 15) hit = { kind: "waypoint", index };
      });
      if (!hit) state.mission.obstacles.forEach((obstacle, index) => {
        if (Math.hypot(transform.x(obstacle.x) - pixel.x, transform.y(obstacle.y) - pixel.y) < 20) hit = { kind: "obstacle", index };
      });
      if (hit) {
        state.dragging = hit;
        canvas.setPointerCapture(event.pointerId);
        selectObject(hit.kind, hit.index);
      } else {
        state.selected = null; renderLists(); drawMap();
      }
    });
    canvas.addEventListener("pointermove", event => {
      if (!state.dragging) return;
      const pixel = canvasPosition(event);
      const world = mapTransform().point(pixel.x, pixel.y);
      const collection = state.dragging.kind === "waypoint" ? state.mission.waypoints : state.mission.obstacles;
      collection[state.dragging.index].x = world.x;
      collection[state.dragging.index].y = world.y;
      markCustom(); drawMap(); schedulePreview();
    });
    canvas.addEventListener("pointerup", () => {
      if (!state.dragging) return;
      state.dragging = null; renderLists(); schedulePreview();
    });
  }

  /** Проверяет маршрут, сохраняет JSON на сервере и обновляет список сохранений. */
  async function saveMission() {
    await refreshPreview();
    const result = await api("/api/missions/save", { mission: state.mission });
    status(`Сохранено: ${result.filename}`);
    const data = await api("/api/missions", null, "GET");
    renderSaved(data.missions);
    $("#editor-saved").value = result.filename;
  }

  /** Сохраняет карту, запускает полный предрасчёт и открывает готовую запись в 3D. */
  async function saveAndApply() {
    try {
      await saveMission();
      status("Полный расчёт симуляции перед 3D...");
      await api("/api/mission", { mission: state.mission });
      location.reload();
    } catch (error) {
      status(error.message, true);
    }
  }

  /** Заполняет выпадающий список доступных JSON-миссий. */
  function renderSaved(missions) {
    $("#editor-saved").innerHTML = '<option value="">Сохранённые миссии...</option>' + missions.map(item => `<option value="${esc(item.filename)}">${esc(item.name)}</option>`).join("");
  }

  /** Загружает выбранную карту, ждёт полный расчёт и перезагружает станцию. */
  async function loadSaved() {
    const filename = $("#editor-saved").value;
    if (!filename) return;
    try {
      status("Загрузка карты и полный расчёт симуляции...");
      await api("/api/missions/load", { filename });
      location.reload();
    } catch (error) {
      status(error.message, true);
    }
  }

  /** Скачивает редактируемую миссию как переносимый JSON-файл. */
  function exportMission() {
    const blob = new Blob([JSON.stringify(state.mission, null, 2)], { type: "application/json;charset=utf-8" });
    const link = document.createElement("a");
    link.href = URL.createObjectURL(blob);
    link.download = `${state.mission.name.replace(/[^\p{L}\p{N}_-]+/gu, "_")}.json`;
    link.click();
    setTimeout(() => URL.revokeObjectURL(link.href), 1000);
  }

  /** Читает локальный JSON, проверяет его предпросмотром и показывает ошибки импорта. */
  async function importMission(event) {
    const file = event.target.files[0];
    if (!file) return;
    try {
      const data = JSON.parse(await file.text());
      setMission(data);
      await refreshPreview();
    } catch (error) {
      status(`Импорт: ${error.message}`, true);
    }
    event.target.value = "";
  }

  if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", init);
  else init();
})();
