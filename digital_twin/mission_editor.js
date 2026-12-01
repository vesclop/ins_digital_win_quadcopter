(() => {
  "use strict";

  const state = {
    mission: null,
    defaultMission: null,
    preview: null,
    previewStale: false,
    tool: "select",
    selected: null,
    dragging: null,
    panning: null,
    previewTimer: null,
    previewRevision: 0,
    previewController: null,
    view: { zoom: 1, centerX: null, centerY: null },
    callbacks: {},
    root: null,
    resizeObserver: null,
  };
  const clone = value => JSON.parse(JSON.stringify(value));
  const $ = selector => state.root?.querySelector(selector) || document.querySelector(selector);
  const $$ = selector => [...state.root.querySelectorAll(selector)];
  const esc = value => String(value ?? "").replace(/[&<>"']/g, char => ({
    "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;"
  })[char]);

  async function api(path, body, signal) {
    const response = await fetch(path, {
      method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body), signal,
    });
    const data = await response.json();
    if (!response.ok || data.error) throw new Error(data.error || `HTTP ${response.status}`);
    return data;
  }

  function status(text, error = false) {
    const element = $("#editor-status");
    if (!element) return;
    element.textContent = text;
    element.style.color = error ? "var(--err)" : "var(--muted)";
  }

  function getPath(object, path) {
    return path.split(".").reduce((value, key) => value[key], object);
  }

  function setPath(object, path, value) {
    const keys = path.split(".");
    const last = keys.pop();
    keys.reduce((item, key) => item[key], object)[last] = value;
  }

  function inputField(label, path) {
    return `<div class="editor-field"><label>${esc(label)}</label><input class="cfg-input" data-path="${path}" type="number" step="any"></div>`;
  }

  function buildUI() {
    const style = document.createElement("style");
    style.textContent = `
      .editor-shell { background:var(--surface); border:1px solid var(--border); border-radius:11px; overflow:hidden; }
      .editor-header { display:flex; flex-wrap:wrap; align-items:center; gap:9px; padding:13px 15px; border-bottom:1px solid var(--border); }
      .editor-header h2 { margin:0; font-size:16px; }
      .editor-header input { flex:1; min-width:180px; }
      .editor-actions { display:flex; flex-wrap:wrap; gap:7px; align-items:center; padding:10px 14px; border-bottom:1px solid var(--border); background:#0e1620; }
      .editor-body { display:grid; grid-template-columns:minmax(450px,1fr) 390px; min-height:620px; }
      .editor-map-column { min-width:0; padding:12px; display:flex; flex-direction:column; gap:9px; }
      .editor-tools { display:flex; flex-wrap:wrap; gap:5px; }
      .editor-tools button.active { border-color:var(--accent); color:var(--accent); }
      .editor-canvas-wrap { position:relative; flex:1; min-height:450px; }
      #editor-canvas { width:100%; height:100%; display:block; background:#0c151e; border:1px solid var(--border); border-radius:8px; touch-action:none; }
      .editor-view-controls { position:absolute; right:10px; top:10px; display:flex; gap:4px; }
      .editor-view-controls button { padding:4px 9px; background:#111923df; }
      .editor-map-info { display:flex; flex-wrap:wrap; gap:15px; color:var(--muted); font:11px var(--mono); }
      .editor-help { color:var(--muted); font-size:11px; line-height:1.45; }
      #editor-compliance { max-height:105px; overflow:auto; font:10.5px/1.5 var(--mono); color:#a7f3d0; }
      .editor-side { min-height:0; max-height:700px; overflow-y:auto; padding:11px; border-left:1px solid var(--border); background:#0e1620; }
      .editor-section { margin-bottom:11px; padding:11px; border:1px solid var(--border); border-radius:8px; background:var(--surface); }
      .editor-section h3 { margin:0 0 9px; font-size:12px; color:#bae6fd; }
      .editor-form-grid { display:grid; grid-template-columns:repeat(3,1fr); gap:7px; }
      .editor-field label, .selected-field label { display:block; font-size:10px; color:var(--muted); margin-bottom:3px; }
      .editor-field input, .selected-field input, .selected-field select { width:100%; min-width:0; padding:5px 6px; }
      .editor-list { display:flex; flex-direction:column; gap:5px; }
      .editor-list-row { display:flex; align-items:center; gap:5px; padding:6px 7px; border:1px solid var(--border); border-radius:6px; background:var(--surface-2); cursor:pointer; }
      .editor-list-row.selected { border-color:var(--accent); }
      .editor-list-row strong { flex:1; overflow:hidden; text-overflow:ellipsis; white-space:nowrap; font-size:11px; }
      .editor-list-row button { padding:2px 6px; font-size:10px; }
      .selected-grid { display:grid; grid-template-columns:repeat(2,1fr); gap:7px; }
      .selected-field.full { grid-column:1/-1; }
      .editor-footer { display:flex; gap:12px; align-items:center; padding:9px 14px; border-top:1px solid var(--border); }
      #editor-status { margin-left:auto; text-align:right; }
      @media(max-width:1050px) { .editor-body { grid-template-columns:1fr; } .editor-side { max-height:none; border-left:0; border-top:1px solid var(--border); } .editor-canvas-wrap { height:500px; } }
      @media(max-width:650px) { .editor-body { display:block; } .editor-form-grid { grid-template-columns:repeat(2,1fr); } .editor-canvas-wrap { min-height:400px; } }
    `;
    document.head.appendChild(style);
    state.root.innerHTML = `
      <div class="editor-shell">
        <div class="editor-header"><h2>Редактор карты</h2><input id="editor-name" type="text" aria-label="Название миссии"><button id="editor-save">Сохранить миссию</button><button id="editor-export">Экспорт JSON</button></div>
        <div class="editor-actions"><button id="editor-demo">Демо по ТЗ</button><button id="editor-new">Новая карта</button><button id="editor-import">Импорт</button><input id="editor-file" type="file" accept=".json,application/json" hidden><span class="spacer"></span><span class="editor-help">Изменения проверяются без физического расчёта</span></div>
        <div class="editor-body">
          <div class="editor-map-column">
            <div class="editor-tools"><button data-tool="select" class="active">Выбор и перемещение</button><button data-tool="waypoint">+ Точка на участок</button><button data-tool="no_fly">+ Запретная зона</button><button data-tool="vertical">+ Облёт сверху</button><button data-tool="horizontal">+ Горизонтальный облёт</button><button data-tool="bridge">+ Мост</button></div>
            <div class="editor-canvas-wrap"><canvas id="editor-canvas"></canvas><div class="editor-view-controls"><button id="editor-zoom-out" title="Уменьшить">−</button><button id="editor-fit" title="Показать всю миссию">Вся карта</button><button id="editor-zoom-in" title="Увеличить">+</button></div></div>
            <div class="editor-map-info"><span id="editor-length">Длина: —</span><span id="editor-time">Оценка: —</span><span id="editor-coordinates">X — · Y —</span></div>
            <div class="editor-help">Колесо — масштаб. Перетаскивание пустого места — панорама. Инструмент «Точка на участок» вставляет точку между ближайшими существующими точками.</div>
            <div id="editor-compliance"></div>
          </div>
          <aside class="editor-side">
            <section class="editor-section"><h3>Ландшафт и полёт</h3><div class="editor-form-grid">
              ${inputField("Основание Z, м", "terrain.base_height_m")}${inputField("Волны, м", "terrain.relief_amplitude_m")}${inputField("Детали, м", "terrain.detail_amplitude_m")}
              ${inputField("Наклон, м/м", "terrain.slope_m_per_m")}${inputField("Крейсерская AGL, м", "settings.cruise_agl_m")}${inputField("Скорость, м/с", "settings.cruise_speed_m_s")}
              ${inputField("Скорость манёвра", "settings.maneuver_speed_m_s")}${inputField("Запас, м", "settings.clearance_m")}
              ${inputField("X min", "bounds.x_min")}${inputField("X max", "bounds.x_max")}${inputField("Y min", "bounds.y_min")}${inputField("Y max", "bounds.y_max")}
            </div></section>
            <section class="editor-section"><h3>Батарея и безопасность</h3><div class="editor-form-grid">${inputField("Начальный заряд, %", "settings.initial_soc_pct")}${inputField("Резерв, %", "settings.reserve_pct")}${inputField("Аварийная посадка, %", "settings.critical_soc_pct")}</div></section>
            <section class="editor-section"><h3>Выбранный объект</h3><div id="editor-selected"><span class="editor-help">Выберите точку или препятствие на карте либо в списке.</span></div></section>
            <section class="editor-section"><h3>Контрольные точки (<span id="editor-wp-count">0</span>)</h3><div id="editor-waypoints" class="editor-list"></div></section>
            <section class="editor-section"><h3>Препятствия (<span id="editor-obstacle-count">0</span>)</h3><div id="editor-obstacles" class="editor-list"></div></section>
          </aside>
        </div>
        <div class="editor-footer"><span class="editor-help">Сохраняется миссия, а не результат. Расчёт запускается на отдельной вкладке.</span><span id="editor-status">Готово</span></div>
      </div>`;
  }

  function markChanged(custom = true) {
    if (custom && state.mission.scenario === "assignment") state.mission.scenario = "custom";
    state.previewStale = true;
    state.callbacks.onMissionChange?.(state.mission);
    renderLists();
    renderSelected();
    drawMap();
    schedulePreview();
  }

  function setMission(mission) {
    state.mission = clone(mission);
    state.selected = null;
    state.preview = null;
    resetView();
    renderConfig();
    schedulePreview();
  }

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
    state.callbacks.onMissionChange?.(state.mission);
  }

  function renderConfig() {
    if (!state.mission) return;
    $$(".cfg-input").forEach(input => { input.value = getPath(state.mission, input.dataset.path); });
    $("#editor-name").value = state.mission.name;
    renderLists();
    renderSelected();
    drawMap();
  }

  function renderLists() {
    if (!state.mission) return;
    $("#editor-wp-count").textContent = state.mission.waypoints.length;
    $("#editor-obstacle-count").textContent = state.mission.obstacles.length;
    $("#editor-waypoints").innerHTML = state.mission.waypoints.map((point, index) => `
      <div class="editor-list-row ${state.selected?.kind === "waypoint" && state.selected.index === index ? "selected" : ""}" data-wp-row="${index}">
        <strong>${index + 1}. ${esc(point.label)}</strong><button data-wp-action="up" data-index="${index}" title="Выше">↑</button><button data-wp-action="down" data-index="${index}" title="Ниже">↓</button><button data-wp-action="delete" data-index="${index}" title="Удалить">×</button>
      </div>`).join("");
    $("#editor-obstacles").innerHTML = state.mission.obstacles.map((obstacle, index) => `
      <div class="editor-list-row ${state.selected?.kind === "obstacle" && state.selected.index === index ? "selected" : ""}" data-ob-row="${index}"><strong>#${index + 1} ${esc(obstacle.name)} · ${kindLabel(obstacle.kind)}</strong><button data-ob-delete="${index}" title="Удалить">×</button></div>`).join("");
    $$('[data-wp-row]').forEach(row => { row.onclick = event => { if (!event.target.closest("button")) selectObject("waypoint", Number(row.dataset.wpRow)); }; });
    $$('[data-ob-row]').forEach(row => { row.onclick = event => { if (!event.target.closest("button")) selectObject("obstacle", Number(row.dataset.obRow)); }; });
    $$('[data-wp-action]').forEach(button => { button.onclick = () => waypointAction(button.dataset.wpAction, Number(button.dataset.index)); });
    $$('[data-ob-delete]').forEach(button => {
      button.onclick = () => {
        state.mission.obstacles.splice(Number(button.dataset.obDelete), 1);
        state.selected = null;
        markChanged();
      };
    });
  }

  function selectedInput(label, field, value, type = "number", full = false) {
    return `<div class="selected-field ${full ? "full" : ""}"><label>${esc(label)}</label><input data-selected-field="${field}" type="${type}" step="any" value="${esc(value ?? "")}"></div>`;
  }

  function renderSelected() {
    const container = $("#editor-selected");
    if (!state.selected || !state.mission) {
      container.innerHTML = '<span class="editor-help">Выберите точку или препятствие на карте либо в списке.</span>';
      return;
    }
    const collection = state.selected.kind === "waypoint" ? state.mission.waypoints : state.mission.obstacles;
    const object = collection[state.selected.index];
    if (!object) { state.selected = null; renderSelected(); return; }
    let fields;
    if (state.selected.kind === "waypoint") {
      fields = selectedInput("Название", "label", object.label, "text", true) + selectedInput("X, м", "x", object.x) + selectedInput("Y, м", "y", object.y) + selectedInput("AGL, м", "agl", object.agl) + selectedInput("Скорость, м/с", "speed", object.speed);
    } else {
      fields = selectedInput("Название", "name", object.name, "text", true) + `
        <div class="selected-field full"><label>Тип</label><select data-selected-field="kind">${["no_fly", "vertical", "horizontal", "bridge"].map(kind => `<option value="${kind}" ${kind === object.kind ? "selected" : ""}>${kindLabel(kind)}</option>`).join("")}</select></div>`
        + selectedInput("X, м", "x", object.x) + selectedInput("Y, м", "y", object.y)
        + selectedInput("Радиус / радиус помех, м", "radius_m", object.radius_m)
        + (object.kind === "bridge"
          ? selectedInput("Высота нижнего пролёта AGL, м", "deck_agl_m", object.deck_agl_m) + selectedInput("Длина деки, м", "length_m", object.length_m ?? 340) + selectedInput("Ширина деки, м", "width_m", object.width_m ?? 70) + selectedInput("Поворот деки от оси X, °", "angle_deg", object.angle_deg ?? 0)
          : selectedInput("Высота препятствия, м", "height_m", object.height_m))
        + selectedInput("Требуемое удлинение, %", "extra_pct", (object.extra_path_fraction || 0) * 100)
        + `<div class="selected-field"><label>Сторона обхода</label><select data-selected-field="side">${["auto", "left", "right"].map(side => `<option value="${side}" ${side === object.side ? "selected" : ""}>${{ auto: "Авто", left: "Слева", right: "Справа" }[side]}</option>`).join("")}</select></div>`;
    }
    container.innerHTML = `<div class="selected-grid">${fields}</div>`;
    container.querySelectorAll("[data-selected-field]").forEach(input => {
      input.onchange = () => {
        const field = input.dataset.selectedField;
        if (field === "extra_pct") object.extra_path_fraction = Number(input.value) / 100;
        else object[field] = ["label", "name", "kind", "side"].includes(field) ? input.value : Number(input.value);
        if (object.kind === "bridge") {
          object.length_m ??= 340; object.width_m ??= 70; object.angle_deg ??= 0; object.deck_agl_m ??= 35;
        }
        markChanged();
      };
    });
  }

  function kindLabel(kind) {
    return { no_fly: "Запретная зона", vertical: "Сверху", horizontal: "Горизонтально", bridge: "Мост" }[kind] || kind;
  }

  function waypointAction(action, index) {
    const points = state.mission.waypoints;
    if (action === "delete" && points.length > 2) points.splice(index, 1);
    if (action === "up" && index > 0) [points[index - 1], points[index]] = [points[index], points[index - 1]];
    if (action === "down" && index < points.length - 1) [points[index + 1], points[index]] = [points[index], points[index + 1]];
    state.selected = null;
    markChanged();
  }

  function schedulePreview() {
    const revision = ++state.previewRevision;
    state.previewController?.abort();
    clearTimeout(state.previewTimer);
    state.previewStale = true;
    status("Проверка маршрута…");
    $("#editor-length").textContent = "Длина: проверка…";
    $("#editor-time").textContent = "Оценка: —";
    drawMap();
    state.previewTimer = setTimeout(() => refreshPreview(revision), 300);
  }

  async function refreshPreview(revision = ++state.previewRevision) {
    state.previewController?.abort();
    const controller = new AbortController();
    state.previewController = controller;
    try {
      const data = await api("/api/preview", { mission: state.mission }, controller.signal);
      if (revision !== state.previewRevision) return false;
      state.preview = data.scene;
      state.previewStale = false;
      updateSummary();
      drawMap();
      status("Маршрут проверен");
      state.callbacks.onPreview?.(state.mission, data.scene);
      return true;
    } catch (error) {
      if (error.name === "AbortError" || revision !== state.previewRevision) return false;
      state.previewStale = true;
      status(error.message, true);
      drawMap();
      state.callbacks.onError?.(error.message);
      return false;
    }
  }

  function updateSummary() {
    if (!state.preview) return;
    $("#editor-length").textContent = `Длина: ${(state.preview.ideal_length_m / 1000).toFixed(3)} км`;
    $("#editor-time").textContent = `Оценка: ${state.preview.estimated_duration_min.toFixed(1)} мин`;
    $("#editor-compliance").innerHTML = state.preview.events.length
      ? state.preview.events.map(event => `${event.number}. ${esc(event.name)}: геометрия ${event.actual_pct.toFixed(2)}% / требуется ${event.required_pct.toFixed(2)}%`).join("<br>")
      : "Препятствий на прямых участках не найдено.";
  }

  function resetView() {
    if (!state.mission) return;
    state.view.zoom = 1;
    state.view.centerX = (state.mission.bounds.x_min + state.mission.bounds.x_max) / 2;
    state.view.centerY = (state.mission.bounds.y_min + state.mission.bounds.y_max) / 2;
    drawMap();
  }

  function mapTransform() {
    const canvas = $("#editor-canvas");
    const bounds = state.mission.bounds;
    const padding = 42;
    const baseScale = Math.min((canvas.width - padding * 2) / (bounds.x_max - bounds.x_min), (canvas.height - padding * 2) / (bounds.y_max - bounds.y_min));
    const scale = Math.max(0.0001, baseScale * state.view.zoom);
    return {
      scale,
      x: x => canvas.width / 2 + (x - state.view.centerX) * scale,
      y: y => canvas.height / 2 - (y - state.view.centerY) * scale,
      point: (px, py) => ({ x: state.view.centerX + (px - canvas.width / 2) / scale, y: state.view.centerY - (py - canvas.height / 2) / scale }),
    };
  }

  function polygonPoints(cx, cy, length, width, angleDegrees) {
    const angle = angleDegrees * Math.PI / 180;
    const points = [];
    for (const [along, across] of [[-length / 2, -width / 2], [length / 2, -width / 2], [length / 2, width / 2], [-length / 2, width / 2]]) {
      points.push({ x: cx + along * Math.cos(angle) - across * Math.sin(angle), y: cy + along * Math.sin(angle) + across * Math.cos(angle) });
    }
    return points;
  }

  function drawPolygon(points, transform, fill, stroke) {
    const ctx = $("#editor-canvas").getContext("2d");
    ctx.beginPath();
    points.forEach((point, index) => index ? ctx.lineTo(transform.x(point.x), transform.y(point.y)) : ctx.moveTo(transform.x(point.x), transform.y(point.y)));
    ctx.closePath();
    if (fill) { ctx.fillStyle = fill; ctx.fill(); }
    if (stroke) { ctx.strokeStyle = stroke; ctx.stroke(); }
  }

  function drawMap() {
    if (!state.mission || !$("#editor-canvas")) return;
    const canvas = $("#editor-canvas");
    const ctx = canvas.getContext("2d");
    const transform = mapTransform();
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = "#0c151e"; ctx.fillRect(0, 0, canvas.width, canvas.height);
    const terrain = state.preview?.terrain;
    if (terrain) {
      let minimum = Infinity, maximum = -Infinity;
      for (const height of terrain.z) { minimum = Math.min(minimum, height); maximum = Math.max(maximum, height); }
      for (let iy = 0; iy < terrain.ny - 1; iy++) {
        for (let ix = 0; ix < terrain.nx - 1; ix++) {
          const height = terrain.z[iy * terrain.nx + ix];
          const ratio = (height - minimum) / Math.max(maximum - minimum, 1);
          const x0 = transform.x(terrain.x[ix]), x1 = transform.x(terrain.x[ix + 1]);
          const y0 = transform.y(terrain.y[iy]), y1 = transform.y(terrain.y[iy + 1]);
          ctx.fillStyle = `rgb(${Math.round(21 + ratio * 45)},${Math.round(52 + ratio * 45)},${Math.round(43 + ratio * 25)})`;
          ctx.fillRect(x0, y1, x1 - x0 + 1, y0 - y1 + 1);
        }
      }
    }
    ctx.strokeStyle = "#94a3b822"; ctx.fillStyle = "#94a3b8"; ctx.lineWidth = 1; ctx.font = "10px monospace"; ctx.textAlign = "left";
    for (let index = 0; index <= 8; index++) {
      const px = canvas.width * index / 8;
      const world = transform.point(px, 0);
      ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, canvas.height); ctx.stroke();
      if (index < 8) ctx.fillText(`${world.x.toFixed(0)} м`, px + 4, canvas.height - 7);
    }
    for (let index = 0; index <= 6; index++) {
      const py = canvas.height * index / 6;
      const world = transform.point(0, py);
      ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(canvas.width, py); ctx.stroke();
      if (index > 0) ctx.fillText(`Y ${world.y.toFixed(0)}`, 5, py - 5);
    }
    for (const obstacle of state.mission.obstacles.filter(item => item.kind === "bridge")) {
      drawPolygon(polygonPoints(obstacle.x, obstacle.y, 280, 840, obstacle.angle_deg || 0), transform, "#0284c733", "#38bdf855");
    }
    if (state.preview?.route && !state.previewStale) {
      ctx.strokeStyle = "#e0f2fe"; ctx.lineWidth = 4; ctx.globalAlpha = .65; ctx.beginPath();
      state.preview.route.forEach((point, index) => index ? ctx.lineTo(transform.x(point.x), transform.y(point.y)) : ctx.moveTo(transform.x(point.x), transform.y(point.y)));
      ctx.stroke();
      ctx.strokeStyle = "#38bdf8"; ctx.lineWidth = 2; ctx.globalAlpha = 1; ctx.stroke();
    }
    for (const [index, obstacle] of state.mission.obstacles.entries()) {
      const x = transform.x(obstacle.x), y = transform.y(obstacle.y);
      const colors = { no_fly: "#ef4444", vertical: "#f59e0b", horizontal: "#38bdf8", bridge: "#c084fc" };
      ctx.lineWidth = state.selected?.kind === "obstacle" && state.selected.index === index ? 3 : 2;
      if (obstacle.kind === "bridge") {
        drawPolygon(polygonPoints(obstacle.x, obstacle.y, obstacle.length_m ?? 340, obstacle.width_m ?? 70, obstacle.angle_deg || 0), transform, "#c084fc33", colors.bridge);
      } else {
        ctx.strokeStyle = colors[obstacle.kind]; ctx.fillStyle = colors[obstacle.kind] + "33"; ctx.beginPath();
        ctx.arc(x, y, Math.max(5, obstacle.radius_m * transform.scale), 0, Math.PI * 2); ctx.fill(); ctx.stroke();
      }
      ctx.fillStyle = "white"; ctx.font = "bold 11px Segoe UI"; ctx.textAlign = "center"; ctx.fillText(String(index + 1), x, y + 4);
    }
    state.mission.waypoints.forEach((point, index) => {
      const x = transform.x(point.x), y = transform.y(point.y);
      ctx.fillStyle = index === 0 ? "#34d399" : index === state.mission.waypoints.length - 1 ? "#fbbf24" : "#86efac";
      ctx.strokeStyle = state.selected?.kind === "waypoint" && state.selected.index === index ? "white" : "#052e16";
      ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(x, y, 8, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
      ctx.fillStyle = "#052e16"; ctx.font = "bold 10px Segoe UI"; ctx.textAlign = "center"; ctx.fillText(String(index + 1), x, y + 3.5);
    });
    ctx.textAlign = "left"; ctx.fillStyle = "#e7edf3"; ctx.font = "11px monospace";
    ctx.fillText(`Масштаб ${state.view.zoom.toFixed(1)}×`, 10, 18);
  }

  function canvasPosition(event) {
    const canvas = $("#editor-canvas"), rect = canvas.getBoundingClientRect();
    return { x: (event.clientX - rect.left) * canvas.width / rect.width, y: (event.clientY - rect.top) * canvas.height / rect.height };
  }

  function selectObject(kind, index) {
    state.selected = { kind, index };
    renderLists(); renderSelected(); drawMap();
  }

  function nearestWaypointSegment(world) {
    const transform = mapTransform();
    let best = { index: state.mission.waypoints.length - 1, distance: Infinity };
    for (let index = 0; index < state.mission.waypoints.length - 1; index++) {
      const a = state.mission.waypoints[index], b = state.mission.waypoints[index + 1];
      const ax = transform.x(a.x), ay = transform.y(a.y), bx = transform.x(b.x), by = transform.y(b.y);
      const px = transform.x(world.x), py = transform.y(world.y);
      const length = (bx - ax) ** 2 + (by - ay) ** 2;
      const ratio = length ? Math.max(0, Math.min(1, ((px - ax) * (bx - ax) + (py - ay) * (by - ay)) / length)) : 0;
      const distance = Math.hypot(px - (ax + ratio * (bx - ax)), py - (ay + ratio * (by - ay)));
      if (distance < best.distance) best = { index: index + 1, distance };
    }
    return best.index;
  }

  function zoomAt(factor, pixel) {
    const transform = mapTransform();
    const before = transform.point(pixel.x, pixel.y);
    state.view.zoom = Math.max(0.5, Math.min(20, state.view.zoom * factor));
    const after = mapTransform().point(pixel.x, pixel.y);
    state.view.centerX += before.x - after.x;
    state.view.centerY += before.y - after.y;
    drawMap();
  }

  function bindCanvas() {
    const canvas = $("#editor-canvas");
    canvas.addEventListener("pointerdown", event => {
      const pixel = canvasPosition(event), world = mapTransform().point(pixel.x, pixel.y);
      canvas.setPointerCapture(event.pointerId);
      if (state.tool === "waypoint") {
        const index = nearestWaypointSegment(world);
        state.mission.waypoints.splice(index, 0, { x: world.x, y: world.y, agl: state.mission.settings.cruise_agl_m, speed: state.mission.settings.cruise_speed_m_s, label: `КТ ${index + 1}` });
        state.selected = { kind: "waypoint", index };
        markChanged();
        return;
      }
      if (["no_fly", "vertical", "horizontal", "bridge"].includes(state.tool)) {
        const index = state.mission.obstacles.length;
        state.mission.obstacles.push({
          name: `${kindLabel(state.tool)} ${index + 1}`, kind: state.tool, x: world.x, y: world.y,
          radius_m: state.tool === "no_fly" ? 65 : 35,
          height_m: { no_fly: 130, vertical: 70, horizontal: 110, bridge: 45 }[state.tool],
          deck_agl_m: 45, length_m: 340, width_m: 70, angle_deg: 90,
          extra_path_fraction: state.tool === "no_fly" ? .2 : .05, side: "auto",
        });
        state.selected = { kind: "obstacle", index };
        markChanged();
        return;
      }
      const transform = mapTransform();
      let hit = null;
      state.mission.waypoints.forEach((point, index) => {
        if (Math.hypot(transform.x(point.x) - pixel.x, transform.y(point.y) - pixel.y) < 15) hit = { kind: "waypoint", index };
      });
      if (!hit) state.mission.obstacles.forEach((obstacle, index) => {
        const radius = obstacle.kind === "bridge" ? Math.max(20, obstacle.width_m * transform.scale / 2) : Math.max(15, obstacle.radius_m * transform.scale);
        if (Math.hypot(transform.x(obstacle.x) - pixel.x, transform.y(obstacle.y) - pixel.y) < radius) hit = { kind: "obstacle", index };
      });
      if (hit) {
        state.dragging = hit;
        selectObject(hit.kind, hit.index);
      } else {
        state.selected = null;
        state.panning = { pixel, centerX: state.view.centerX, centerY: state.view.centerY };
        renderLists(); renderSelected(); drawMap();
      }
    });
    canvas.addEventListener("pointermove", event => {
      const pixel = canvasPosition(event), world = mapTransform().point(pixel.x, pixel.y);
      $("#editor-coordinates").textContent = `X ${world.x.toFixed(1)} м · Y ${world.y.toFixed(1)} м`;
      if (state.dragging) {
        const collection = state.dragging.kind === "waypoint" ? state.mission.waypoints : state.mission.obstacles;
        collection[state.dragging.index].x = world.x;
        collection[state.dragging.index].y = world.y;
        if (state.mission.scenario === "assignment") state.mission.scenario = "custom";
        state.preview = null;
        state.callbacks.onMissionChange?.(state.mission);
        schedulePreview();
      } else if (state.panning) {
        const transform = mapTransform();
        state.view.centerX = state.panning.centerX - (pixel.x - state.panning.pixel.x) / transform.scale;
        state.view.centerY = state.panning.centerY + (pixel.y - state.panning.pixel.y) / transform.scale;
        drawMap();
      }
    });
    const finishPointer = () => {
      if (state.dragging) markChanged();
      state.dragging = null;
      state.panning = null;
    };
    canvas.addEventListener("pointerup", finishPointer);
    canvas.addEventListener("pointercancel", finishPointer);
    canvas.addEventListener("wheel", event => {
      event.preventDefault();
      zoomAt(event.deltaY < 0 ? 1.2 : 1 / 1.2, canvasPosition(event));
    }, { passive: false });
  }

  function bindEvents() {
    $$("[data-tool]").forEach(button => {
      button.onclick = () => {
        state.tool = button.dataset.tool;
        $$("[data-tool]").forEach(item => item.classList.toggle("active", item === button));
        $("#editor-canvas").style.cursor = state.tool === "select" ? "grab" : "crosshair";
      };
    });
    $$(".cfg-input").forEach(input => {
      input.addEventListener("change", () => {
        setPath(state.mission, input.dataset.path, Number(input.value));
        markChanged();
      });
    });
    $("#editor-name").addEventListener("change", () => { state.mission.name = $("#editor-name").value; markChanged(false); });
    $("#editor-demo").onclick = () => { setMission(clone(state.defaultMission)); state.callbacks.onMissionChange?.(state.mission); };
    $("#editor-new").onclick = newMission;
    $("#editor-import").onclick = importDialog;
    $("#editor-file").onchange = importMission;
    $("#editor-export").onclick = exportMission;
    $("#editor-save").onclick = saveMission;
    $("#editor-fit").onclick = resetView;
    $("#editor-zoom-in").onclick = () => zoomAt(1.25, { x: $("#editor-canvas").width / 2, y: $("#editor-canvas").height / 2 });
    $("#editor-zoom-out").onclick = () => zoomAt(.8, { x: $("#editor-canvas").width / 2, y: $("#editor-canvas").height / 2 });
    bindCanvas();
    const resize = () => {
      const canvas = $("#editor-canvas"), rect = canvas.getBoundingClientRect();
      if (!rect.width || !rect.height) return;
      canvas.width = Math.round(rect.width);
      canvas.height = Math.round(rect.height);
      drawMap();
    };
    state.resizeObserver = new ResizeObserver(resize);
    state.resizeObserver.observe($("#editor-canvas"));
    resize();
  }

  async function saveMission() {
    status("Проверка перед сохранением…");
    const valid = await refreshPreview();
    if (!valid) { status("Исправьте ошибки перед сохранением", true); return; }
    try {
      const result = await api("/api/missions/save", { mission: state.mission });
      status(`Сохранено: ${result.filename}`);
      await state.callbacks.onSaved?.(result);
    } catch (error) { status(error.message, true); state.callbacks.onError?.(error.message); }
  }

  function exportMission() {
    if (!state.mission) return;
    const blob = new Blob([JSON.stringify(state.mission, null, 2)], { type: "application/json;charset=utf-8" });
    const link = document.createElement("a");
    link.href = URL.createObjectURL(blob);
    link.download = `${state.mission.name.replace(/[^\p{L}\p{N}_-]+/gu, "_")}.json`;
    link.click();
    setTimeout(() => URL.revokeObjectURL(link.href), 1000);
  }

  function importDialog() { $("#editor-file").click(); }

  async function importMission(event) {
    const file = event.target.files[0];
    if (!file) return;
    try {
      const data = JSON.parse(await file.text());
      setMission(data);
      state.callbacks.onMissionChange?.(state.mission);
      if (!await refreshPreview()) throw new Error("Импортированная миссия не прошла проверку");
    } catch (error) {
      status(`Импорт: ${error.message}`, true);
      state.callbacks.onError?.(error.message);
    }
    event.target.value = "";
  }

  window.MissionEditor = {
    init(options) {
      state.root = options.root;
      state.defaultMission = clone(options.defaultMission);
      state.callbacks = options;
      buildUI();
      bindEvents();
    },
    setMission,
    newMission,
    importDialog,
    getMission: () => clone(state.mission),
  };
})();
