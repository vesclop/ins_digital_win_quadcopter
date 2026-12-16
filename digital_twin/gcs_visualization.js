(() => {
  "use strict";

  window.createFlightViewer = function createFlightViewer(data) {
    const $ = selector => document.querySelector(selector);
    const sceneData = data.scene;
    const controller = new AbortController();
    const signal = controller.signal;
    const canvas = $("#three-canvas");
    const wrap = $("#viewport-wrap");
    const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: "high-performance" });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setSize(wrap.clientWidth, wrap.clientHeight);
    renderer.setClearColor(0x07101a);

    const scene = new THREE.Scene();
    scene.fog = new THREE.FogExp2(0x0b1628, 0.00028);
    const camera = new THREE.PerspectiveCamera(54, wrap.clientWidth / Math.max(wrap.clientHeight, 1), 0.5, 16000);
    scene.add(new THREE.HemisphereLight(0x93c5fd, 0x1e293b, 0.85));
    const sun = new THREE.DirectionalLight(0xfff4d6, 1.05);
    sun.position.set(2200, 1800, 1400);
    scene.add(sun);

    const enuToThree = (x, y, z) => new THREE.Vector3(x, z, -y);
    let disposed = false;
    let active = true;
    let playing = false;
    let speedMult = 5;
    let camMode = "chase";
    let scopeMode = "err";
    let lastPkt = data.telemetry;
    let stepInFlight = false;
    const idealLength = sceneData.ideal_length_m;
    const timelineMax = Math.max(0.1, data.duration_s);
    let timelineDragging = false;
    let seekInFlight = false;
    let queuedSeekTime = null;
    let seekTimer = null;
    let simulationRevision = 0;
    let animationId = 0;
    const hist = [];
    const timeline = $("#timeline");
    timeline.max = timelineMax.toFixed(3);
    timeline.value = "0";
    $("#mission-name").textContent = sceneData.name;
    $("#sel-jump").innerHTML = '<option value="">К препятствию…</option>';
    $("#prog-track").querySelectorAll(".obs-dot").forEach(dot => dot.remove());

    function buildTerrain(t) {
      const { nx, ny, x, y, z } = t;
      const positions = new Float32Array(nx * ny * 3);
      const colors = new Float32Array(nx * ny * 3);
      let zMin = Infinity, zMax = -Infinity;
      for (const value of z) { zMin = Math.min(zMin, value); zMax = Math.max(zMax, value); }
      const color = new THREE.Color();
      for (let iy = 0; iy < ny; iy++) {
        for (let ix = 0; ix < nx; ix++) {
          const index = iy * nx + ix;
          const height = z[index];
          positions[index * 3] = x[ix];
          positions[index * 3 + 1] = height;
          positions[index * 3 + 2] = -y[iy];
          const norm = (height - zMin) / Math.max(zMax - zMin, 1);
          if (norm < 0.22) color.setRGB(0.16, 0.28 + norm, 0.22);
          else if (norm < 0.58) color.setRGB(0.18 + norm * 0.25, 0.44, 0.20);
          else if (norm < 0.82) color.setRGB(0.45, 0.40, 0.26);
          else color.setRGB(0.62, 0.56, 0.48);
          colors[index * 3] = color.r;
          colors[index * 3 + 1] = color.g;
          colors[index * 3 + 2] = color.b;
        }
      }
      const indices = [];
      for (let iy = 0; iy < ny - 1; iy++) {
        for (let ix = 0; ix < nx - 1; ix++) {
          const a = iy * nx + ix, b = a + 1, c = a + nx, d = c + 1;
          indices.push(a, b, c, b, d, c);
        }
      }
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
      geometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));
      geometry.setIndex(indices);
      geometry.computeVertexNormals();
      scene.add(new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({
        vertexColors: true, roughness: 0.9, metalness: 0.04, side: THREE.DoubleSide,
      })));
      const wire = new THREE.Mesh(geometry, new THREE.MeshBasicMaterial({
        color: 0x38bdf8, wireframe: true, transparent: true, opacity: 0.04,
      }));
      wire.position.y = 0.25;
      scene.add(wire);
    }

    function bridgePoint(obstacle, along, across, z) {
      const angle = obstacle.angle_deg * Math.PI / 180;
      const x = obstacle.x + along * Math.cos(angle) - across * Math.sin(angle);
      const y = obstacle.y + along * Math.sin(angle) + across * Math.cos(angle);
      return enuToThree(x, y, z);
    }

    function terrainHeightAt(x, y) {
      const terrain = sceneData.terrain;
      const clamp = (value, minimum, maximum) => Math.max(minimum, Math.min(maximum, value));
      const fx = clamp((x - terrain.x[0]) / (terrain.x[terrain.nx - 1] - terrain.x[0]) * (terrain.nx - 1), 0, terrain.nx - 1);
      const fy = clamp((y - terrain.y[0]) / (terrain.y[terrain.ny - 1] - terrain.y[0]) * (terrain.ny - 1), 0, terrain.ny - 1);
      const x0 = Math.floor(fx), y0 = Math.floor(fy);
      const x1 = Math.min(x0 + 1, terrain.nx - 1), y1 = Math.min(y0 + 1, terrain.ny - 1);
      const tx = fx - x0, ty = fy - y0;
      const at = (ix, iy) => terrain.z[iy * terrain.nx + ix];
      const lower = at(x0, y0) * (1 - tx) + at(x1, y0) * tx;
      const upper = at(x0, y1) * (1 - tx) + at(x1, y1) * tx;
      return lower * (1 - ty) + upper * ty;
    }

    function bridgeGroundHeight(obstacle, along, across) {
      const angle = obstacle.angle_deg * Math.PI / 180;
      const x = obstacle.x + along * Math.cos(angle) - across * Math.sin(angle);
      const y = obstacle.y + along * Math.sin(angle) + across * Math.cos(angle);
      return terrainHeightAt(x, y);
    }

    function routeFractionAt(x, y) {
      let best = 0, bestDistance = Infinity;
      sceneData.route.forEach((point, index) => {
        const distance = Math.hypot(point.x - x, point.y - y);
        if (distance < bestDistance) { bestDistance = distance; best = index; }
      });
      return best / Math.max(1, sceneData.route.length - 1);
    }

    function buildObstacles() {
      for (const obstacle of sceneData.obstacles) {
        const option = document.createElement("option");
        option.value = obstacle.number;
        option.textContent = `#${obstacle.number} ${obstacle.name}`;
        $("#sel-jump").appendChild(option);
        const dot = document.createElement("button");
        dot.className = "obs-dot" + (obstacle.kind === "bridge" ? " bridge" : obstacle.kind === "no_fly" ? " nofly" : "");
        dot.style.left = `${routeFractionAt(obstacle.x, obstacle.y) * 100}%`;
        dot.title = `#${obstacle.number} ${obstacle.name}`;
        dot.setAttribute("aria-label", `Перейти к препятствию ${obstacle.number}`);
        dot.onclick = () => jumpToObstacle(obstacle.number);
        $("#prog-track").appendChild(dot);

        if (obstacle.kind === "no_fly") {
          const height = Math.max(10, obstacle.height_m);
          const cylinder = new THREE.Mesh(
            new THREE.CylinderGeometry(obstacle.radius_m, obstacle.radius_m, height, 40, 1, true),
            new THREE.MeshBasicMaterial({ color: 0xef4444, transparent: true, opacity: 0.2, side: THREE.DoubleSide }),
          );
          cylinder.position.set(obstacle.x, obstacle.terrain_z + height / 2, -obstacle.y);
          scene.add(cylinder);
          const ring = new THREE.Mesh(
            new THREE.RingGeometry(obstacle.radius_m - 1.5, obstacle.radius_m + 1.5, 48),
            new THREE.MeshBasicMaterial({ color: 0xf87171, side: THREE.DoubleSide }),
          );
          ring.rotation.x = -Math.PI / 2;
          ring.position.set(obstacle.x, obstacle.terrain_z + 0.6, -obstacle.y);
          scene.add(ring);
        } else if (obstacle.kind === "bridge") {
          const deckY = obstacle.terrain_z + obstacle.deck_agl_m;
          const thickness = 2.6;
          const angle = obstacle.angle_deg * Math.PI / 180;
          const deck = new THREE.Mesh(
            new THREE.BoxGeometry(obstacle.length_m, thickness, obstacle.width_m),
            new THREE.MeshStandardMaterial({ color: 0x64748b, metalness: 0.65, roughness: 0.35 }),
          );
          deck.position.copy(bridgePoint(obstacle, 0, 0, deckY + thickness / 2));
          deck.rotation.y = angle;
          scene.add(deck);
          const trussMaterial = new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.7, roughness: 0.3, wireframe: true });
          for (const across of [-obstacle.width_m / 2 + 1, obstacle.width_m / 2 - 1]) {
            const truss = new THREE.Mesh(new THREE.BoxGeometry(obstacle.length_m, 11, 1.4), trussMaterial);
            truss.position.copy(bridgePoint(obstacle, 0, across, deckY + thickness + 5.5));
            truss.rotation.y = angle;
            scene.add(truss);
          }
          const pierMaterial = new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.85 });
          const addSupport = (along, across, length, width) => {
            const ground = bridgeGroundHeight(obstacle, along, across);
            const height = Math.max(0.5, deckY - ground);
            const support = new THREE.Mesh(new THREE.BoxGeometry(length, height, width), pierMaterial);
            support.position.copy(bridgePoint(obstacle, along, across, ground + height / 2));
            support.rotation.y = angle;
            scene.add(support);
          };
          for (const along of [-obstacle.length_m * 0.28, obstacle.length_m * 0.28]) {
            for (const across of [-obstacle.width_m / 2 + 8, obstacle.width_m / 2 - 8]) {
              addSupport(along, across, 10, 10);
            }
          }
          for (const along of [-obstacle.length_m / 2 + 7, obstacle.length_m / 2 - 7]) {
            addSupport(along, 0, 14, obstacle.width_m);
          }
          const magneticRing = new THREE.Mesh(
            new THREE.RingGeometry(68, 72, 48),
            new THREE.MeshBasicMaterial({ color: 0xa855f7, transparent: true, opacity: 0.4, side: THREE.DoubleSide }),
          );
          magneticRing.rotation.x = -Math.PI / 2;
          magneticRing.position.set(obstacle.x, obstacle.terrain_z + 7, -obstacle.y);
          scene.add(magneticRing);
        } else {
          const mesh = new THREE.Mesh(
            new THREE.CylinderGeometry(obstacle.radius_m * 0.45, obstacle.radius_m * 0.85, obstacle.height_m, 18),
            new THREE.MeshStandardMaterial({
              color: obstacle.kind === "vertical" ? 0xf59e0b : 0x38bdf8,
              transparent: true, opacity: 0.28, roughness: 0.6,
            }),
          );
          mesh.position.set(obstacle.x, obstacle.terrain_z + obstacle.height_m / 2, -obstacle.y);
          scene.add(mesh);
        }
      }
    }

    buildTerrain(sceneData.terrain);
    for (const water of sceneData.water || []) {
      const geometry = new THREE.PlaneGeometry(water.width_m || 280, water.length_m || 840);
      geometry.rotateX(-Math.PI / 2);
      const mesh = new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({
        color: 0x0284c7, emissive: 0x03243b, roughness: 0.25, metalness: 0.35,
        transparent: true, opacity: 0.78,
      }));
      mesh.rotation.y = (water.angle_deg || 0) * Math.PI / 180;
      mesh.position.set(water.x, water.z, -water.y);
      scene.add(mesh);
    }
    buildObstacles();

    const routePoints = sceneData.route.map(point => enuToThree(point.x, point.y, point.z));
    const routeGeometry = new THREE.BufferGeometry().setFromPoints(routePoints);
    const routeLine = new THREE.Line(routeGeometry, new THREE.LineDashedMaterial({
      color: 0x60a5fa, dashSize: 16, gapSize: 9,
    }));
    routeLine.computeLineDistances();
    scene.add(routeLine);
    const controlPointMaterial = new THREE.MeshBasicMaterial({ color: 0x86efac });
    for (const point of sceneData.control_points || []) {
      const marker = new THREE.Mesh(new THREE.SphereGeometry(3.2, 10, 8), controlPointMaterial);
      marker.position.copy(enuToThree(point.x, point.y, point.z ?? point.agl ?? 0));
      scene.add(marker);
    }

    const emergencyGroup = new THREE.Group();
    emergencyGroup.visible = false;
    scene.add(emergencyGroup);
    const emergencyData = sceneData.emergency_landing || null;
    $("#leg-emergency")?.classList.toggle("hidden", !emergencyData);
    if (emergencyData && emergencyData.spot) {
      const spot = emergencyData.spot;
      const spotPos = enuToThree(spot.x, spot.y, spot.z);
      const padRing = new THREE.Mesh(
        new THREE.RingGeometry(7.5, 10.5, 40),
        new THREE.MeshBasicMaterial({ color: 0x34d399, side: THREE.DoubleSide }),
      );
      padRing.rotation.x = -Math.PI / 2;
      padRing.position.set(spotPos.x, spotPos.y + 0.65, spotPos.z);
      emergencyGroup.add(padRing);

      const padFill = new THREE.Mesh(
        new THREE.CircleGeometry(7.5, 36),
        new THREE.MeshBasicMaterial({ color: 0x10b981, transparent: true, opacity: 0.28, side: THREE.DoubleSide }),
      );
      padFill.rotation.x = -Math.PI / 2;
      padFill.position.set(spotPos.x, spotPos.y + 0.5, spotPos.z);
      emergencyGroup.add(padFill);

      const hMaterial = new THREE.MeshBasicMaterial({ color: 0xecfdf5 });
      for (const [w, h, d, dx] of [
        [1.5, 0.3, 8.5, -2.4],
        [1.5, 0.3, 8.5, 2.4],
        [4.8, 0.3, 1.5, 0],
      ]) {
        const bar = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), hMaterial);
        bar.position.set(spotPos.x + dx, spotPos.y + 0.85, spotPos.z);
        emergencyGroup.add(bar);
      }

      const beacon = new THREE.Mesh(
        new THREE.CylinderGeometry(0.45, 0.45, 24, 12),
        new THREE.MeshBasicMaterial({ color: 0x34d399, transparent: true, opacity: 0.35 }),
      );
      beacon.position.set(spotPos.x, spotPos.y + 12.5, spotPos.z);
      emergencyGroup.add(beacon);

      if (emergencyData.path?.length >= 2) {
        const emPoints = emergencyData.path.map(point => enuToThree(point.x, point.y, point.z));
        const emGeom = new THREE.BufferGeometry().setFromPoints(emPoints);
        const emLine = new THREE.Line(
          emGeom,
          new THREE.LineDashedMaterial({ color: 0xfacc15, dashSize: 10, gapSize: 6 }),
        );
        emLine.computeLineDistances();
        emergencyGroup.add(emLine);
      }
    }

    const MAX_TRAIL = 20000;
    function createDynamicTrail(color) {
      const array = new Float32Array(MAX_TRAIL * 3);
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute("position", new THREE.BufferAttribute(array, 3));
      geometry.setDrawRange(0, 0);
      const line = new THREE.Line(geometry, new THREE.LineBasicMaterial({ color }));
      scene.add(line);
      return { array, geometry, count: 0 };
    }
    const trueTrail = createDynamicTrail(0xef4444);
    const estimatedTrail = createDynamicTrail(0x22d3ee);
    function pushTrailPoint(trail, x, y, z) {
      if (trail.count >= MAX_TRAIL) return;
      const index = trail.count * 3;
      trail.array[index] = x;
      trail.array[index + 1] = z;
      trail.array[index + 2] = -y;
      trail.count++;
      trail.geometry.setDrawRange(0, trail.count);
      trail.geometry.attributes.position.needsUpdate = true;
    }
    function clearTrails() {
      trueTrail.count = 0;
      estimatedTrail.count = 0;
      trueTrail.geometry.setDrawRange(0, 0);
      estimatedTrail.geometry.setDrawRange(0, 0);
    }

    const droneGroup = new THREE.Group();
    const droneVisual = new THREE.Group();
    droneVisual.scale.setScalar(11.5);
    droneGroup.add(droneVisual);
    droneVisual.add(new THREE.Mesh(
      new THREE.BoxGeometry(0.42, 0.11, 0.18),
      new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.45, roughness: 0.4 }),
    ));
    const gimbal = new THREE.Mesh(new THREE.SphereGeometry(0.055, 12, 12), new THREE.MeshStandardMaterial({ color: 0x0f172a, metalness: 0.8, roughness: 0.2 }));
    gimbal.position.set(0.22, -0.02, 0);
    droneVisual.add(gimbal);
    const rotors = [];
    const armMaterial = new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.5, roughness: 0.4 });
    const rotorMaterial = new THREE.MeshBasicMaterial({ color: 0xe2e8f0, transparent: true, opacity: 0.65, side: THREE.DoubleSide });
    for (const config of [
      { angle: Math.PI / 4, led: 0x22c55e }, { angle: -Math.PI / 4, led: 0xef4444 },
      { angle: 3 * Math.PI / 4, led: 0x38bdf8 }, { angle: -3 * Math.PI / 4, led: 0x38bdf8 },
    ]) {
      const cx = Math.cos(config.angle) * 0.34, cz = Math.sin(config.angle) * 0.34;
      const arm = new THREE.Mesh(new THREE.BoxGeometry(0.42, 0.03, 0.035), armMaterial);
      arm.position.set(cx * 0.55, 0.01, cz * 0.55);
      arm.rotation.y = -config.angle;
      droneVisual.add(arm);
      const led = new THREE.Mesh(new THREE.SphereGeometry(0.028, 8, 8), new THREE.MeshBasicMaterial({ color: config.led }));
      led.position.set(cx, -0.02, cz);
      droneVisual.add(led);
      const rotor = new THREE.Group();
      rotor.position.set(cx, 0.045, cz);
      rotor.add(new THREE.Mesh(new THREE.BoxGeometry(0.32, 0.008, 0.032), rotorMaterial));
      const disc = new THREE.Mesh(new THREE.RingGeometry(0.04, 0.165, 20), new THREE.MeshBasicMaterial({ color: 0x94a3b8, transparent: true, opacity: 0.22, side: THREE.DoubleSide }));
      disc.rotation.x = -Math.PI / 2;
      rotor.add(disc);
      droneVisual.add(rotor);
      rotors.push(rotor);
    }
    scene.add(droneGroup);

    const radarBeamsGroup = new THREE.Group();
    const beamMaterial = new THREE.LineBasicMaterial({ color: 0xf59e0b, transparent: true, opacity: 0.72 });
    const beamLines = [];
    for (const azimuthDegrees of [0, 120, 240]) {
      const azimuth = azimuthDegrees * Math.PI / 180;
      const elevation = 45 * Math.PI / 180;
      const direction = new THREE.Vector3(Math.sin(elevation) * Math.cos(azimuth), -Math.cos(elevation), Math.sin(elevation) * Math.sin(azimuth));
      const geometry = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), direction.clone().multiplyScalar(80)]);
      const line = new THREE.Line(geometry, beamMaterial);
      line.userData.dir = direction;
      radarBeamsGroup.add(line);
      beamLines.push(line);
    }
    droneGroup.add(radarBeamsGroup);
    const insGhost = new THREE.Mesh(new THREE.OctahedronGeometry(2.6, 0), new THREE.MeshBasicMaterial({ color: 0x22d3ee, wireframe: true }));
    scene.add(insGhost);
    const covEllipsoid = new THREE.Mesh(new THREE.SphereGeometry(1, 20, 14), new THREE.MeshBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.16, wireframe: true }));
    scene.add(covEllipsoid);
    const errorLinkGeometry = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
    scene.add(new THREE.Line(errorLinkGeometry, new THREE.LineBasicMaterial({ color: 0xfb923c })));

    const orbit = { yaw: -1.15, pitch: 0.42, dist: 165, target: new THREE.Vector3(0, 115, 0), dragging: false, lx: 0, ly: 0 };
    canvas.addEventListener("mousedown", event => {
      orbit.dragging = true; orbit.lx = event.clientX; orbit.ly = event.clientY;
    }, { signal });
    window.addEventListener("mouseup", () => { orbit.dragging = false; }, { signal });
    window.addEventListener("mousemove", event => {
      if (!orbit.dragging) return;
      const dx = event.clientX - orbit.lx, dy = event.clientY - orbit.ly;
      orbit.lx = event.clientX; orbit.ly = event.clientY;
      if (camMode !== "orbit" && camMode !== "top") setCamMode("orbit");
      orbit.yaw -= dx * 0.006;
      orbit.pitch = Math.max(0.08, Math.min(1.48, orbit.pitch + dy * 0.006));
    }, { signal });
    canvas.addEventListener("wheel", event => {
      event.preventDefault();
      orbit.dist = Math.max(25, Math.min(2800, orbit.dist * (1 + Math.sign(event.deltaY) * 0.12)));
    }, { passive: false, signal });
    function resize() {
      if (disposed) return;
      camera.aspect = wrap.clientWidth / Math.max(wrap.clientHeight, 1);
      camera.updateProjectionMatrix();
      renderer.setSize(wrap.clientWidth, wrap.clientHeight);
    }
    window.addEventListener("resize", resize, { signal });

    const pfdContext = $("#pfd-canvas").getContext("2d");
    function drawPFD(packet) {
      const ctx = pfdContext, width = 180, height = 180, cx = width / 2, cy = height / 2;
      const roll = (packet.true.roll || 0) * Math.PI / 180;
      const pitch = packet.true.pitch || 0;
      const yaw = packet.true.yaw || 0;
      const estimatedYaw = packet.est.yaw || 0;
      ctx.clearRect(0, 0, width, height);
      ctx.save();
      ctx.beginPath(); ctx.roundRect(0, 0, width, height, 8); ctx.clip();
      ctx.save();
      ctx.translate(cx, cy); ctx.rotate(-roll);
      const pitchY = pitch * 3.1;
      ctx.fillStyle = "#0e4d82"; ctx.fillRect(-180, -240 + pitchY, 360, 240);
      ctx.fillStyle = "#5c3b1e"; ctx.fillRect(-180, pitchY, 360, 240);
      ctx.strokeStyle = "white"; ctx.lineWidth = 1.6;
      ctx.beginPath(); ctx.moveTo(-180, pitchY); ctx.lineTo(180, pitchY); ctx.stroke();
      ctx.strokeStyle = "#ffffffa0"; ctx.lineWidth = 1; ctx.fillStyle = "white"; ctx.font = "9px monospace"; ctx.textAlign = "right";
      for (let degrees = -30; degrees <= 30; degrees += 10) {
        if (!degrees) continue;
        const y = pitchY - degrees * 3.1;
        ctx.beginPath(); ctx.moveTo(-22, y); ctx.lineTo(22, y); ctx.stroke();
        ctx.fillText(String(degrees), -26, y + 3);
      }
      ctx.restore();
      ctx.strokeStyle = "#facc15"; ctx.lineWidth = 2.4;
      ctx.beginPath(); ctx.moveTo(cx - 32, cy); ctx.lineTo(cx - 10, cy); ctx.lineTo(cx - 10, cy + 6); ctx.moveTo(cx + 32, cy); ctx.lineTo(cx + 10, cy); ctx.lineTo(cx + 10, cy + 6); ctx.stroke();
      ctx.fillStyle = "#facc15"; ctx.fillRect(cx - 2, cy - 2, 4, 4);
      ctx.fillStyle = "#0b1017dc"; ctx.fillRect(0, 0, width, 24);
      ctx.fillStyle = "#e7edf3"; ctx.font = "10px monospace"; ctx.textAlign = "center";
      for (let offset = -40; offset <= 40; offset += 10) {
        const heading = ((Math.round(yaw / 10) * 10 + offset) % 360 + 360) % 360;
        const difference = ((heading - yaw + 540) % 360) - 180;
        const x = cx + difference * 2.25;
        ctx.strokeStyle = "#ffffff70"; ctx.beginPath(); ctx.moveTo(x, 18); ctx.lineTo(x, 24); ctx.stroke();
        ctx.fillText({ 0: "N", 90: "E", 180: "S", 270: "W" }[heading] || String(heading), x, 14);
      }
      const estimatedDifference = ((estimatedYaw - yaw + 540) % 360) - 180;
      const estimatedX = Math.max(8, Math.min(width - 8, cx + estimatedDifference * 2.25));
      ctx.fillStyle = "#22d3ee"; ctx.beginPath(); ctx.moveTo(estimatedX, 24); ctx.lineTo(estimatedX - 4, 17); ctx.lineTo(estimatedX + 4, 17); ctx.fill();
      ctx.fillStyle = "#facc15"; ctx.beginPath(); ctx.moveTo(cx, 25); ctx.lineTo(cx - 4, 31); ctx.lineTo(cx + 4, 31); ctx.fill();
      ctx.fillStyle = "#0b1017d0"; ctx.fillRect(4, cy - 12, 42, 24); ctx.fillRect(width - 46, cy - 12, 42, 24);
      ctx.fillStyle = "#38bdf8"; ctx.font = "bold 10px monospace"; ctx.fillText((packet.true.speed || 0).toFixed(1), 25, cy + 4);
      ctx.fillStyle = "#34d399"; ctx.fillText(`${(packet.true.agl || 0).toFixed(0)}m`, width - 25, cy + 4);
      ctx.restore();
      $("#pfd-att").textContent = `R ${(packet.true.roll || 0).toFixed(1)}° · P ${(packet.true.pitch || 0).toFixed(1)}°`;
      $("#pfd-hdg").textContent = `HDG ${String(Math.round(yaw)).padStart(3, "0")}°`;
    }

    const scopeContext = $("#scope-canvas").getContext("2d");
    function drawScope() {
      const ctx = scopeContext, width = 360, height = 138;
      ctx.clearRect(0, 0, width, height);
      ctx.strokeStyle = "#94a3b824";
      for (let index = 1; index < 4; index++) {
        const y = height / 4 * index;
        ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(width, y); ctx.stroke();
      }
      if (hist.length < 2) return;
      let series = [], referenceLines = [];
      if (scopeMode === "err") series = [
        { get: item => item.nav3d, color: "#fb923c", label: "БИНС 3D" },
        { get: item => item.sig3, color: "#22d3eea0", label: "3σ EKF" },
        { get: item => item.route3d, color: "#ef4444", label: "Маршрут" },
      ];
      else if (scopeMode === "mag") {
        series = [{ get: item => item.magB, color: "#c084fc", label: "|B| мкТл" }];
        referenceLines = [{ value: 61.24 }, { value: 37.24 }];
      } else if (scopeMode === "alt") series = [
        { get: item => item.zTrue, color: "#ef4444", label: "Истина Z" },
        { get: item => item.zBaro, color: "#c084fc", label: "BMP390" },
        { get: item => item.zEst, color: "#22d3ee", label: "БИНС Z" },
      ];
      else series = [
        { get: item => item.power, color: "#fbbf24", label: "Мощность" },
        { get: item => item.speed * 10, color: "#34d399", label: "V×10" },
      ];
      let minimum = Infinity, maximum = -Infinity;
      for (const item of hist) for (const line of series) {
        minimum = Math.min(minimum, line.get(item)); maximum = Math.max(maximum, line.get(item));
      }
      for (const line of referenceLines) { minimum = Math.min(minimum, line.value); maximum = Math.max(maximum, line.value); }
      if (maximum - minimum < 1) { minimum -= 1; maximum += 1; }
      const padding = (maximum - minimum) * 0.12;
      minimum -= padding; maximum += padding;
      const mapY = value => height - 14 - (value - minimum) / (maximum - minimum) * (height - 28);
      ctx.strokeStyle = "#f87171"; ctx.setLineDash([4, 4]);
      for (const line of referenceLines) {
        const y = mapY(line.value); ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(width, y); ctx.stroke();
      }
      ctx.setLineDash([]);
      const endTime = hist[hist.length - 1].t;
      const startTime = Math.max(0, endTime - 60);
      for (const line of series) {
        ctx.strokeStyle = line.color; ctx.lineWidth = 1.6; ctx.beginPath();
        hist.forEach((item, index) => {
          const x = 4 + (item.t - startTime) / Math.max(endTime - startTime, 0.1) * (width - 8);
          const y = mapY(line.get(item));
          if (index === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
        });
        ctx.stroke();
      }
      ctx.font = "10px monospace"; ctx.fillStyle = "#94a3b5";
      ctx.fillText(maximum.toFixed(1), 5, 11); ctx.fillText(minimum.toFixed(1), 5, height - 4);
      let labelX = 60;
      for (const line of series) { ctx.fillStyle = line.color; ctx.fillText(`■ ${line.label}`, labelX, 11); labelX += 90; }
    }

    function appendEvents(events) {
      if (!events?.length) return;
      const box = $("#event-log");
      for (const event of events) {
        const item = document.createElement("div");
        item.className = `ev-item ${event.level}`;
        item.textContent = `[${formatTime(event.t)}] ${event.text}`;
        box.prepend(item);
      }
      while (box.children.length > 100) box.removeChild(box.lastChild);
    }
    function formatTime(seconds) {
      const safe = Math.max(0, Number(seconds) || 0);
      return `${String(Math.floor(safe / 60)).padStart(2, "0")}:${(safe % 60).toFixed(1).padStart(4, "0")}`;
    }
    function updateTimeline(packet) {
      timeline.max = timelineMax.toFixed(3);
      if (!timelineDragging && queuedSeekTime === null) timeline.value = Math.min(packet.t, timelineMax);
      const displayed = timelineDragging || queuedSeekTime !== null ? Number(timeline.value) : packet.t;
      $("#prog-fill").style.width = `${Math.max(0, Math.min(100, displayed / timelineMax * 100))}%`;
      $("#prog-text").textContent = `${formatTime(displayed)} / ${formatTime(timelineMax)} · ${packet.mission_stats.distance_m.toFixed(0)} / ${idealLength.toFixed(0)} м`;
      timeline.title = formatTime(Number(timeline.value));
    }

    function applyTelemetry(packet, rebuildTrail = false) {
      if (disposed) return;
      lastPkt = packet;
      const position = enuToThree(packet.true.x, packet.true.y, packet.true.z);
      droneGroup.position.copy(position);
      const rotation = packet.true.R;
      const matrix = new THREE.Matrix4();
      matrix.makeBasis(
        new THREE.Vector3(rotation[0][0], rotation[2][0], -rotation[1][0]),
        new THREE.Vector3(-rotation[0][2], -rotation[2][2], rotation[1][2]),
        new THREE.Vector3(rotation[0][1], rotation[2][1], -rotation[1][1]),
      );
      droneGroup.quaternion.setFromRotationMatrix(matrix);
      const beamLength = Math.max(8, (packet.true.agl || 10) / Math.cos(Math.PI / 4));
      beamMaterial.color.setHex(packet.sensors.radar.over_water ? 0x38bdf8 : 0xf59e0b);
      for (const line of beamLines) {
        const array = line.geometry.attributes.position.array, direction = line.userData.dir;
        array[3] = direction.x * beamLength; array[4] = direction.y * beamLength; array[5] = direction.z * beamLength;
        line.geometry.attributes.position.needsUpdate = true;
      }
      const estimatedPosition = enuToThree(packet.est.x, packet.est.y, packet.est.z);
      insGhost.position.copy(estimatedPosition);
      covEllipsoid.position.copy(estimatedPosition);
      covEllipsoid.scale.set(
        Math.max(1.2, (packet.est.sigma_x || 0.5) * 3),
        Math.max(1.2, (packet.est.sigma_z || 0.5) * 3),
        Math.max(1.2, (packet.est.sigma_y || 0.5) * 3),
      );
      const link = errorLinkGeometry.attributes.position.array;
      link[0] = position.x; link[1] = position.y; link[2] = position.z;
      link[3] = estimatedPosition.x; link[4] = estimatedPosition.y; link[5] = estimatedPosition.z;
      errorLinkGeometry.attributes.position.needsUpdate = true;
      if (rebuildTrail && packet.full_trail_true) {
        clearTrails();
        for (const point of packet.full_trail_true) pushTrailPoint(trueTrail, ...point);
        for (const point of packet.full_trail_est) pushTrailPoint(estimatedTrail, ...point);
      } else if (packet.trail_true) {
        for (const point of packet.trail_true) pushTrailPoint(trueTrail, ...point);
        for (const point of packet.trail_est) pushTrailPoint(estimatedTrail, ...point);
      }
      $("#hud-stage-label").textContent = packet.stage;
      $("#hud-clock").textContent = `T+ ${formatTime(packet.t)} · X ${packet.true.x.toFixed(0)} м · Y ${packet.true.y.toFixed(0)} м · AGL ${packet.true.agl.toFixed(1)} м`;
      const magBadge = $("#hud-mag-badge");
      if (!packet.features.magnetometer) { magBadge.className = "pill pill-info"; magBadge.textContent = "Компас отключён"; }
      else if (packet.sensors.mag.accepted) { magBadge.className = "pill pill-ok"; magBadge.textContent = "Компас принят"; }
      else { magBadge.className = "pill pill-err"; magBadge.textContent = "Компас отбракован"; }
      $("#hud-water-badge").classList.toggle("hidden", !packet.env.over_water);
      if (emergencyData) {
        emergencyGroup.visible = Boolean(
          packet.failsafe_active || packet.t >= (emergencyData.started_s ?? Infinity) - 0.1
        );
      }
      updateTimeline(packet);
      $("#sum-time").textContent = `${(packet.t / 60).toFixed(2)} мин`;
      $("#sum-distance").textContent = `${packet.mission_stats.distance_m.toFixed(0)} м`;
      $("#sum-speed").textContent = `${packet.mission_stats.max_speed_m_s.toFixed(1)} м/с`;
      $("#sum-agl").textContent = `${packet.mission_stats.min_agl.toFixed(1)} м`;
      $("#sum-energy").textContent = `${packet.battery.energy_used_wh.toFixed(2)} Вт·ч`;
      $("#sum-nav").textContent = `${packet.errors.nav_rms.toFixed(2)} м`;
      const result = $("#mission-result");
      if (packet.completed) {
        result.className = packet.failed ? "pill pill-err" : "pill pill-ok";
        result.textContent = packet.failed ? "Прервана" : "Завершена";
        result.title = packet.completion_reason;
      } else if (packet.failsafe_active) { result.className = "pill pill-err"; result.textContent = "Посадка"; }
      else { result.className = "pill pill-info"; result.textContent = packet.t > 0 ? "В полёте" : "Готова"; }

      const battery = packet.battery;
      const batteryColor = ["normal", "warning"].includes(battery.status) ? "var(--ok)" : battery.status === "reserve" ? "var(--warn)" : "var(--err)";
      $("#bat-soc").textContent = `${battery.soc_pct.toFixed(1)}%`;
      $("#bat-soc").style.color = batteryColor;
      $("#bat-fill").style.width = `${battery.soc_pct}%`;
      $("#bat-fill").style.background = batteryColor;
      $("#bat-rem").textContent = `~${battery.usable_min.toFixed(1)} мин`;
      $("#bat-v").textContent = `${battery.voltage_v.toFixed(2)} В`;
      $("#bat-a").textContent = `${battery.current_a.toFixed(1)} А`;
      $("#bat-w").textContent = `${battery.power_w.toFixed(0)} Вт`;
      $("#bat-mah").textContent = `${battery.used_mah.toFixed(0)} мА·ч`;
      $("#bat-t").textContent = `${battery.temp_c.toFixed(1)} °C`;
      $("#env-wind").textContent = `${packet.env.wind_speed.toFixed(2)} м/с`;
      $("#fl-spd").textContent = `${packet.true.speed.toFixed(2)} м/с`;
      $("#fl-z").textContent = `${packet.true.z.toFixed(1)} м`;
      $("#fl-agl").textContent = `${packet.true.agl.toFixed(1)} м`;
      $("#err-nav").textContent = `${packet.errors.nav_3d.toFixed(2)} м`;
      $("#err-rms").textContent = `${packet.errors.nav_rms.toFixed(1)} / ${packet.errors.nav_max.toFixed(1)} м`;
      $("#err-rt").textContent = `${packet.errors.route_3d.toFixed(2)} м`;
      $("#err-hdg").textContent = `${packet.errors.heading_deg >= 0 ? "+" : ""}${packet.errors.heading_deg.toFixed(2)}°`;
      const sigma = 3 * Math.hypot(packet.est.sigma_x, packet.est.sigma_y);
      $("#ekf-sig").textContent = `±${sigma.toFixed(1)} м`;
      const clearance = packet.mission_stats.bridge_clearance_m;
      $("#stat-bridge").textContent = clearance == null ? (sceneData.water?.length ? "Впереди" : "Нет моста") : `${clearance.toFixed(2)} м`;
      const safety = $("#stat-safety");
      if (packet.failed) { safety.className = "pill pill-err"; safety.textContent = "Миссия прервана"; }
      else if (packet.failsafe_active) { safety.className = "pill pill-warn"; safety.textContent = "Аварийная посадка"; }
      else if (packet.mission_stats.no_fly_violations > 0) { safety.className = "pill pill-err"; safety.textContent = `Входов: ${packet.mission_stats.no_fly_violations}`; }
      else { safety.className = "pill pill-ok"; safety.textContent = "0 нарушений"; }

      const imu = packet.sensors.imu;
      $("#imu-bias").textContent = `b_g ${packet.est.gyro_bias_deg_s.toFixed(3)}°/с · b_a ${packet.est.accel_bias_m_s2.toFixed(3)}`;
      $("#imu-val").textContent = `ω [${imu.gx.toFixed(2)}, ${imu.gy.toFixed(2)}, ${imu.gz.toFixed(2)}] °/с · f [${imu.fx.toFixed(2)}, ${imu.fy.toFixed(2)}, ${imu.fz.toFixed(2)}] м/с²`;
      const barometer = packet.sensors.baro;
      $("#baro-temp").textContent = packet.features.barometer ? `${barometer.temp_c.toFixed(1)} °C` : "Отключён";
      $("#baro-val").textContent = packet.features.barometer
        ? `H ${barometer.alt_m.toFixed(1)} м · Δ ${barometer.err_m >= 0 ? "+" : ""}${barometer.err_m.toFixed(2)} м · P ${barometer.pressure_pa.toFixed(0)} Па`
        : "Барометрическая коррекция высоты отключена";
      const magnetometer = packet.sensors.mag;
      const magneticStatus = $("#mag-status");
      magneticStatus.className = !packet.features.magnetometer ? "pill pill-info" : magnetometer.accepted ? "pill pill-ok" : "pill pill-err";
      magneticStatus.textContent = !packet.features.magnetometer ? "Отключён" : magnetometer.accepted ? "Принят" : "Отбракован";
      $("#mag-val").textContent = packet.features.magnetometer
        ? `Курс ${magnetometer.heading_deg.toFixed(1)}° · |B| ${magnetometer.field_ut.toFixed(1)} мкТл · отбраковки ${magnetometer.rejections}`
        : "Курс вычисляется гироскопом без магнитной коррекции";
      $("#mag-needle").style.left = `${Math.max(0, Math.min(98, magnetometer.field_ut))}%`;
      $("#mag-needle").style.background = magnetometer.valid ? "var(--accent)" : "var(--err)";
      const radar = packet.sensors.radar;
      const radarStatus = $("#rad-surf");
      radarStatus.className = !packet.features.doppler_radar ? "pill pill-info" : radar.over_water ? "pill pill-warn" : "pill pill-info";
      radarStatus.textContent = !packet.features.doppler_radar ? "Отключён" : radar.over_water ? "Вода · σ 0,25" : "Земля · σ 0,08";
      $("#rad-val").textContent = packet.features.doppler_radar
        ? `V ${radar.speed_m_s.toFixed(2)} м/с · |fD| ${radar.mean_freq_hz.toFixed(0)} Гц · EKF ${radar.updates} · лучи [${radar.beams.map(value => value.toFixed(1)).join(", ")}] м/с`
        : "Доплеровская коррекция скорости отключена";
      const optional = packet.sensors.opt, features = packet.features;
      const vioStates = { tracking: "работает", degraded: "деградация", lost: "потеря", recovery: "захват" };
      const vioText = features.vio
        ? `${vioStates[optional.vio_status] || optional.vio_status} ${Math.round(100 * (optional.vio_quality ?? 0))}%`
        : "отключена";
      const shoreText = optional.shoreline_active ? " · Берег: горизонт/курс/поперечная привязка" : "";
      $("#opt-val").textContent = `VIO: ${vioText}${shoreText} · РВ: ${features.radar_altimeter && optional.radar_agl_m != null ? `${optional.radar_agl_m.toFixed(1)} м` : "отключён"} · Ориентиры: ${features.landmark_correction ? `${optional.fixes_ok}/${optional.fixes_ok + optional.fixes_fail}` : "отключены"}`;
      hist.push({
        t: packet.t, nav3d: packet.errors.nav_3d, sig3: sigma, route3d: packet.errors.route_3d,
        magB: magnetometer.field_ut, zTrue: packet.true.z, zBaro: barometer.alt_m,
        zEst: packet.est.z, power: battery.power_w, speed: packet.true.speed,
      });
      while (hist.length > 1 && hist[0].t < packet.t - 60) hist.shift();
      drawPFD(packet);
      drawScope();
      if (rebuildTrail && packet.all_events) { $("#event-log").innerHTML = ""; appendEvents(packet.all_events); }
      else appendEvents(packet.events);
      if (packet.completed) { playing = false; $("#btn-play").textContent = "Повторить"; }
    }

    function setCamMode(mode) {
      camMode = mode;
      document.querySelectorAll("[data-cam]").forEach(button => button.classList.toggle("active", button.dataset.cam === mode));
      if (mode === "orbit" && lastPkt) orbit.target.copy(enuToThree(lastPkt.true.x, lastPkt.true.y, lastPkt.true.z));
    }
    document.querySelectorAll("[data-cam]").forEach(button => { button.onclick = () => setCamMode(button.dataset.cam); });
    document.querySelectorAll("[data-scope]").forEach(button => {
      button.onclick = () => {
        scopeMode = button.dataset.scope;
        document.querySelectorAll("[data-scope]").forEach(item => item.classList.toggle("active", item === button));
        drawScope();
      };
    });
    $("#sel-speed").onchange = event => { speedMult = Number(event.target.value); };
    $("#chk-ellipsoid").onchange = event => { covEllipsoid.visible = event.target.checked; };
    $("#chk-beams").onchange = event => { radarBeamsGroup.visible = event.target.checked; };
    function pause() {
      playing = false;
      $("#btn-play").textContent = lastPkt?.completed ? "Повторить" : "Старт";
    }
    function cancelPendingSeek() {
      clearTimeout(seekTimer);
      queuedSeekTime = null;
      simulationRevision++;
    }
    function previewTimeline() {
      const target = Number(timeline.value);
      $("#prog-fill").style.width = `${target / timelineMax * 100}%`;
      $("#prog-text").textContent = `${formatTime(target)} / ${formatTime(timelineMax)} · отпустите для перехода`;
    }
    function queueSeek(target) {
      if (!Number.isFinite(target)) return;
      queuedSeekTime = Math.max(0, Math.min(target, timelineMax));
      runSeekQueue();
    }
    async function runSeekQueue() {
      if (seekInFlight) return;
      seekInFlight = true;
      const revision = simulationRevision;
      $("#btn-play").disabled = true;
      try {
        while (queuedSeekTime !== null && !disposed) {
          const target = queuedSeekTime;
          queuedSeekTime = null;
          if (Math.abs(lastPkt.t - target) < 0.004) { updateTimeline(lastPkt); continue; }
          const response = await fetch("/api/seek", {
            method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ time_s: target }),
          });
          const packet = await response.json();
          if (disposed || revision !== simulationRevision) return;
          if (!response.ok || packet.error) throw new Error(packet.error || `HTTP ${response.status}`);
          hist.length = 0;
          applyTelemetry(packet, true);
        }
      } catch (error) {
        if (!disposed) appendEvents([{ t: lastPkt?.t || 0, level: "err", text: `Перемотка: ${error.message}` }]);
      } finally {
        seekInFlight = false;
        if (!disposed) { $("#btn-play").disabled = false; updateTimeline(lastPkt); }
        if (queuedSeekTime !== null && !disposed) runSeekQueue();
      }
    }
    timeline.addEventListener("pointerdown", () => { timelineDragging = true; pause(); }, { signal });
    timeline.addEventListener("input", () => {
      pause(); previewTimeline();
      if (!timelineDragging) {
        clearTimeout(seekTimer);
        seekTimer = setTimeout(() => queueSeek(Number(timeline.value)), 150);
      }
    }, { signal });
    timeline.addEventListener("change", () => {
      timelineDragging = false; clearTimeout(seekTimer); queueSeek(Number(timeline.value));
    }, { signal });
    timeline.addEventListener("pointercancel", () => { timelineDragging = false; updateTimeline(lastPkt); }, { signal });

    async function jumpToObstacle(number) {
      if (!number) return;
      cancelPendingSeek(); pause();
      const revision = simulationRevision;
      try {
        const response = await fetch("/api/jump", {
          method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ obstacle_number: Number(number) }),
        });
        const packet = await response.json();
        if (disposed || revision !== simulationRevision) return;
        if (!response.ok || packet.error) throw new Error(packet.error || `HTTP ${response.status}`);
        hist.length = 0;
        applyTelemetry(packet, true);
        $("#sel-jump").value = "";
      } catch (error) {
        appendEvents([{ t: lastPkt?.t || 0, level: "err", text: `Переход: ${error.message}` }]);
      }
    }
    const SPEED_STEPS = [1, 2, 5, 10, 25];
    async function togglePlay() {
      if (seekInFlight) return;
      if (lastPkt?.completed) { queuedSeekTime = 0; await runSeekQueue(); }
      playing = !playing;
      $("#btn-play").textContent = playing ? "Пауза" : "Старт";
    }
    function stepSpeed(delta) {
      let idx = SPEED_STEPS.indexOf(speedMult);
      if (idx === -1) idx = SPEED_STEPS.findIndex(v => v >= speedMult);
      if (idx === -1) idx = SPEED_STEPS.length - 1;
      const nextIdx = Math.max(0, Math.min(SPEED_STEPS.length - 1, idx + delta));
      speedMult = SPEED_STEPS[nextIdx];
      $("#sel-speed").value = String(speedMult);
    }

    $("#sel-jump").onchange = event => jumpToObstacle(event.target.value);
    $("#btn-play").disabled = false;
    $("#btn-play").onclick = togglePlay;
    window.addEventListener("keydown", event => {
      if (!active || event.ctrlKey || event.metaKey || event.altKey) return;
      if (["INPUT", "SELECT", "TEXTAREA"].includes(document.activeElement?.tagName)) return;
      if (event.code === "Space") {
        event.preventDefault();
        if (document.activeElement?.tagName === "BUTTON") document.activeElement.blur();
        togglePlay();
      } else if (
        event.key === "+" || event.key === "=" || event.code === "Equal" || event.code === "NumpadAdd"
      ) {
        event.preventDefault();
        stepSpeed(1);
      } else if (
        event.key === "-" || event.key === "_" || event.code === "Minus" || event.code === "NumpadSubtract"
      ) {
        event.preventDefault();
        stepSpeed(-1);
      } else if (event.key === "ArrowLeft" || event.key === "ArrowRight") {
        event.preventDefault(); pause(); queueSeek(lastPkt.t + (event.key === "ArrowRight" ? 1 : -1));
      }
    }, { signal });

    const stepInterval = setInterval(async () => {
      if (!active || !playing || stepInFlight || seekInFlight || queuedSeekTime !== null || disposed) return;
      stepInFlight = true;
      try {
        const response = await fetch("/api/step", {
          method: "POST", headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ steps: Math.max(2, Math.round(10 * speedMult)) }),
        });
        const packet = await response.json();
        if (!response.ok || packet.error) throw new Error(packet.error || `HTTP ${response.status}`);
        if (!disposed) applyTelemetry(packet);
      } catch (error) {
        if (!disposed) { pause(); appendEvents([{ t: lastPkt?.t || 0, level: "err", text: `Воспроизведение: ${error.message}` }]); }
      } finally { stepInFlight = false; }
    }, 50);

    const cameraTarget = new THREE.Vector3();
    const cameraDesired = new THREE.Vector3();
    function animate() {
      if (disposed) return;
      animationId = requestAnimationFrame(animate);
      if (!active) return;
      const spin = playing ? 0.55 + ((lastPkt?.battery?.power_w || 110) - 100) * 0.004 : 0.14;
      rotors.forEach((rotor, index) => { rotor.rotation.y += (index % 2 === 0 ? 1 : -1) * spin; });
      const position = droneGroup.position;
      if (camMode === "chase") {
        const forward = new THREE.Vector3(1, 0, 0).applyQuaternion(droneGroup.quaternion).setY(0).normalize();
        cameraDesired.copy(position).addScaledVector(forward, -42).add(new THREE.Vector3(0, 16, 0));
        camera.position.lerp(cameraDesired, 0.08);
        cameraTarget.lerp(position.clone().addScaledVector(forward, 25), 0.12);
        camera.lookAt(cameraTarget);
      } else if (camMode === "fpv") {
        const forward = new THREE.Vector3(1, 0, 0).applyQuaternion(droneGroup.quaternion);
        const up = new THREE.Vector3(0, 1, 0).applyQuaternion(droneGroup.quaternion);
        camera.position.copy(position).addScaledVector(forward, 3.2).add(new THREE.Vector3(0, -0.4, 0));
        camera.up.copy(up); camera.lookAt(position.clone().addScaledVector(forward, 90));
      } else if (camMode === "top") {
        camera.up.set(0, 1, 0);
        cameraDesired.set(position.x, position.y + 420, position.z + 12);
        camera.position.lerp(cameraDesired, 0.1); camera.lookAt(position);
      } else {
        camera.up.set(0, 1, 0); orbit.target.lerp(position, 0.06);
        const cp = Math.cos(orbit.pitch), sp = Math.sin(orbit.pitch);
        camera.position.set(
          orbit.target.x + orbit.dist * cp * Math.cos(orbit.yaw),
          orbit.target.y + orbit.dist * sp,
          orbit.target.z + orbit.dist * cp * Math.sin(orbit.yaw),
        );
        camera.lookAt(orbit.target);
      }
      renderer.render(scene, camera);
    }

    pushTrailPoint(trueTrail, lastPkt.true.x, lastPkt.true.y, lastPkt.true.z);
    pushTrailPoint(estimatedTrail, lastPkt.est.x, lastPkt.est.y, lastPkt.est.z);
    $("#event-log").innerHTML = "";
    applyTelemetry(lastPkt);
    camera.position.set(lastPkt.true.x - 45, lastPkt.true.z + 20, -lastPkt.true.y + 28);
    resize();
    animate();

    return {
      pause,
      setActive(value) { active = Boolean(value); if (active) resize(); },
      destroy() {
        disposed = true;
        pause();
        clearInterval(stepInterval);
        clearTimeout(seekTimer);
        cancelAnimationFrame(animationId);
        controller.abort();
        scene.traverse(object => {
          object.geometry?.dispose();
          if (Array.isArray(object.material)) object.material.forEach(material => material.dispose());
          else object.material?.dispose();
        });
        renderer.dispose();
        $("#prog-track").querySelectorAll(".obs-dot").forEach(dot => dot.remove());
      },
    };
  };
})();
