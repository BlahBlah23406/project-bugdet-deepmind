// Holo Lab: full-screen 3D view of the arm, entered from the dashboard header (or #holo in the URL).
// Shows the live pose from `st` telemetry and a target pose ("ghost") that you set with the joint sliders
// or by clicking a point in space (solved with ArmKinematics.ik). Moves go to the arm as G / GW / GC through
// the dashboard's own connection, so the view and the dashboard share one serial port.
// Pieces: arm3d-kinematics.js (maths), holo/arm-model.js (CAD-style arm), holo/holo-fx.js (hologram look).
(function () {
  'use strict';

  const view = document.getElementById('holo');
  if (!view) return;
  const $ = id => document.getElementById(id);
  const K = window.ArmKinematics;
  const bridge = window.ArmDashboardBridge;
  const statusEl = $('holoStatus');

  const STORE_KEY = 'holo.params.v1';
  const PREVIEW_DEG_PER_SEC = 60; // how fast the arm animates when no board is connected
  const BOOT_MS = 1400;

  const JOINTS = [
    // Order follows the arm from the base up. There is no base rotation: j5 (`o`) rolls the wrist end of the forearm.
    { key: 'p', label: 'Shoulder pitch', hint: 'A / D' },
    { key: 'r', label: 'Shoulder roll', hint: 'W / S' },
    { key: 'l', label: 'Elbow', hint: 'R / F' },
    { key: 'o', label: 'Forearm roll', hint: 'T / G' },
    { key: 'w', label: 'Wrist', hint: 'Y / H' },
    { key: 'c', label: 'Claw', hint: '0 = open' }
  ];

  // Editable geometry: lengths (mm) plus each joint's direction and zero, saved per browser.
  const DIM_FIELDS = [
    ['baseHeight', 'Floor → shoulder', 'mm'], ['upperArm', 'Shoulder → elbow', 'mm'],
    ['forearm', 'Elbow → wrist', 'mm'], ['tool', 'Wrist → grip', 'mm'],
    ['pitchSign', 'Pitch dir', '±1'], ['pitchZero', 'Pitch zero', '°'],
    ['rollSign', 'Roll dir', '±1'], ['rollZero', 'Roll zero', '°'],
    ['liftSign', 'Elbow dir', '±1'], ['liftZero', 'Elbow zero', '°'],
    ['rotSign', 'Forearm roll dir', '±1'], ['rotZero', 'Forearm roll zero', '°'],
    ['wristSign', 'Wrist dir', '±1'], ['wristZero', 'Wrist straight', '°']
  ];

  if (!K || !bridge) {
    statusEl.textContent = 'Kinematics failed to load (dashboard/arm3d-kinematics.js).';
    return;
  }

  function loadParams() {
    try {
      return K.mergeParams(JSON.parse(localStorage.getItem(STORE_KEY) || 'null') || {});
    } catch (_) {
      return K.mergeParams({});
    }
  }
  function saveParams() {
    try { localStorage.setItem(STORE_KEY, JSON.stringify(params)); } catch (_) { /* private window */ }
  }

  let params = loadParams();
  const home = () => ({ o: 0, p: 0, r: 0, l: 0, w: params.wristZero, c: 0 });
  const target = home();
  const preview = home(); // stands in for the arm when nothing is connected
  const shown = home(); // smoothed pose drawn as the live arm
  let point = null; // { x, y, z } target for the claw grip point
  let pointResult = null;
  let pickHeight = 0; // the horizontal plane that clicks land on (0 = floor)
  let lastSendMs = 0;
  let awaitingArrival = false;

  const connected = () => bridge.getState().connected;
  const live = () => (connected() ? bridge.getState().st : preview);
  const pick = st => ({
    o: Number(st.o) || 0, p: Number(st.p) || 0, r: Number(st.r) || 0, l: Number(st.l) || 0,
    w: Number(st.w ?? params.wristZero), c: Number(st.c) || 0
  });

  // ---------------------------------------------------------------------------
  // Limits: kinematic defaults, narrowed by whatever the firmware has configured.
  function intersect(a, b) {
    return [Math.max(a[0], b[0]), Math.min(a[1], b[1])];
  }
  function limits() {
    const lim = {};
    Object.keys(params.limits).forEach(k => { lim[k] = params.limits[k].slice(); });
    const cfg = bridge.getState().cfg;
    if (Array.isArray(cfg.lim) && cfg.lim.length === 4) {
      lim.p = intersect(lim.p, [cfg.lim[0], cfg.lim[1]]);
      lim.r = intersect(lim.r, [cfg.lim[2], cfg.lim[3]]);
    }
    lim.w = intersect(lim.w, [Number(cfg.wmin ?? 0), Number(cfg.wmax ?? 300)]);
    lim.c = [Number(cfg.cmin ?? 0), Number(cfg.cmax ?? 180)];
    return lim;
  }
  function solveParams() {
    const lim = limits();
    delete lim.c;
    return { ...params, limits: lim };
  }

  function setStatus(text, kind = '') {
    statusEl.textContent = text;
    statusEl.classList.toggle('ok', kind === 'ok');
    statusEl.classList.toggle('err', kind === 'err');
  }

  // ---------------------------------------------------------------------------
  // Joint rows
  const jointRows = {};
  JOINTS.forEach(j => {
    const row = document.createElement('div');
    row.className = 'holo-joint';
    row.dataset.joint = j.key;
    row.innerHTML =
      `<div class="holo-joint-head">` +
      `<span class="holo-joint-name">${j.label} <span class="holo-joint-key">${j.hint}</span></span>` +
      `<span class="holo-joint-val"><input type="number" class="holo-num" step="0.5" aria-label="${j.label} target">` +
      `<span class="holo-joint-live"></span></span></div>` +
      `<input type="range" class="holo-range" step="0.5" aria-label="${j.label}">`;
    const num = row.querySelector('.holo-num');
    const range = row.querySelector('.holo-range');
    const onInput = value => {
      target[j.key] = Number(value);
      point = null;
      pointResult = null;
      syncControls();
    };
    range.addEventListener('input', () => onInput(range.value));
    num.addEventListener('input', () => { if (num.value !== '' && Number.isFinite(Number(num.value))) onInput(num.value); });
    // Release / Enter commits the move
    range.addEventListener('change', autoSend);
    num.addEventListener('change', autoSend);
    $('holoJoints').appendChild(row);
    jointRows[j.key] = { num, range, liveEl: row.querySelector('.holo-joint-live') };
  });

  function syncControls() {
    const lim = limits();
    JOINTS.forEach(j => {
      const row = jointRows[j.key];
      const [lo, hi] = lim[j.key];
      row.range.min = row.num.min = lo;
      row.range.max = row.num.max = hi;
      target[j.key] = Math.min(hi, Math.max(lo, target[j.key]));
      if (document.activeElement !== row.range) row.range.value = target[j.key];
      if (document.activeElement !== row.num) row.num.value = Number(target[j.key]).toFixed(1);
    });
    if (point) {
      ['X', 'Y', 'Z'].forEach(a => {
        const inp = $('holoPt' + a);
        if (document.activeElement !== inp) inp.value = Math.round(point[a.toLowerCase()]);
      });
    }
    if (document.activeElement !== $('holoHeight')) $('holoHeight').value = Math.round(pickHeight);
    $('holoHeightVal').textContent = `${Math.round(pickHeight)} mm`;
  }

  // ---------------------------------------------------------------------------
  // Point to move
  // Footprint of the base box (mm, half-width) and its height: the grip point can't go in there
  const BASE_HALF = 125;
  const BASE_TOP = 75;

  function solvePoint() {
    if (!point) return;
    awaitingArrival = false;
    if (Math.abs(point.x) < BASE_HALF && Math.abs(point.y) < BASE_HALF && point.z < BASE_TOP) {
      pointResult = { ok: false, reason: 'That point is inside the robot base' };
      setStatus(pointResult.reason, 'err');
      syncControls();
      return;
    }
    const sel = $('holoApproach').value;
    const approach = sel === 'auto' ? 'auto' : Number(sel);
    pointResult = K.ik(point, solveParams(), { approach, current: pick(live()) });
    if (pointResult.ok) {
      Object.assign(target, pointResult.joints);
      const below = point.z < 0 ? ` · ${Math.abs(Math.round(point.z))} mm below floor (arm must overhang the bench edge here)` : '';
      setStatus(`Target locked${below} · claw ${Math.round(pointResult.approach)}° from level`, 'ok');
    } else {
      setStatus(pointResult.reason, 'err');
    }
    syncControls();
  }

  function setPoint(x, y, z) {
    point = { x, y, z };
    solvePoint();
  }

  function readPointInputs() {
    const v = ['X', 'Y', 'Z'].map(a => Number($('holoPt' + a).value));
    if ($('holoPtX').value === '' || !v.every(Number.isFinite)) return false;
    pickHeight = v[2];
    setPoint(v[0], v[1], v[2]);
    return true;
  }

  // ---------------------------------------------------------------------------
  // Sending
  function autoSend() {
    if ($('holoAutoSend').checked) sendTarget();
  }

  function sendTarget() {
    awaitingArrival = false; // a newer target (or refusal) replaces any pending arrival message
    if (point && pointResult && !pointResult.ok) {
      setStatus(`Not sent: ${pointResult.reason}`, 'err');
      return;
    }
    if (!connected()) {
      setStatus('Preview only · connect the arm or start the simulator to move it');
      return;
    }
    const st = bridge.getState().st;
    // Drivers first: turning them off also clears trust, and they're the first thing to fix
    if (!st.en) {
      setStatus('Not sent: drivers are off · press Drivers on', 'err');
      return;
    }
    if (!st.tr) {
      setStatus('Not sent: position not trusted · put the arm at its zero pose and press Zero (Z) on the dashboard', 'err');
      return;
    }
    const f = v => Number(v).toFixed(1);
    bridge.send(`G ${f(target.p)} ${f(target.r)} ${f(target.l)} ${f(target.o)}`);
    if (Math.abs(target.w - st.w) > 0.2) bridge.send(`GW ${f(target.w)}`);
    if (Math.abs(target.c - st.c) > 0.2) bridge.send(`GC ${f(target.c)}`);
    lastSendMs = Date.now();
    awaitingArrival = true;
    setStatus('Executing move…', 'ok');
  }

  bridge.subscribe(obj => {
    if (obj.t === 'err' && Date.now() - lastSendMs < 2000) {
      awaitingArrival = false;
      setStatus(`Arm refused: ${obj.s}`, 'err');
    }
    // st.mv can still read 0 just after G, so give the move a moment to start
    if (obj.t === 'st' && awaitingArrival && !obj.mv && Date.now() - lastSendMs > 600) {
      awaitingArrival = false;
      const off = ['o', 'p', 'r', 'l'].reduce((m, k) => Math.max(m, Math.abs((Number(obj[k]) || 0) - target[k])), 0);
      if (off > 1) setStatus(`Stopped ${off.toFixed(1)}° short of the target`, 'err');
      else setStatus('On target', 'ok');
    }
    if (obj.t === 'cfg') syncControls();
  });

  // ---------------------------------------------------------------------------
  // Calibration panel
  DIM_FIELDS.forEach(([key, label, unit]) => {
    const lab = document.createElement('label');
    const step = unit === 'mm' ? 1 : (unit === '±1' ? 2 : 0.5);
    lab.innerHTML = `<span>${label} <small>${unit}</small></span><input type="number" class="holo-num" step="${step}" data-key="${key}">`;
    $('holoDims').appendChild(lab);
  });
  function fillDims() {
    $('holoDims').querySelectorAll('input').forEach(inp => { inp.value = params[inp.dataset.key]; });
  }
  $('holoDims').addEventListener('change', e => {
    const key = e.target.dataset.key;
    let v = Number(e.target.value);
    if (!key || !Number.isFinite(v)) return;
    const unit = DIM_FIELDS.find(d => d[0] === key)[2];
    if (unit === '±1') v = v < 0 ? -1 : 1;
    if (unit === 'mm') v = Math.max(10, v);
    params[key] = v;
    paramsChanged();
  });
  $('holoDimsReset').addEventListener('click', () => {
    params = K.mergeParams({});
    paramsChanged();
  });
  function paramsChanged() {
    saveParams();
    fillDims();
    rebuildArms();
    if (point) solvePoint();
  }
  fillDims();

  // ---------------------------------------------------------------------------
  // Buttons
  $('holoSend').addEventListener('click', () => {
    if (point && !pointResult) solvePoint();
    sendTarget();
  });
  $('holoMatch').addEventListener('click', () => {
    Object.assign(target, pick(live()));
    point = null;
    pointResult = null;
    setStatus('Target synced to the arm\'s current pose');
    syncControls();
  });
  $('holoHome').addEventListener('click', () => {
    Object.assign(target, { o: 0, p: 0, r: 0, l: 0, w: params.wristZero });
    point = null;
    pointResult = null;
    setStatus('Target: home pose (arm straight up)');
    syncControls();
    autoSend();
  });
  ['X', 'Y', 'Z'].forEach(a => $('holoPt' + a).addEventListener('change', () => { if (readPointInputs()) autoSend(); }));
  $('holoHeight').addEventListener('input', () => {
    pickHeight = Number($('holoHeight').value) || 0;
    if (point) setPoint(point.x, point.y, pickHeight);
    else syncControls();
  });
  $('holoHeight').addEventListener('change', () => { if (point) autoSend(); });
  $('holoApproach').addEventListener('change', () => { if (point) { solvePoint(); autoSend(); } });
  $('holoGoPoint').addEventListener('click', () => { if (readPointInputs()) sendTarget(); else setStatus('Click the view or enter X, Y, Z first', 'err'); });

  // Header: reuse the dashboard's own buttons so connection handling stays in one place
  // The dashboard disables Connect while the simulator runs, so disconnect through whichever button owns the link
  $('holoConnect').addEventListener('click', () => {
    const s = bridge.getState();
    $(s.connected && s.mode === 'sim' ? 'btnSim' : 'btnConnect').click();
  });
  $('holoSim').addEventListener('click', () => $('btnSim').click());
  $('holoStop').addEventListener('click', () => $('btnStopTop').click());
  $('holoDrivers').addEventListener('click', () => {
    if (!connected()) return setStatus('Connect first');
    bridge.send(bridge.getState().st.en ? 'E 0' : 'E 1');
  });
  $('holoExit').addEventListener('click', () => close());
  $('btnHolo').addEventListener('click', () => open());

  function updateHeader() {
    const s = bridge.getState();
    const link = $('holoLink');
    link.classList.toggle('live', s.connected && s.mode === 'serial');
    link.classList.toggle('sim', s.connected && s.mode === 'sim');
    link.textContent = !s.connected ? 'OFFLINE · PREVIEW'
      : `${s.mode === 'sim' ? 'SIMULATOR' : 'LIVE ARM'} · ${s.st.tr ? 'TRUSTED' : 'NOT ZEROED'}`;
    // Either dashboard button disconnects whatever is connected, so show one Disconnect
    $('holoConnect').textContent = s.connected ? 'Disconnect' : 'Connect USB';
    $('holoSim').classList.toggle('hidden', s.connected);
    $('holoDrivers').textContent = s.connected && s.st.en ? 'Drivers off' : 'Drivers on';
    $('holoDrivers').classList.toggle('active', Boolean(s.connected && s.st.en));
  }

  // ---------------------------------------------------------------------------
  // Enter / exit
  let isOpen = false;
  function open() {
    if (isOpen) return;
    isOpen = true;
    view.classList.remove('hidden');
    view.classList.add('holo-boot');
    setTimeout(() => view.classList.remove('holo-boot'), BOOT_MS);
    document.body.style.overflow = 'hidden';
    if (location.hash !== '#holo') history.replaceState(null, '', '#holo');
    Object.assign(target, pick(live()));
    syncControls();
    updateHeader();
    startScene();
  }
  function close() {
    if (!isOpen) return;
    isOpen = false;
    view.classList.add('hidden');
    document.body.style.overflow = '';
    if (location.hash === '#holo') history.replaceState(null, '', location.pathname + location.search);
    if (renderer) renderer.setAnimationLoop(null);
  }
  window.addEventListener('keydown', e => {
    if (isOpen && e.key === 'Escape') close();
  });
  window.addEventListener('hashchange', () => (location.hash === '#holo' ? open() : close()));

  // ---------------------------------------------------------------------------
  // three.js scene (Z up, millimetres, same frame as arm3d-kinematics.js)
  let THREE = null;
  let renderer = null;
  let scene, camera, controls, fx;
  let liveArm = null;
  let ghostArm = null;
  let marker = null;
  let plane = null;
  let loading = null;

  function startScene() {
    if (renderer) return startLoop();
    if (loading) return;
    loading = Promise.all([import('three'), import('three/addons/controls/OrbitControls.js')])
      .then(async ([three, orbit]) => {
        THREE = three;
        await initScene(orbit.OrbitControls);
        if (isOpen) startLoop();
      })
      .catch(err => {
        loading = null;
        $('holoLoadError').classList.remove('hidden');
        console.error('Holo Lab failed to load', err);
      });
  }

  async function initScene(OrbitControls) {
    const stage = $('holoStage');
    renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
    renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
    stage.appendChild(renderer.domElement);

    scene = new THREE.Scene();
    camera = new THREE.PerspectiveCamera(42, 1, 5, 20000);
    camera.up.set(0, 0, 1);
    camera.position.set(1150, -1000, 700);
    controls = new OrbitControls(camera, renderer.domElement);
    controls.target.set(90, 0, 230);
    controls.enableDamping = true;
    controls.minDistance = 250;
    controls.maxDistance = 4000;
    controls.update();

    fx = await window.HoloFX.create({ THREE, renderer, scene, camera });
    marker = fx.makeMarker();
    plane = fx.makePlane();
    scene.add(marker.object, plane.object);
    rebuildArms();

    new ResizeObserver(resize).observe(stage);
    resize();
    setupPicking();
  }

  function rebuildArms() {
    if (!scene) return;
    [liveArm, ghostArm].forEach(a => {
      if (!a) return;
      scene.remove(a.root);
      a.dispose();
    });
    liveArm = window.HoloArmModel.build(THREE, params);
    ghostArm = window.HoloArmModel.build(THREE, params);
    fx.decorate(liveArm.root, 'live');
    fx.decorate(ghostArm.root, 'ghost');
    scene.add(liveArm.root, ghostArm.root);
  }

  function resize() {
    const stage = $('holoStage');
    const w = stage.clientWidth || window.innerWidth;
    const h = stage.clientHeight || window.innerHeight;
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    fx.resize(w, h);
  }

  // Click (not drag) on the view = pick a point on the plane at the current target height.
  // Shift+drag up/down (or Shift+scroll) lifts the current target off the floor. The drop line to the floor shows
  // how high it is, and the arm only moves on release. Capture-phase listeners run before OrbitControls on the
  // canvas, so Shift gestures never orbit or zoom.
  function setupPicking() {
    const canvas = renderer.domElement;
    const ray = new THREE.Raycaster();
    let down = null;
    let lift = null; // { y, z0, mmPerPx } while Shift-dragging the target's height
    let solveQueued = false;

    const MIN_Z = -400;
    const MAX_Z = 800;
    const setHeight = z => {
      pickHeight = Math.round(Math.min(MAX_Z, Math.max(MIN_Z, z)));
      point = { ...point, z: pickHeight };
      // IK takes a few ms, so solve at most once per frame while dragging
      if (!solveQueued) {
        solveQueued = true;
        requestAnimationFrame(() => { solveQueued = false; if (point) setPoint(point.x, point.y, point.z); });
      }
    };
    const mmPerPixel = () => {
      const d = camera.position.distanceTo(new THREE.Vector3(point.x, point.y, point.z));
      return (2 * d * Math.tan((camera.fov * Math.PI) / 360)) / canvas.clientHeight;
    };

    canvas.addEventListener('pointerdown', e => {
      if (e.shiftKey && point) {
        e.stopImmediatePropagation();
        e.preventDefault();
        canvas.setPointerCapture(e.pointerId);
        lift = { y: e.clientY, z0: point.z, mmPerPx: mmPerPixel() };
        return;
      }
      down = { x: e.clientX, y: e.clientY };
    }, { capture: true });
    canvas.addEventListener('pointermove', e => {
      if (!lift) return;
      e.stopImmediatePropagation();
      setHeight(lift.z0 + (lift.y - e.clientY) * lift.mmPerPx);
    }, { capture: true });
    canvas.addEventListener('pointerup', e => {
      if (!lift) return;
      e.stopImmediatePropagation();
      lift = null;
      setPoint(point.x, point.y, point.z);
      autoSend();
    }, { capture: true });

    let wheelSendTimer = null;
    canvas.addEventListener('wheel', e => {
      if (!e.shiftKey || !point) return;
      e.stopImmediatePropagation();
      e.preventDefault();
      // Shift turns vertical wheels into deltaX on some systems, so take whichever axis moved
      const delta = Math.abs(e.deltaY) >= Math.abs(e.deltaX) ? e.deltaY : e.deltaX;
      setHeight(point.z - Math.sign(delta) * 10);
      clearTimeout(wheelSendTimer);
      wheelSendTimer = setTimeout(autoSend, 400); // send once the wheel settles
    }, { capture: true, passive: false });

    canvas.addEventListener('pointerup', e => {
      if (!down || !$('holoClickPick').checked) return;
      const moved = Math.hypot(e.clientX - down.x, e.clientY - down.y);
      down = null;
      if (moved > 5) return;
      const rect = canvas.getBoundingClientRect();
      const ndc = new THREE.Vector2(((e.clientX - rect.left) / rect.width) * 2 - 1, -((e.clientY - rect.top) / rect.height) * 2 + 1);
      ray.setFromCamera(ndc, camera);
      const hit = new THREE.Vector3();
      if (!ray.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), -pickHeight), hit)) return;
      setPoint(Math.round(hit.x), Math.round(hit.y), pickHeight);
      autoSend();
    });
  }

  function startLoop() {
    const clock = new THREE.Clock();
    renderer.setAnimationLoop(() => {
      const dt = Math.min(0.1, clock.getDelta());
      tick(dt, clock.elapsedTime);
      controls.update();
      fx.render();
    });
  }

  // ---------------------------------------------------------------------------
  // Per-frame update
  function stepToward(cur, goal, maxStep) {
    const d = goal - cur;
    return Math.abs(d) <= maxStep ? goal : cur + Math.sign(d) * maxStep;
  }

  let lastUiSync = 0;
  let wasLive = false;
  function tick(dt, time) {
    const isLive = connected();
    if (wasLive && !isLive) {
      // Link dropped: keep showing the last known pose instead of jumping back to home
      Object.assign(preview, pick(bridge.getState().st));
      Object.assign(target, preview);
      awaitingArrival = false;
      setStatus('Link lost · showing the last known pose', 'err');
    }
    wasLive = isLive;
    if (!isLive) {
      // No board: animate a stand-in arm toward the target like G would
      const step = PREVIEW_DEG_PER_SEC * dt;
      JOINTS.forEach(j => { preview[j.key] = stepToward(preview[j.key], target[j.key], j.key === 'c' || j.key === 'w' ? step * 2 : step); });
    }
    const src = pick(live());
    const k = isLive ? Math.min(1, dt * 12) : 1; // telemetry is 10 Hz, so smooth it
    JOINTS.forEach(j => { shown[j.key] += (src[j.key] - shown[j.key]) * k; });
    liveArm.setPose(shown);
    ghostArm.setPose(target);
    ghostArm.root.visible = JOINTS.some(j => Math.abs(target[j.key] - src[j.key]) > 0.5);

    const reach = params.upperArm + params.forearm + params.tool;
    plane.set(pickHeight, Math.sqrt(Math.max(1, reach ** 2 - (pickHeight - params.baseHeight) ** 2)), Math.abs(pickHeight) > 1);
    marker.set(point, Boolean(pointResult && pointResult.ok));
    fx.update(dt, time);

    const now = performance.now();
    if (now - lastUiSync > 150) {
      lastUiSync = now;
      const tip = K.fk(shown, params).tip;
      $('holoTip').textContent = `X ${tip[0].toFixed(0)} · Y ${tip[1].toFixed(0)} · Z ${tip[2].toFixed(0)} mm` +
        (tip[2] < 0 ? ` · ${(-tip[2]).toFixed(0)} BELOW FLOOR` : '');
      JOINTS.forEach(j => { jointRows[j.key].liveEl.textContent = `now ${src[j.key].toFixed(1)}°`; });
      updateHeader();
    }
  }

  syncControls();
  if (location.hash === '#holo') open();
})();
