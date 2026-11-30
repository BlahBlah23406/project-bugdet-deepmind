// Holo Lab scenario + edge tests. Runs inside the dashboard page against the built-in simulator.
// Use: open dashboard/index.html, paste this file into the DevTools console, then `await holoLiveTest()`.
// It starts the simulator itself, so do NOT run it while the real arm is connected.
// Returns a list of { name, pass, detail } and prints a table.
(function () {
  'use strict';

  const $ = id => document.getElementById(id);
  const sleep = ms => new Promise(r => setTimeout(r, ms));
  const bridge = () => window.ArmDashboardBridge;
  const st = () => bridge().getState().st;
  const params = () => ArmKinematics.mergeParams(JSON.parse(localStorage.getItem('holo.params.v1') || '{}'));
  const status = () => $('holoStatus').textContent;

  async function waitFor(cond, ms = 15000, every = 100) {
    const end = Date.now() + ms;
    while (Date.now() < end) {
      if (cond()) return true;
      await sleep(every);
    }
    return false;
  }

  // Count commands sent through the bridge during a step
  let tx = [];
  function hookTx() {
    const b = bridge();
    if (b.__testHooked) return;
    const send = b.send;
    b.send = cmd => { tx.push(cmd); return send(cmd); };
    b.__testHooked = true;
  }

  function setVal(id, v, events = ['input', 'change']) {
    const el = typeof id === 'string' ? $(id) : id;
    el.value = v;
    events.forEach(e => el.dispatchEvent(new Event(e, { bubbles: true })));
  }
  const slider = key => document.querySelector(`#holoJoints .holo-joint[data-joint="${key}"] .holo-range`);

  async function settle() {
    await sleep(700); // let a G start (mv can read 0 for one st line)
    return waitFor(() => !st().mv, 20000);
  }
  function tipError(point) {
    const tip = ArmKinematics.fk(st(), params()).tip;
    return Math.hypot(tip[0] - point.x, tip[1] - point.y, tip[2] - point.z);
  }
  async function goPoint(x, y, z, approach = 'auto') {
    setVal('holoApproach', approach, ['change']);
    $('holoPtX').value = x;
    $('holoPtY').value = y;
    $('holoPtZ').value = z;
    tx = [];
    $('holoGoPoint').click();
  }

  window.holoLiveTest = async function () {
    const results = [];
    const errors = [];
    const onErr = e => errors.push(String(e.message || e.reason || e));
    window.addEventListener('error', onErr);
    window.addEventListener('unhandledrejection', onErr);
    const test = async (name, fn) => {
      try {
        const detail = await fn();
        results.push({ name, pass: true, detail: detail || '' });
      } catch (e) {
        results.push({ name, pass: false, detail: e.message });
      }
    };
    const expect = (cond, msg) => { if (!cond) throw new Error(msg); };

    if (bridge().getState().connected) {
      if (bridge().getState().mode === 'serial') throw new Error('Real arm connected: disconnect it first, this test drives the simulator');
      $('btnSim').click(); // stop a running simulator for a clean start
      await waitFor(() => !bridge().getState().connected, 3000);
    }
    localStorage.removeItem('holo.params.v1');
    $('holoDimsReset').click();
    $('btnHolo').click();
    await sleep(2500); // scene + CDN load
    hookTx();

    await test('View opens with canvas, no load error', async () => {
      expect(!$('holo').classList.contains('hidden'), 'view hidden');
      expect($('holoStage').querySelector('canvas'), 'no canvas');
      expect($('holoLoadError').classList.contains('hidden'), 'load error shown');
    });

    await test('Preview mode: slider animates the model, nothing is sent', async () => {
      tx = [];
      const before = $('holoTip').textContent;
      setVal(slider('p'), 40);
      await sleep(1200);
      expect(tx.length === 0, `sent ${tx.join(', ')}`);
      expect(/Preview/i.test(status()), `status: ${status()}`);
      expect($('holoTip').textContent !== before, 'tip readout did not change');
      $('holoHome').click();
      await sleep(1000);
    });

    await test('Simulator connects from the Holo top bar', async () => {
      $('holoSim').click();
      expect(await waitFor(() => bridge().getState().connected && bridge().getState().lastStTimeMs > 0, 5000), 'no connection');
      await sleep(600);
      return $('holoLink').textContent;
    });

    await test('Drivers off: move refused, nothing sent', async () => {
      if (st().en) { bridge().send('E 0'); await waitFor(() => !st().en, 2000); }
      tx = [];
      setVal(slider('p'), 20);
      await sleep(300);
      expect(tx.length === 0, `sent ${tx.join(', ')}`);
      expect(/drivers are off/i.test(status()), `status: ${status()}`);
    });

    await test('Not zeroed: move refused until Z', async () => {
      $('holoDrivers').click();
      expect(await waitFor(() => st().en === 1, 2000), 'drivers did not turn on');
      if (st().tr) return 'sim was already trusted after E 1 (skipped refusal check)';
      tx = [];
      setVal(slider('p'), 20);
      await sleep(300);
      expect(tx.length === 0 && /not trusted/i.test(status()), `status: ${status()}, sent ${tx}`);
      bridge().send('Z');
      expect(await waitFor(() => st().tr === 1, 2000), 'Z did not trust');
    });

    const reach = async (name, x, y, z, approach) => test(name, async () => {
      await goPoint(x, y, z, approach);
      expect(tx.some(c => c.startsWith('G ')), `no G sent (status: ${status()})`);
      expect(await settle(), 'arm never stopped');
      await sleep(800); // wrist servo is slower than the steppers
      const err = tipError({ x, y, z });
      expect(err < 3, `grip ${err.toFixed(1)} mm from target`);
      expect(/On target/.test(status()), `status: ${status()}`);
      return `error ${err.toFixed(2)} mm`;
    });

    await reach('Reach a point above the floor', 250, -150, 200);
    await reach('Reach a point 150 mm below the floor', 300, 100, -150);
    await reach('Reach behind the shoulder (pitch back)', -300, 40, 120);
    await reach('Reach high overhead', 80, 0, 700);
    await reach('Reach on the floor, claw level', 380, 0, 40, '0');
    await reach('Reach to the right side using shoulder roll', 0, -300, 150);
    await reach('Reach to the left side using shoulder roll', 60, 330, 150);

    await test('Base never rotates: no G changes a base joint', async () => {
      // Every G must be `G <pitch> <roll> <lift> <forearmRoll>`; the base has no motor
      const gs = tx.filter(c => c.startsWith('G '));
      expect(gs.every(c => c.split(' ').length === 5), `odd G: ${gs}`);
    });

    await test('Forearm roll slider sends G with only the 4th field changed', async () => {
      tx = [];
      const before = { ...st() };
      setVal(slider('o'), 45);
      const g = tx.find(c => c.startsWith('G '));
      expect(g, `no G: ${tx}`);
      const [, p, r, l, o] = g.split(' ').map(Number);
      expect(Math.abs(o - 45) < 0.05, `o ${o}`);
      expect(Math.abs(p - before.p) < 0.6 && Math.abs(r - before.r) < 0.6 && Math.abs(l - before.l) < 0.6, `other joints changed: ${g}`);
      expect(await settle(), 'never stopped');
      setVal(slider('o'), 0);
      await settle();
    });

    const refuse = async (name, x, y, z, pattern) => test(name, async () => {
      await goPoint(x, y, z);
      await sleep(200);
      expect(!tx.some(c => c.startsWith('G ')), `G was sent: ${tx}`);
      expect(pattern.test(status()), `status: ${status()}`);
      return status();
    });

    await test('Shift+scroll lifts the target off the floor, then the arm goes there', async () => {
      await goPoint(300, 0, 0);
      await settle();
      const canvas = $('holoStage').querySelector('canvas');
      const r = canvas.getBoundingClientRect();
      for (let i = 0; i < 12; i++) {
        canvas.dispatchEvent(new WheelEvent('wheel', { deltaY: -100, shiftKey: true, bubbles: true, cancelable: true, clientX: r.left + r.width / 2, clientY: r.top + r.height / 2 }));
      }
      await sleep(150);
      expect(Number($('holoPtZ').value) === 120, `Z input ${$('holoPtZ').value}`);
      tx = [];
      await sleep(700); // the move is sent once the wheel settles
      expect(tx.some(c => c.startsWith('G ')), `no G after the wheel settled: ${tx}`);
      expect(await settle(), 'never stopped');
      await sleep(800);
      const err = tipError({ x: 300, y: 0, z: 120 });
      expect(err < 3, `grip ${err.toFixed(1)} mm from the lifted target`);
      return `lifted to 120 mm, error ${err.toFixed(2)} mm`;
    });

    await refuse('Far point refused as out of reach', 1200, 0, 0, /reach/i);
    await refuse('Point inside the base refused', 40, 30, 20, /inside the robot base/i);
    // No base rotation: far to the side is out of range even though it is within arm's length
    await refuse('Far side point refused (no base rotation)', 0, -420, 120, /joint limits|reach/i);
    await refuse('Absurd input (1e9) refused', 1e9, 0, 0, /reach/i);

    await test('Empty X with Engage asks for a target', async () => {
      $('holoPtX').value = '';
      tx = [];
      $('holoGoPoint').click();
      expect(tx.length === 0 && /enter X, Y, Z/i.test(status()), status());
    });

    await test('Very deep point: reachable ones arrive, others are refused cleanly', async () => {
      await goPoint(260, 0, -420);
      await sleep(200);
      if (!tx.some(c => c.startsWith('G '))) return `refused: ${status()}`;
      expect(await settle(), 'never stopped');
      await sleep(800);
      const err = tipError({ x: 260, y: 0, z: -420 });
      expect(err < 3, `error ${err.toFixed(1)}`);
      return `reached, error ${err.toFixed(2)} mm`;
    });

    await test('Soft limits narrow the sliders and block IK', async () => {
      bridge().send('LIM -30 30 -90 90');
      await sleep(500);
      expect(Number(slider('p').max) === 30, `pitch max ${slider('p').max}`);
      await goPoint(450, 0, 150, '0');
      await sleep(200);
      const blocked = !tx.some(c => c.startsWith('G ')) && /limit|reach/i.test(status());
      bridge().send('LIM OFF');
      await sleep(500);
      expect(blocked, `status: ${status()}`);
      expect(Number(slider('p').max) > 30, 'pitch max not restored');
    });

    await test('Wrist limits (KW) respected by IK', async () => {
      bridge().send('KW 120 200');
      await sleep(500);
      expect(Number(slider('w').min) === 120 && Number(slider('w').max) === 200, `wrist ${slider('w').min}..${slider('w').max}`);
      await goPoint(300, 0, 150);
      await sleep(200);
      const g = tx.find(c => c.startsWith('GW '));
      bridge().send('KW 0 300');
      await sleep(500);
      if (g) {
        const w = Number(g.split(' ')[1]);
        expect(w >= 120 && w <= 200, `GW ${w} outside 120..200`);
        await settle();
        return `GW ${w}`;
      }
      return `no wrist move needed (${status()})`;
    });

    await test('Claw slider moves the claw (GC)', async () => {
      tx = [];
      setVal(slider('c'), 90);
      expect(tx.some(c => c.startsWith('GC 90')), `sent ${tx}`);
      expect(await waitFor(() => Math.abs(st().c - 90) < 2, 10000), `claw at ${st().c}`);
      setVal(slider('c'), 5);
      await waitFor(() => Math.abs(st().c - 5) < 2, 4000);
    });

    await test('Rapid re-targeting: the last click wins', async () => {
      const pts = [[300, 200, 100], [200, -250, 250], [350, 0, -50], [150, 300, 150], [320, -80, 60]];
      for (const p of pts) { await goPoint(...p); await sleep(120); }
      expect(await settle(), 'never stopped');
      await sleep(800);
      const [x, y, z] = pts[pts.length - 1];
      const err = tipError({ x, y, z });
      expect(err < 3, `ended ${err.toFixed(1)} mm from the last target`);
    });

    await test('STOP mid-move: arm halts short and status says so', async () => {
      await goPoint(-250, -250, 300);
      await sleep(450);
      $('holoStop').click();
      expect(await waitFor(() => !st().mv, 5000), 'did not stop');
      await sleep(800);
      expect(/Stopped .* short|On target/.test(status()), `status: ${status()}`);
      return status();
    });

    await test('Keyboard jog works in the view, but not while typing', async () => {
      tx = [];
      $('holoPtX').focus();
      window.dispatchEvent(new KeyboardEvent('keydown', { code: 'KeyA', key: 'a', bubbles: true }));
      window.dispatchEvent(new KeyboardEvent('keyup', { code: 'KeyA', key: 'a', bubbles: true }));
      await sleep(200);
      const typedJog = tx.some(c => c.startsWith('V ') && c !== 'V 0 0 0' && !/^V 0 0 0/.test(c));
      $('holoPtX').blur();
      expect(!typedJog, `typing sent ${tx}`);
    });

    await test('Calibration: bad values are clamped, changes persist, reset restores', async () => {
      const inp = document.querySelector('#holoDims input[data-key="forearm"]');
      setVal(inp, -50, ['change']);
      expect(params().forearm === 10, `forearm ${params().forearm}`);
      const sign = document.querySelector('#holoDims input[data-key="wristSign"]');
      setVal(sign, 0, ['change']);
      expect(params().wristSign === 1, `wristSign ${params().wristSign}`);
      setVal(inp, 300, ['change']);
      expect(params().forearm === 300, 'forearm not saved');
      $('holoDimsReset').click();
      expect(params().forearm === ArmKinematics.DEFAULT_PARAMS.forearm, 'reset failed');
    });

    await test('Disconnect mid-move keeps the last pose', async () => {
      await goPoint(200, 200, 100);
      await sleep(500);
      $('holoConnect').click(); // = Disconnect
      expect(await waitFor(() => !bridge().getState().connected, 3000), 'still connected');
      await sleep(400);
      expect(/Link lost/.test(status()), `status: ${status()}`);
      expect(!/X 0 · Y 0 · Z 7/.test($('holoTip').textContent), `snapped home: ${$('holoTip').textContent}`);
      return $('holoTip').textContent;
    });

    await test('Exit/enter 5 times, Escape and #holo all work', async () => {
      for (let i = 0; i < 5; i++) {
        $('holoExit').click();
        expect($('holo').classList.contains('hidden'), 'exit failed');
        $('btnHolo').click();
        expect(!$('holo').classList.contains('hidden'), 'enter failed');
      }
      window.dispatchEvent(new KeyboardEvent('keydown', { key: 'Escape' }));
      expect($('holo').classList.contains('hidden'), 'Escape did not close');
      location.hash = '#holo';
      await sleep(200);
      expect(!$('holo').classList.contains('hidden'), '#holo did not open');
    });

    await test('No page errors during the run', async () => {
      expect(errors.length === 0, errors.join(' | '));
    });

    window.removeEventListener('error', onErr);
    window.removeEventListener('unhandledrejection', onErr);
    console.table(results);
    return results;
  };
})();
