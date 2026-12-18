// Wall Street RC controller (phone side). Talks to rc_server.py over a WebSocket.
// The Pi makes every safety decision; this page only sends stick positions and
// button presses. It sends stick positions 20 times a second; if they stop
// (page closed, phone locked, Wi-Fi gone) the Pi stops the props.
'use strict';

const $ = (sel) => document.querySelector(sel);
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

const SEND_MS = 50;
const PING_MS = 1000;
const ARM_HOLD_MS = 700;
const THROTTLE_DEADZONE = 0.06;
const THROTTLE_EXPO = 0.45;        // 0 = linear, 1 = very soft near center

const store = {
  get(key, fallback) { try { const v = localStorage.getItem('rc.' + key); return v === null ? fallback : JSON.parse(v); } catch { return fallback; } },
  set(key, value) { try { localStorage.setItem('rc.' + key, JSON.stringify(value)); } catch { /* private mode */ } },
};

const ui = {
  throttleRaw: 0,          // finger position, -1..1
  steer: 0,                // -1..1, + = right, stays put
  max: store.get('max', 15),
  base: store.get('base', null),      // idle % for both props while armed; null = the Pi's default
  swap: store.get('swap', false),
  mode: store.get('mode', 'speed'),   // 'speed': stick = speed, let go = brake. 'thrust': stick = thrust
  vmax: store.get('vmax', 0.5),       // m/s at full stick
  sflip: store.get('sflip', false),   // speed sensor direction
  cap: 40,
  speedCap: 1,
  curve: null,             // [[throttle %, N], ...] from the Pi's thrust curve
  ws: null,
  open: false,
  bridge: false,
  status: null,
  pingId: 0,
  pingSent: new Map(),
  retryTimer: null,
  log: [],
};

// ---------- stick shaping ----------
function throttleOut() {
  const r = ui.throttleRaw;
  const a = Math.abs(r);
  if (a < THROTTLE_DEADZONE) return 0;
  const x = (a - THROTTLE_DEADZONE) / (1 - THROTTLE_DEADZONE);
  return Math.sign(r) * (THROTTLE_EXPO * x * x * x + (1 - THROTTLE_EXPO) * x);
}

// Throttle % -> N of one prop, through the Pi's bench thrust curve (null before it arrives).
function thrustAt(pct) {
  const c = ui.curve;
  if (!c || !c.length) return null;
  if (pct <= c[0][0]) return c[0][1];
  for (let i = 1; i < c.length; i++) {
    if (pct <= c[i][0]) return c[i - 1][1] + (c[i][1] - c[i - 1][1]) * (pct - c[i - 1][0]) / (c[i][0] - c[i - 1][0]);
  }
  return c[c.length - 1][1];
}
const withN = (pct) => { const n = thrustAt(pct); return n === null ? `${pct}%` : `${pct}% · ${n.toFixed(1)} N`; };

// ---------- connection ----------
function accessCode() {
  const url = new URL(location.href);
  const fromUrl = url.searchParams.get('code');
  if (fromUrl) {
    store.set('code', fromUrl);
    url.searchParams.delete('code');
    history.replaceState(null, '', url.pathname + url.search);
  }
  return store.get('code', '');
}

function connect() {
  clearTimeout(ui.retryTimer);
  if (document.hidden || (ui.ws && ui.ws.readyState <= 1)) return;
  const code = accessCode();
  if (!code) { showCodeSheet(false); return; }
  const ws = new WebSocket(`ws://${location.host}/ws?code=${encodeURIComponent(code)}`);
  ui.ws = ws;
  ws.onopen = () => { ui.open = true; render(); };
  ws.onmessage = (event) => {
    let msg;
    try { msg = JSON.parse(event.data); } catch { return; }
    onMessage(msg);
  };
  ws.onclose = (event) => {
    if (ui.ws !== ws) return;
    ui.open = false; ui.bridge = false; ui.status = null; ui.ws = null;
    ui.throttleRaw = 0;
    render();
    if (event.code === 4001) { store.set('code', ''); showCodeSheet(true); return; }
    if (event.code === 4002) { setState('offline', 'Busy', 'Another phone is driving. Retrying...'); }
    ui.retryTimer = setTimeout(connect, event.code === 4002 ? 3000 : 1200);
  };
}

function send(obj) {
  if (ui.ws && ui.ws.readyState === 1) ui.ws.send(JSON.stringify(obj));
}

function sendStop() {
  ui.throttleRaw = 0;
  send({ t: 'stop' });
  if (navigator.vibrate) navigator.vibrate(60);
}

setInterval(() => {
  const msg = { t: 'drive', thr: +throttleOut().toFixed(3), steer: +ui.steer.toFixed(3), max: ui.max, swap: ui.swap,
                mode: ui.mode, vmax: ui.vmax, sflip: ui.sflip };
  if (ui.base !== null) msg.base = ui.base;
  send(msg);
}, SEND_MS);

setInterval(() => {
  if (!ui.open) return;
  const id = ++ui.pingId;
  ui.pingSent.set(id, performance.now());
  if (ui.pingSent.size > 10) ui.pingSent.delete(ui.pingSent.keys().next().value);
  send({ t: 'ping', id });
}, PING_MS);

// Leaving the page (app switch, lock screen) = STOP and disconnect.
document.addEventListener('visibilitychange', () => {
  if (document.hidden) {
    sendStop();
    if (ui.ws) { const ws = ui.ws; ui.ws = null; ui.open = false; ws.close(); }
    render();
  } else {
    connect();
  }
});
window.addEventListener('pagehide', sendStop);

function onMessage(msg) {
  switch (msg.t) {
    case 'hello':
      ui.cap = msg.cap_pct;
      if (Array.isArray(msg.curve)) ui.curve = msg.curve;
      $('#max').max = ui.cap;
      ui.max = clamp(ui.max, 0, ui.cap);
      $('#max').value = ui.max;
      $('#max-value').textContent = withN(ui.max);
      $('#base').max = ui.cap;
      if (ui.base === null && typeof msg.idle_pct === 'number') ui.base = msg.idle_pct;
      if (ui.base !== null) ui.base = clamp(ui.base, 0, ui.cap);
      showBase();
      if (msg.speed_cap) {
        ui.speedCap = msg.speed_cap;
        $('#vmax').max = ui.speedCap;
        ui.vmax = clamp(ui.vmax, 0.1, ui.speedCap);
        $('#vmax').value = ui.vmax;
      }
      break;
    case 'bridge':
      ui.bridge = msg.up;
      if (!msg.up) addLog('robot link down', true);
      break;
    case 'status':
      ui.status = msg;
      ui.bridge = msg.bridge;
      break;
    case 'log':
      addLog(msg.text, /refused|STOP|DISARMED|lost|cannot|closed/i.test(msg.text));
      break;
    case 'pong': {
      const sent = ui.pingSent.get(msg.id);
      if (sent !== undefined) {
        ui.pingSent.delete(msg.id);
        $('#rtt').textContent = `${Math.round(performance.now() - sent)} ms`;
      }
      break;
    }
  }
  render();
}

function addLog(text, warn = false) {
  const li = document.createElement('li');
  li.textContent = `${new Date().toLocaleTimeString([], { hour12: false })}  ${text}`;
  if (warn) li.className = 'warn';
  const list = $('#log');
  list.prepend(li);
  while (list.children.length > 60) list.lastChild.remove();
  $('#log-count').textContent = `(${list.children.length})`;
}

// ---------- rendering ----------
function setState(key, main, sub) {
  const el = $('#state');
  el.dataset.state = key;
  $('#state-main').textContent = main;
  $('#state-sub').textContent = sub || ' ';
}

const fmt = (v, digits = 1, unit = '') => (v === null || v === undefined || Number.isNaN(v) ? '--' : `${v.toFixed(digits)}${unit}`);

function render() {
  const s = ui.status;
  const teensy = !!(s && s.teensy);
  $('#link-pi').className = 'link ' + (ui.open ? 'up' : 'down');
  $('#link-bridge').className = 'link ' + (ui.open ? (ui.bridge ? 'up' : 'down') : '');
  $('#link-teensy').className = 'link ' + (ui.open && ui.bridge ? (teensy ? 'up' : 'down') : '');
  if (!ui.open) $('#rtt').textContent = '-- ms';

  if (!ui.open) setState('offline', document.hidden ? 'Paused' : 'Connecting', 'Looking for the Pi...');
  else if (!ui.bridge) setState('offline', 'No robot link', 'pi_bridge is not reachable. Tap ARM to retry.');
  else if (!teensy) setState('offline', 'No Teensy', 'Waiting for telemetry...');
  else if (s.state === 'idle') setState('idle', 'Disarmed', s.stop_reason ? `Stopped: ${s.stop_reason}` : 'Props off');
  else if (s.state === 'posing') setState('arming', 'Arming', 'Moving gimbals to the drive poses');
  else if (s.state === 'arming') setState('arming', 'Arming', 'Waiting for the ESCs');
  else if (s.state === 'hold') setState('arming', 'Armed', `Props start at idle in ${s.hold_left.toFixed(1)} s`);
  else if (s.state === 'armed' && s.braking) setState('armed', 'Braking', 'Stopping with the other prop');
  else if (s.state === 'armed') setState('armed', 'Armed', s.mode === 'speed'
    ? `Both props at ${s.base_pct}% idle. Let go = brake.` : `Both props at ${s.base_pct}% idle. STOP to disarm.`);

  const canArm = ui.open && ((ui.bridge && teensy && s.state === 'idle') || !ui.bridge);
  $('#arm').disabled = !canArm;
  $('.arm-label').textContent = ui.open && !ui.bridge ? 'Retry link' : 'Hold to ARM';

  // Mode can only change while disarmed; show what the Pi is actually using.
  const idle = !s || s.state === 'idle';
  const mode = s && !idle ? s.mode : ui.mode;
  document.querySelectorAll('.mode-btn').forEach((b) => {
    b.setAttribute('aria-checked', String(b.dataset.mode === mode));
    b.disabled = !idle;
  });
  $('#vmax-box').hidden = mode !== 'speed';
  $('#vmax-value').textContent = `${ui.vmax.toFixed(2)} m/s`;
  $('#max-label').textContent = mode === 'speed' ? 'Max thrust' : 'Max throttle';
  $('#throttle-hint').textContent = mode === 'speed'
    ? 'Drag up = forward speed, down = back. Let go = brake to a stop, then idle.'
    : 'Drag up = forward, down = back. Let go = both props at idle.';
  $('#base-warn').hidden = ui.base === null || ui.base < ui.max;
  $('#swap').disabled = $('#sflip').disabled = !idle;
  $('#t-speed').textContent = s && s.speed !== null && s.speed !== undefined ? `${s.speed.toFixed(2)} m/s` : '--';
  $('#t-target').textContent = s && mode === 'speed' ? (s.braking ? 'stop' : `${s.vdes.toFixed(2)} m/s`) : '--';

  const t = s && s.telemetry;
  const esc = (i) => `${t.esc_pct[i].toFixed(0)}%` + (s.cmd_n ? ` · ${s.cmd_n[i].toFixed(1)} N` : '');
  $('#t-rear').textContent = t ? esc(0) : '--';
  $('#t-front').textContent = t ? esc(1) : '--';
  $('#t-steer').textContent = t ? `${t.steer >= 0 ? 'L' : 'R'} ${Math.abs(t.steer).toFixed(1)}°` : '--';
  $('#t-gimbal').textContent = t ? `${t.gimbal[0].toFixed(0)}° / ${t.gimbal[1].toFixed(0)}°` : '--';
  $('#t-pitch').textContent = t ? fmt(t.pitch, 1, '°') : '--';
  $('#t-roll').textContent = t ? fmt(t.roll, 1, '°') : '--';
  $('#t-yaw').textContent = t ? fmt(t.yaw, 1, '°') : '--';
  $('#t-accel').textContent = t ? t.accel.map((a) => fmt(a, 2)).join(' ') : '--';

  if (s) {
    const fwd = s.forward_motor === 'rear' ? (ui.swap ? 'front' : 'rear') : (ui.swap ? 'rear' : 'front');
    $('#forward-text').textContent = `Forward motor: ${fwd}. Back motor: ${fwd === 'rear' ? 'front' : 'rear'}.`;
    $('#trim-0').textContent = s.steer_zero ? `${s.steer_zero[0].toFixed(1)}°` : '--';
    $('#trim-1').textContent = s.steer_zero ? `${s.steer_zero[1].toFixed(1)}°` : '--';
    $('#steer-limit-text').textContent = `Full stick = ${s.steer_limit.toFixed(1)}° turn (outer wheel at the Teensy's wheel limit).`;
    renderGimbals(s);
  }
  renderSticks();
}

function renderGimbals(s) {
  const off = s.gimbal_offset || [0, 0];
  const signed = (v) => `${v > 0 ? '+' : v < 0 ? '−' : ''}${Math.abs(v).toFixed(0)}°`;
  $('#gimbal-0').textContent = signed(off[0]);
  $('#gimbal-1').textContent = signed(off[1]);
  const ready = ui.open && ui.bridge && s.teensy;
  document.querySelectorAll('.trim button[data-gimbal], #gimbal-reset, #gimbal-save').forEach((b) => { b.disabled = !ready; });
  const unsaved = off[0] !== 0 || off[1] !== 0;
  $('#gimbal-save').disabled = !ready || !unsaved;
  $('#gimbal-reset').disabled = !ready || !unsaved;
  const pulses = s.gimbal_pose_us ? `Rear ${s.gimbal_pose_us[0]} µs, front ${s.gimbal_pose_us[1]} µs. ` : '';
  const where = s.gimbal_posed ? '' : 'The gimbals hold still until you tap a button here or ARM. ';
  $('#gimbal-text').textContent = `${pulses}${where}Up to ±${s.gimbal_max}° from the saved pose.`
    + (unsaved ? ' Not saved: lost when the Pi restarts.' : '');
}

function renderSticks() {
  const thr = throttleOut();
  const vTrack = $('#throttle-zone .track');
  const vTravel = (vTrack.clientHeight - 56) / 2;
  $('#throttle-knob').style.transform = `translateY(${-ui.throttleRaw * vTravel}px)`;
  const fill = $('#throttle-fill');
  const h = Math.abs(ui.throttleRaw) * vTravel;
  fill.style.height = `${h}px`;
  fill.style.top = ui.throttleRaw >= 0 ? `calc(50% - ${h}px)` : '50%';
  const s = ui.status;
  const speedMode = (s && s.state !== 'idle' ? s.mode : ui.mode) === 'speed';
  // Thrust mode: the pushing prop's thrust goes from idle (stick centered) to Max throttle (full stick).
  const base = ui.base === null ? 0 : ui.base;
  const baseN = thrustAt(base), maxN = thrustAt(ui.max);
  let amount;
  if (speedMode) amount = `${Math.abs(thr * ui.vmax).toFixed(2)} m/s`;
  else if (baseN === null) amount = `${(base + Math.abs(thr) * Math.max(0, ui.max - base)).toFixed(0)}%`;
  else amount = `${(baseN + Math.abs(thr) * Math.max(0, maxN - baseN)).toFixed(1)} N`;
  $('#throttle-readout').textContent = thr > 0 ? `Forward ${amount}` : thr < 0 ? `Back ${amount}`
    : speedMode ? (s && s.braking ? 'Braking' : 'Stop') : `Idle ${withN(base)}`;

  const hTrack = $('#steer-zone .track');
  const hTravel = (hTrack.clientWidth - 56) / 2;
  $('#steer-knob').style.transform = `translateX(${ui.steer * hTravel}px)`;
  const sfill = $('#steer-fill');
  const w = Math.abs(ui.steer) * hTravel;
  sfill.style.width = `${w}px`;
  sfill.style.left = ui.steer >= 0 ? '50%' : `calc(50% - ${w}px)`;
  const limit = ui.status ? ui.status.steer_limit : 25;
  const deg = Math.abs(ui.steer) * limit;
  $('#steer-readout').textContent = deg < 0.5 ? 'Straight' : `${ui.steer > 0 ? 'Right' : 'Left'} ${deg.toFixed(0)}°`;
}

// ---------- sticks ----------
function trackPointer(zone, { down, move, up }) {
  let id = null;
  zone.addEventListener('pointerdown', (e) => {
    if (id !== null || e.target.closest('button')) return;
    id = e.pointerId;
    zone.setPointerCapture(id);
    zone.classList.add('active');
    down(e);
    e.preventDefault();
  });
  zone.addEventListener('pointermove', (e) => { if (e.pointerId === id) { move(e); e.preventDefault(); } });
  const end = (e) => {
    if (e.pointerId !== id) return;
    id = null;
    zone.classList.remove('active');
    up(e);
  };
  zone.addEventListener('pointerup', end);
  zone.addEventListener('pointercancel', end);
  zone.addEventListener('lostpointercapture', end);
}

// Throttle: relative to where the finger lands (touching never jumps the
// throttle), springs back to 0 on release.
(() => {
  const zone = $('#throttle-zone');
  let startY = 0;
  trackPointer(zone, {
    down: (e) => { startY = e.clientY; },
    move: (e) => {
      const range = zone.clientHeight * 0.36;
      ui.throttleRaw = clamp((startY - e.clientY) / range, -1, 1);
      renderSticks();
    },
    up: () => { ui.throttleRaw = 0; renderSticks(); },
  });
})();

// Steering: relative drag from the current position; stays where you leave it.
(() => {
  const zone = $('#steer-zone');
  let startX = 0, startValue = 0, lastTap = 0;
  trackPointer(zone, {
    down: (e) => {
      const now = performance.now();
      if (now - lastTap < 300) { ui.steer = 0; renderSticks(); }
      lastTap = now;
      startX = e.clientX;
      startValue = ui.steer;
    },
    move: (e) => {
      const range = zone.clientWidth * 0.4;
      ui.steer = clamp(startValue + (e.clientX - startX) / range, -1, 1);
      if (Math.abs(ui.steer) < 0.03) ui.steer = 0;
      renderSticks();
    },
    up: () => {},
  });
  $('#center-steer').addEventListener('click', () => { ui.steer = 0; renderSticks(); });
})();

// ---------- buttons ----------
$('#stop').addEventListener('pointerdown', (e) => { e.preventDefault(); sendStop(); });

(() => {
  const btn = $('#arm');
  let timer = null;
  const cancel = () => { clearTimeout(timer); timer = null; btn.classList.remove('holding'); };
  btn.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    if (btn.disabled) return;
    if (!ui.bridge) { send({ t: 'reconnect' }); return; }
    btn.classList.add('holding');
    timer = setTimeout(() => {
      cancel();
      send({ t: 'arm' });
      if (navigator.vibrate) navigator.vibrate([30, 40, 30]);
    }, ARM_HOLD_MS);
  });
  ['pointerup', 'pointerleave', 'pointercancel'].forEach((ev) => btn.addEventListener(ev, cancel));
})();

$('#max').addEventListener('input', (e) => {
  ui.max = clamp(+e.target.value, 0, ui.cap);
  $('#max-value').textContent = withN(ui.max);
  store.set('max', ui.max);
  render();
});

function showBase() {
  if (ui.base === null) return;
  $('#base').value = ui.base;
  $('#base-value').textContent = withN(ui.base);
}
$('#base').addEventListener('input', (e) => {
  ui.base = clamp(+e.target.value, 0, ui.cap);
  showBase();
  store.set('base', ui.base);
  render();
});

// ---------- settings ----------
$('#open-settings').addEventListener('click', () => { $('#settings').hidden = false; });
$('#close-settings').addEventListener('click', () => { $('#settings').hidden = true; });
$('#settings').addEventListener('click', (e) => { if (e.target.id === 'settings') $('#settings').hidden = true; });
$('#swap').addEventListener('change', (e) => { ui.swap = e.target.checked; store.set('swap', ui.swap); render(); });
$('#sflip').addEventListener('change', (e) => { ui.sflip = e.target.checked; store.set('sflip', ui.sflip); render(); });
document.querySelectorAll('.mode-btn').forEach((b) => b.addEventListener('click', () => {
  ui.mode = b.dataset.mode;
  store.set('mode', ui.mode);
  render();
}));
$('#vmax').addEventListener('input', (e) => {
  ui.vmax = clamp(+e.target.value, 0.1, ui.speedCap);
  store.set('vmax', ui.vmax);
  render();
});
document.querySelectorAll('.trim button[data-wheel]').forEach((b) => {
  b.addEventListener('click', () => send({ t: 'trim', wheel: +b.dataset.wheel, delta: +b.dataset.delta }));
});
document.querySelectorAll('.trim button[data-gimbal]').forEach((b) => {
  b.addEventListener('click', () => send({ t: 'gimbal', action: 'nudge', which: +b.dataset.gimbal, delta: +b.dataset.delta }));
});
$('#gimbal-reset').addEventListener('click', () => send({ t: 'gimbal', action: 'reset' }));
$('#gimbal-save').addEventListener('click', () => send({ t: 'gimbal', action: 'save' }));
$('#forget-code').addEventListener('click', () => {
  store.set('code', '');
  $('#settings').hidden = true;
  if (ui.ws) ui.ws.close();
  showCodeSheet(false);
});

function showCodeSheet(wrong) {
  $('#code-error').hidden = !wrong;
  $('#code-sheet').hidden = false;
  $('#code-input').value = '';
  setTimeout(() => $('#code-input').focus(), 50);
}
$('#code-form').addEventListener('submit', (e) => {
  e.preventDefault();
  const code = $('#code-input').value.trim();
  if (!code) return;
  store.set('code', code);
  $('#code-sheet').hidden = true;
  connect();
});

// ---------- start ----------
$('#max').value = ui.max;
$('#max-value').textContent = `${ui.max}%`;
showBase();
$('#swap').checked = ui.swap;
$('#sflip').checked = ui.sflip;
$('#vmax').value = ui.vmax;
window.addEventListener('resize', renderSticks);
render();
connect();
