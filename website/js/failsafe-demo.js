// Software page demo: the command chain and its two fail-safes.
//   Laptop --Wi-Fi--> Pi (pi_bridge.py) --UART--> Teensy --PWM--> ESCs / props
// 1. If the laptop disconnects, pi_bridge sends STOP right away.
// 2. If commands stop arriving for 500 ms (Pi hung, cable pulled), the Teensy's
//    watchdog stops the props on its own.
// Everything is shown SLOW times slower than real life so you can follow it.

(function () {
  const root = document.getElementById('failsafe-demo');
  if (!root) return;
  const svg = root.querySelector('svg');
  const logEl = root.querySelector('[data-k="log"]');
  const NS = 'http://www.w3.org/2000/svg';
  const el = (tag, attrs, parent = svg) => {
    const e = document.createElementNS(NS, tag);
    Object.entries(attrs).forEach(([k, v]) => e.setAttribute(k, v));
    parent.appendChild(e);
    return e;
  };
  const txt = (x, y, s, attrs = {}) => { const t = el('text', { x, y, 'text-anchor': 'middle', 'font-size': 13, fill: '#141413', ...attrs }); t.textContent = s; return t; };

  const SLOW = 6;                       // visual slow-down
  const CMD_EVERY = 0.020 * SLOW;       // rig_control.py sends every 20 ms
  const WATCHDOG = 0.5 * SLOW;          // firmware stops props after 500 ms of silence
  const HOP = 0.45;                     // visual travel time per link (real latency is a few ms)

  const N = { laptop: 80, pi: 250, teensy: 420, props: 575 };
  const Y = 84;
  // links
  const links = {
    wifi: el('line', { x1: N.laptop + 55, y1: Y, x2: N.pi - 55, y2: Y, stroke: '#3B6EA8', 'stroke-width': 2, 'stroke-dasharray': '5 4' }),
    uart: el('line', { x1: N.pi + 55, y1: Y, x2: N.teensy - 55, y2: Y, stroke: '#3B6EA8', 'stroke-width': 2 }),
    pwm: el('line', { x1: N.teensy + 55, y1: Y, x2: N.props - 42, y2: Y, stroke: '#D97757', 'stroke-width': 2.5 }),
  };
  txt((N.laptop + N.pi) / 2, Y - 12, 'Wi-Fi', { 'font-size': 11, fill: '#6F6E69', 'font-family': 'JetBrains Mono, monospace' });
  txt((N.pi + N.teensy) / 2, Y - 12, 'UART', { 'font-size': 11, fill: '#6F6E69', 'font-family': 'JetBrains Mono, monospace' });
  txt((N.teensy + N.props) / 2 - 8, Y - 12, 'PWM', { 'font-size': 11, fill: '#6F6E69', 'font-family': 'JetBrains Mono, monospace' });
  const cut = txt((N.laptop + N.pi) / 2, Y + 6, '✕', { 'font-size': 22, fill: '#B42318', 'font-weight': 700 });
  cut.style.display = 'none';

  const box = (x, title, sub) => {
    const g = el('g', {});
    const r = el('rect', { x: x - 55, y: Y - 28, width: 110, height: 56, rx: 8, fill: '#fff', stroke: '#3B6EA8', 'stroke-width': 1.6 }, g);
    const t = txt(x, Y - 3, title, { 'font-weight': 700 }); g.appendChild(t);
    const s = txt(x, Y + 14, sub, { 'font-size': 10.5, fill: '#6F6E69' }); g.appendChild(s);
    return { g, r, s };
  };
  const bLaptop = box(N.laptop, 'Laptop', 'rig_control.py');
  const bPi = box(N.pi, 'Pi Zero 2 W', 'pi_bridge.py');
  const bTeensy = box(N.teensy, 'Teensy 4.0', 'test_rig.ino');

  // props
  el('circle', { cx: N.props, cy: Y, r: 38, fill: '#fff', stroke: '#D97757', 'stroke-width': 2 });
  const blade = el('g', {});
  el('rect', { x: -32, y: -4, width: 64, height: 8, rx: 4, fill: '#141413' }, blade);
  el('circle', { cx: 0, cy: 0, r: 6, fill: '#D97757' }, blade);
  const propLabel = txt(N.props, Y + 58, 'props: off', { 'font-size': 12, 'font-weight': 600 });

  // watchdog bar under the Teensy
  txt(N.teensy, Y + 50, 'watchdog', { 'font-size': 10.5, fill: '#6F6E69', 'font-family': 'JetBrains Mono, monospace' });
  el('rect', { x: N.teensy - 55, y: Y + 56, width: 110, height: 8, rx: 4, fill: '#F0EEE6' });
  const wdBar = el('rect', { x: N.teensy - 55, y: Y + 56, width: 0, height: 8, rx: 4, fill: '#D97757' });
  el('line', { x1: N.teensy + 55, y1: Y + 52, x2: N.teensy + 55, y2: Y + 68, stroke: '#141413', 'stroke-width': 1 });
  const wdText = txt(N.teensy, Y + 82, '', { 'font-size': 11, fill: '#3D3D3A', 'font-family': 'JetBrains Mono, monospace' });

  const packetLayer = el('g', {});

  // ---------- state ----------
  let S;
  function reset() {
    S = { t: 0, sendT: 0, armed: false, throttle: 0, target: 0, wifi: true, frozen: false, lastCmd: 0, packets: [], angle: 0, stopped: '' };
    packetLayer.innerHTML = '';
    logEl.innerHTML = '';
    cut.style.display = 'none';
    links.wifi.setAttribute('stroke', '#3B6EA8');
    bPi.r.setAttribute('stroke', '#3B6EA8'); bPi.s.textContent = 'pi_bridge.py';
    setPressed();
    log('Laptop connected. Sending a command line every 20 ms.');
  }
  function log(msg, warn) {
    const li = document.createElement('li');
    const ms = Math.round((S.t / SLOW) * 1000);
    li.innerHTML = `<code>${String(ms).padStart(5, ' ')} ms</code> ${msg}`;
    if (warn) li.style.color = '#B4532F';
    logEl.prepend(li);
    while (logEl.children.length > 6) logEl.lastChild.remove();
  }
  function send(from, to, kind) {
    const c = el('circle', { r: kind === 'stop' ? 7 : 4.5, fill: kind === 'stop' ? '#B42318' : '#D97757', cx: N[from] + 55, cy: Y }, packetLayer);
    S.packets.push({ from, to, kind, t0: S.t, c });
  }

  function arrive(p) {
    if (p.to === 'pi') {
      if (S.frozen) return;                       // swallowed by the hung Pi
      send('pi', 'teensy', p.kind);
    } else if (p.to === 'teensy') {
      S.lastCmd = S.t;
      if (p.kind === 'stop') {
        if (S.armed) log('Teensy got STOP: props off instantly.', true);
        S.armed = false; S.throttle = 0; S.target = 0;
      } else if (p.kind === 'arm') {
        if (!S.armed) log('Teensy armed at zero throttle, then ramps smoothly.');
        S.armed = true; S.target = 0.6; S.stopped = '';
      }
    }
  }

  function step(dt) {
    S.t += dt;
    // laptop keeps sending while connected
    if (S.wifi) {
      S.sendT += dt;
      while (S.sendT >= CMD_EVERY) { S.sendT -= CMD_EVERY; send('laptop', 'pi', S.wantArm ? 'arm' : 'cmd'); }
    }
    // move packets (arrivals are handled after, since they can send new packets)
    const arrived = [];
    S.packets = S.packets.filter((p) => {
      const k = (S.t - p.t0) / HOP;
      if (p.from === 'laptop' && !S.wifi) { p.c.remove(); return false; }   // dropped mid-air
      if (k >= 1) { p.c.remove(); arrived.push(p); return false; }
      p.c.setAttribute('cx', N[p.from] + 55 + (N[p.to] - N[p.from] - 110) * k);
      p.c.setAttribute('cy', Y);
      return true;
    });
    arrived.forEach(arrive);
    // watchdog
    const quiet = S.t - S.lastCmd;
    if (S.armed && quiet > WATCHDOG) {
      S.armed = false; S.throttle = 0; S.target = 0;
      log('No command for 500 ms: watchdog stops the props.', true);
    }
    const frac = Math.min(quiet / WATCHDOG, 1);
    wdBar.setAttribute('width', 110 * frac);
    wdBar.setAttribute('fill', frac >= 1 ? '#B42318' : '#D97757');
    wdText.textContent = `last command ${Math.round((quiet / SLOW) * 1000)} ms ago`;
    // throttle smoothing (STOP is instant, everything else glides)
    S.throttle += (S.target - S.throttle) * (1 - Math.exp(-dt * 1.5));
    S.angle += dt * S.throttle * 1400;
    blade.setAttribute('transform', `translate(${N.props} ${Y}) rotate(${S.angle % 360})`);
    propLabel.textContent = S.armed ? `props: ${Math.round(S.throttle * 40 / 0.6)}% throttle` : 'props: off';
  }

  // ---------- controls ----------
  const btn = (k) => root.querySelector(`[data-k="${k}"]`);
  function setPressed() {
    btn('wifi').setAttribute('aria-pressed', String(!S.wifi));
    btn('freeze').setAttribute('aria-pressed', String(S.frozen));
  }
  btn('arm').addEventListener('click', () => {
    if (!S.wifi || S.frozen) { log('Reset first: the link is down.'); return; }
    S.wantArm = true;
    log('Operator presses A, then ↑: arm and raise throttle.');
  });
  btn('wifi').addEventListener('click', () => {
    if (!S.wifi) return;
    S.wifi = false; S.wantArm = false;
    cut.style.display = '';
    links.wifi.setAttribute('stroke', '#E7E5DE');
    log('Wi-Fi drops. pi_bridge sees the socket close and sends STOP.', true);
    if (!S.frozen) send('pi', 'teensy', 'stop');
    setPressed();
  });
  btn('freeze').addEventListener('click', () => {
    if (S.frozen) return;
    S.frozen = true;
    bPi.r.setAttribute('stroke', '#B42318'); bPi.s.textContent = 'hung';
    log('The Pi hangs. Nothing reaches the Teensy any more.', true);
    setPressed();
  });
  btn('reset').addEventListener('click', reset);

  // ---------- run ----------
  reset();
  let last = performance.now(), visible = false;
  new IntersectionObserver((e) => { visible = e[0].isIntersecting; last = performance.now(); }).observe(root);
  (function loop(now) {
    const dt = Math.min((now - last) / 1000, 0.05);
    last = now;
    if (visible) step(dt);
    requestAnimationFrame(loop);
  })(performance.now());
})();
