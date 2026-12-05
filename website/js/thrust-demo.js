// Mechanical page demo: how much thrust does the car need to hold on?
// Force balance along the surface (see the analysis section):
//   mu (m g cos(a) + T cos(t)) + T sin(t) >= m g sin(a)
//   => T >= m g (sin a - mu cos a) / (mu cos t + sin t)
// a = surface angle, t = duct tilt away from the surface normal.

(function () {
  const root = document.getElementById('thrust-demo');
  if (!root) return;
  const $ = (id) => root.querySelector(`[data-k="${id}"]`);
  const svg = root.querySelector('svg');
  const NS = 'http://www.w3.org/2000/svg';
  const D = Math.PI / 180;
  const el = (tag, attrs, parent = svg) => {
    const e = document.createElementNS(NS, tag);
    Object.entries(attrs).forEach(([k, v]) => e.setAttribute(k, v));
    parent.appendChild(e);
    return e;
  };

  // static pieces
  el('defs', {}).innerHTML = `
    <marker id="td-a" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,0 L10,5 L0,10 z" fill="#D97757"/></marker>
    <marker id="td-g" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,0 L10,5 L0,10 z" fill="#3D3D3A"/></marker>
    <pattern id="td-h" width="8" height="8" patternUnits="userSpaceOnUse" patternTransform="rotate(45)"><line x1="0" y1="0" x2="0" y2="8" stroke="#E7E5DE" stroke-width="3"/></pattern>`;
  const ground = el('polygon', { fill: 'url(#td-h)' });
  const surf = el('line', { stroke: '#6F6E69', 'stroke-width': 2 });
  const car = el('g', {});
  el('rect', { x: -46, y: -10, width: 92, height: 14, rx: 3, fill: '#fff', stroke: '#141413', 'stroke-width': 1.5 }, car);
  [-30, 30].forEach((x) => el('circle', { cx: x, cy: 8, r: 8, fill: '#2C2C2A' }, car));
  const duct = el('g', {}, car);
  el('rect', { x: -20, y: -26, width: 40, height: 12, rx: 2, fill: '#fff', stroke: '#D97757', 'stroke-width': 2 }, duct);
  const gArrow = el('line', { stroke: '#3D3D3A', 'stroke-width': 2.5, 'marker-end': 'url(#td-g)' });
  const tArrow = el('line', { stroke: '#D97757', 'stroke-width': 3.5, 'marker-end': 'url(#td-a)' });
  const gLabel = el('text', { 'font-size': 12, fill: '#3D3D3A', 'font-weight': 600 });
  const tLabel = el('text', { 'font-size': 12, fill: '#B4532F', 'font-weight': 700 });
  const angLabel = el('text', { x: 14, y: 24, 'font-size': 12, fill: '#6F6E69', 'font-family': 'JetBrains Mono, monospace' });

  const CX = 250, CY = 170, PX_PER_KG = 55;
  const line = (e, x1, y1, x2, y2) => { e.setAttribute('x1', x1); e.setAttribute('y1', y1); e.setAttribute('x2', x2); e.setAttribute('y2', y2); };

  function update() {
    const a = +$('alpha').value * D, t = +$('tilt').value * D, mu = +$('mu').value, m = +$('mass').value;
    const avail = +$('cap').value;
    $('alpha-o').textContent = `${$('alpha').value}°`;
    $('tilt-o').textContent = `${$('tilt').value}°`;
    $('mu-o').textContent = mu.toFixed(2);
    $('mass-o').textContent = `${m.toFixed(1)} kg`;

    const pull = m * (Math.sin(a) - mu * Math.cos(a));       // kg-force that friction alone can't hold
    const need = pull <= 0 ? 0 : pull / (mu * Math.cos(t) + Math.sin(t));
    const best = Math.atan(1 / mu);
    const needBest = pull <= 0 ? 0 : pull / Math.sqrt(1 + mu * mu);
    const holds = need <= avail;
    $('need').textContent = `${need.toFixed(2)} kg`;
    $('best').textContent = `${(best / D).toFixed(0)}° → ${needBest.toFixed(2)} kg`;
    $('margin').textContent = need === 0 ? 'friction alone' : `${(avail / need).toFixed(2)}×`;
    $('status').textContent = holds ? 'Holds on' : 'Slides off';
    $('status-box').className = holds ? 'good' : 'bad';
    $('margin-box').className = holds ? 'good' : 'bad';

    // drawing: surface rises to the right at angle a; n points away from it
    const u = [Math.cos(a), -Math.sin(a)], n = [-Math.sin(a), -Math.cos(a)];
    const cpt = [CX - n[0] * 18, CY - n[1] * 18];
    const far = 600;
    line(surf, cpt[0] - u[0] * far, cpt[1] - u[1] * far, cpt[0] + u[0] * far, cpt[1] + u[1] * far);
    const p1 = [cpt[0] - u[0] * far, cpt[1] - u[1] * far], p2 = [cpt[0] + u[0] * far, cpt[1] + u[1] * far];
    ground.setAttribute('points', [p1, p2, [p2[0] - n[0] * far, p2[1] - n[1] * far], [p1[0] - n[0] * far, p1[1] - n[1] * far]].map((p) => p.join(',')).join(' '));
    car.setAttribute('transform', `translate(${CX} ${CY}) rotate(${-a / D})`);
    duct.setAttribute('transform', `rotate(${-t / D} 0 -20)`);

    // gravity straight down; thrust into the surface and up the slope
    const gl = Math.min(m * PX_PER_KG, 150);
    line(gArrow, CX, CY, CX, CY + gl);
    gLabel.setAttribute('x', CX + 8); gLabel.setAttribute('y', CY + gl - 4);
    gLabel.textContent = `weight ${m.toFixed(1)} kg`;
    const dir = [-n[0] * Math.cos(t) + u[0] * Math.sin(t), -n[1] * Math.cos(t) + u[1] * Math.sin(t)];
    const tl = Math.min(need * PX_PER_KG, 170);
    tArrow.style.display = need > 0.01 ? '' : 'none';
    tLabel.style.display = need > 0.01 ? '' : 'none';
    // draw the thrust arrow ending at the car, so it reads as a push
    line(tArrow, CX - dir[0] * (tl + 20), CY - dir[1] * (tl + 20), CX - dir[0] * 20, CY - dir[1] * 20);
    tLabel.setAttribute('x', CX - dir[0] * (tl + 26) + (dir[0] > 0 ? -60 : 6));
    tLabel.setAttribute('y', CY - dir[1] * (tl + 26));
    tLabel.textContent = `thrust ${need.toFixed(2)} kg`;
    angLabel.textContent = `surface ${$('alpha').value}° · tilt ${$('tilt').value}°`;
  }

  root.querySelectorAll('input, select').forEach((i) => i.addEventListener('input', update));
  root.querySelector('[data-k="optimal"]').addEventListener('click', () => {
    $('tilt').value = Math.round(Math.atan(1 / +$('mu').value) / D);
    update();
  });
  update();
})();
