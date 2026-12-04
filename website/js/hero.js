// Home hero: a simplified Wall Street drives across the floor, spins up its
// props, flips onto the wall, loops around on it, and comes back down.
// Drawn as flat line-art on a 2D canvas with a fixed 3/4 camera.
//
// Robot proportions come from the CAD / layout dimensions (frame 364 x 557 mm,
// ducts 290 mm across, 360 mm apart, wheels 90 mm). Scaled up by RS so it reads.
// To change the route, edit FLOOR_PTS / WALL_PTS (meters, wall plane x-y,
// floor plane x-z; the wall is z = 0 and the floor is y = 0).

(function () {
  const canvas = document.getElementById('hero-canvas');
  if (!canvas) return;
  const ctx = canvas.getContext('2d');
  const reduceMotion = window.matchMedia('(prefers-reduced-motion: reduce)').matches;
  const D = Math.PI / 180;

  const C = {
    ink: '#141413', ink3: '#8A8984', wall: '#F7F5EF', grid: 'rgba(20,20,19,0.07)', corner: 'rgba(20,20,19,0.18)',
    orange: '#D97757', white: '#FFFFFF', side: '#ECEAE3', ductIn: '#F4F1EA',
    tire: '#2C2C2A', hub: '#45453F', batt: '#3D3D3A', battSide: '#2A2A28',
  };

  // ---------- vectors ----------
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const mul = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const clamp = (x, a, b) => Math.min(Math.max(x, a), b);
  const smooth = (t) => { t = clamp(t, 0, 1); return t * t * (3 - 2 * t); };

  // ---------- scene + robot dimensions (meters) ----------
  const WX = 2.4, WH = 2.3, FZ = 2.4;          // wall half-width, wall height, floor depth
  const RS = 1.5;                              // draw the robot this much bigger than life
  // Onshape "Full_Assembly (CF chassis)": wheels 188 mm x 23 mm, gimbal rings
  // 294 mm x 35 mm, props 279 mm. Frame size and duct spacing are from the
  // layout drawing until we have the assembled export.
  const R = {
    hw: 0.182 * RS, hl: 0.2785 * RS, thick: 0.014 * RS,
    wheelR: 0.094 * RS, wheelWd: 0.023 * RS, wheelU: 0.215 * RS, axle: 0.24 * RS,
    ductR: 0.147 * RS, ductH: 0.035 * RS, ductW: 0.18 * RS, propR: 0.139 * RS,
    battW: 0.048 * RS, battH: 0.04 * RS, battL: 0.124 * RS,
  };
  R.deck = R.wheelR * 0.75;
  R.ductV = R.deck + 0.075 * RS;
  const LW = R.axle;                           // contact center to axle
  const RW = R.wheelR;
  const LW2 = LW + RW;                         // contact center to the wall/floor when the car is at the corner

  // ---------- camera (orthographic 3/4 view) ----------
  const YAW = 24 * D, PITCH = 27 * D;
  const cy = Math.cos(YAW), sy = Math.sin(YAW), cp = Math.cos(PITCH), sp = Math.sin(PITCH);
  const TO_CAM = [cp * sy, sp, cp * cy];
  let W = 0, H = 0, dpr = 1, sc = 100, ox = 0, oy = 0;
  function rot(P) {
    const xr = P[0] * cy - P[2] * sy, zr = P[0] * sy + P[2] * cy;
    return [xr, -P[1] * cp + zr * sp, -(zr * cp + P[1] * sp)];
  }
  function proj(P) { const r = rot(P); return [ox + r[0] * sc, oy + r[1] * sc, r[2]]; }

  function resize() {
    const r = canvas.getBoundingClientRect();
    W = r.width; H = r.height;
    dpr = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr);
    const corners = [[-WX, 0, 0], [WX, 0, 0], [WX, WH, 0], [-WX, WH, 0], [-WX, 0, FZ], [WX, 0, FZ]];
    let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
    corners.forEach((c) => { const q = rot(c); x0 = Math.min(x0, q[0]); x1 = Math.max(x1, q[0]); y0 = Math.min(y0, q[1]); y1 = Math.max(y1, q[1]); });
    const mobile = W < 720;
    const tx0 = mobile ? -0.3 * W : 0.27 * W, tx1 = mobile ? 1.3 * W : 1.05 * W;
    const ty0 = mobile ? 0.4 * H : 40, ty1 = mobile ? 1.02 * H : H - 10;
    sc = Math.min((tx1 - tx0) / (x1 - x0), (ty1 - ty0) / (y1 - y0));
    ox = (tx0 + tx1) / 2 - ((x0 + x1) / 2) * sc;
    oy = (ty0 + ty1) / 2 - ((y0 + y1) / 2) * sc;
  }

  // ---------- route ----------
  function catmull(p0, p1, p2, p3, t) {
    const t2 = t * t, t3 = t2 * t;
    return [0, 1].map((i) => 0.5 * (2 * p1[i] + (-p0[i] + p2[i]) * t + (2 * p0[i] - 5 * p1[i] + 4 * p2[i] - p3[i]) * t2 + (-p0[i] + 3 * p1[i] - 3 * p2[i] + p3[i]) * t3));
  }
  function makePath(pts, d0, d1) {
    const last = pts[pts.length - 1];
    const P = [[pts[0][0] - d0[0] * 0.3, pts[0][1] - d0[1] * 0.3], ...pts, [last[0] + d1[0] * 0.3, last[1] + d1[1] * 0.3]];
    const S = [];
    for (let i = 1; i < P.length - 2; i++) for (let j = 0; j < 30; j++) S.push(catmull(P[i - 1], P[i], P[i + 1], P[i + 2], j / 30));
    S.push(last);
    const cum = [0];
    for (let i = 1; i < S.length; i++) cum.push(cum[i - 1] + Math.hypot(S[i][0] - S[i - 1][0], S[i][1] - S[i - 1][1]));
    return { S, cum, len: cum[cum.length - 1], d0, d1 };
  }
  function posAt(path, s) {
    s = clamp(s, 0, path.len);
    let lo = 0, hi = path.cum.length - 1;
    while (hi - lo > 1) { const m = (lo + hi) >> 1; if (path.cum[m] <= s) lo = m; else hi = m; }
    const t = (s - path.cum[lo]) / Math.max(path.cum[hi] - path.cum[lo], 1e-9);
    return [path.S[lo][0] + (path.S[hi][0] - path.S[lo][0]) * t, path.S[lo][1] + (path.S[hi][1] - path.S[lo][1]) * t];
  }
  function dirAt(path, s) {
    const a = posAt(path, s - 0.03), b = posAt(path, s + 0.03);
    let d = [b[0] - a[0], b[1] - a[1]];
    const k0 = clamp(s / 0.1, 0, 1), k1 = clamp((path.len - s) / 0.1, 0, 1);
    d = [d[0] * k0 * k1 + path.d0[0] * (1 - k0) + path.d1[0] * (1 - k1), d[1] * k0 * k1 + path.d0[1] * (1 - k0) + path.d1[1] * (1 - k1)];
    const l = Math.hypot(d[0], d[1]) || 1;
    return [d[0] / l, d[1] / l];
  }

  const X0 = -0.45, X1 = 1.1;    // where the car goes up / comes down
  const FLOOR_PTS = [[X1, LW2], [X1, 1.05], [0.7, 1.75], [-0.1, 1.9], [-0.75, 1.5], [X0, 1.05], [X0, LW2]];
  const WALL_PTS = [[X0, LW2], [X0, 0.9], [-0.05, 1.55], [0.3, 1.75], [0.7, 1.35], [0.3, 0.95], [-0.1, 1.35], [0.3, 1.75], [0.8, 1.65], [X1, 1.15], [X1, LW2]];
  const floorPath = makePath(FLOOR_PTS, [0, 1], [0, -1]);
  const wallPath = makePath(WALL_PTS, [0, 1], [0, -1]);

  const SEGS = [
    { kind: 'floor', dur: floorPath.len / 0.6 },
    { kind: 'spin', dur: 0.9 },
    { kind: 'flipUp', dur: 1.7 },
    { kind: 'wall', dur: wallPath.len / 0.42 },
    { kind: 'flipDown', dur: 1.7 },
  ];
  // eased progress along a path: a bit slower at both ends
  const ease = (x) => x - (0.6 * Math.sin(2 * Math.PI * x)) / (2 * Math.PI);

  function frame(p, n, f) { return { p, n, f, s: cross(f, n) }; }
  function onFloor(xz, d) { return frame([xz[0], 0, xz[1]], [0, 1, 0], [d[0], 0, d[1]]); }
  function onWall(xy, d) { return frame([xy[0], xy[1], 0], [0, 0, 1], [d[0], d[1], 0]); }

  // ---------- simulation state ----------
  const st = { seg: 0, t: 0, time: 0, roll: 0, steer: 0, prop: [0, 0], last: null, trail: [] };
  const TRAIL_LIFE = 18;

  function poseNow() {
    const seg = SEGS[st.seg];
    const x = st.t / seg.dur;
    let fr, gimbal = 0, throttle = 0.15, curv = 0;
    if (seg.kind === 'floor' || seg.kind === 'wall') {
      const path = seg.kind === 'floor' ? floorPath : wallPath;
      const s = ease(x) * path.len;
      const P = posAt(path, s), d = dirAt(path, s);
      const d2 = dirAt(path, s + 0.06);
      fr = seg.kind === 'floor' ? onFloor(P, d) : onWall(P, d);
      // signed curvature about the surface normal
      const f2 = seg.kind === 'floor' ? [d2[0], 0, d2[1]] : [d2[0], d2[1], 0];
      curv = dot(cross(fr.f, f2), fr.n) / 0.06;
      if (seg.kind === 'floor') {
        throttle = 0.15 + 0.85 * (1 - smooth(st.t / 1.2));
        gimbal = -0.3 * (1 - smooth(st.t / 1.0));
      } else {
        throttle = 0.85 + 0.1 * Math.sin(st.time * 2);
        gimbal = 0.3 + 0.1 * Math.sin(st.time * 1.3);
      }
    } else if (seg.kind === 'spin') {
      fr = onFloor([X0, LW2], [0, -1]);
      throttle = 0.15 + 0.85 * smooth(x);
      gimbal = 0.35 * smooth(x);
    } else if (seg.kind === 'flipUp') {
      const a = (Math.PI / 2) * smooth(x);
      // front wheel rolls up the wall while the rear stays on the floor, then the rear comes up
      fr = frame([X0, RW + LW * Math.sin(a) - RW * Math.cos(a), RW + LW * Math.cos(a) - RW * Math.sin(a)], [0, Math.cos(a), Math.sin(a)], [0, Math.sin(a), -Math.cos(a)]);
      throttle = 1;
      gimbal = 0.35 + 0.3 * Math.sin(Math.PI * x);
    } else {
      const a = (Math.PI / 2) * smooth(x);
      fr = frame([X1, RW + LW * Math.cos(a) - RW * Math.sin(a), RW + LW * Math.sin(a) - RW * Math.cos(a)], [0, Math.sin(a), Math.cos(a)], [0, -Math.cos(a), Math.sin(a)]);
      throttle = 1;
      gimbal = 0.3 - 0.6 * smooth(x);
    }
    return Object.assign(fr, { gimbal, throttle, curv });
  }

  function step(dt) {
    st.time += dt;
    st.t += dt;
    while (st.t >= SEGS[st.seg].dur) { st.t -= SEGS[st.seg].dur; st.seg = (st.seg + 1) % SEGS.length; }
    const pose = poseNow();
    if (st.last) st.roll += Math.hypot(...sub(pose.p, st.last));
    st.last = pose.p;
    const goal = clamp(-Math.atan(2 * LW * pose.curv), -0.45, 0.45);
    st.steer += (goal - st.steer) * (1 - Math.exp(-dt * 8));
    pose.steer = st.steer;
    st.prop[0] += dt * (3 + 45 * pose.throttle);
    st.prop[1] -= dt * (3 + 45 * pose.throttle);
    const tr = st.trail;
    if (!tr.length || Math.hypot(...sub(pose.p, tr[tr.length - 1].P)) > 0.02) tr.push({ P: pose.p, t: st.time });
    while (tr.length && st.time - tr[0].t > TRAIL_LIFE) tr.shift();
    return pose;
  }

  // ---------- geometry -> faces ----------
  // Faces are grouped into objects (chassis, each wheel, each duct...) and
  // drawn object by object. Sorting single faces by depth alone fails here: the
  // big flat chassis plate can sort in front of a duct that sits above it.
  // The camera always sees the car from its top side (floor, wall and mid-flip),
  // so the chassis plate is drawn first (layer 1) and everything mounted on or
  // beside it (layer 2) is ordered by object distance, then face by face.
  let curObj = 'misc', curLayer = 2;
  const object = (name, layer) => { curObj = name; curLayer = layer; };
  function face(F, pts, o) {
    const q = pts.map(proj);
    F.push({ q, fill: o.fill, stroke: o.stroke, lw: o.lw || 1, alpha: o.alpha, obj: curObj, layer: curLayer, depth: q.reduce((a, b) => a + b[2], 0) / q.length + (o.bias || 0) });
  }
  function facing(pts, center) {
    let nrm = cross(sub(pts[1], pts[0]), sub(pts[2], pts[0]));
    const cen = mul(pts.reduce((a, b) => add(a, b), [0, 0, 0]), 1 / pts.length);
    if (dot(nrm, sub(cen, center)) < 0) nrm = mul(nrm, -1);
    return dot(nrm, TO_CAM) > 0;
  }
  function box(F, T, c, h, top, side, stroke) {
    const P = [];
    for (const a of [-1, 1]) for (const b of [-1, 1]) for (const d of [-1, 1]) P.push(T(c[0] + a * h[0], c[1] + b * h[1], c[2] + d * h[2]));
    const center = T(c[0], c[1], c[2]);
    // index = a*4 + b*2 + d (a,b,d in {0,1})
    const quads = [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]];
    quads.forEach((qd, i) => {
      const pts = qd.map((k) => P[k]);
      if (facing(pts, center)) face(F, pts, { fill: i === 3 ? top : side, stroke, lw: 1.1 });
    });
  }
  // cylinder along local axis a, with e1/e2 spanning the circle
  function ring(T, c, a, e1, e2, r, hOff, th) {
    return T(c[0] + a[0] * hOff + (e1[0] * Math.cos(th) + e2[0] * Math.sin(th)) * r,
      c[1] + a[1] * hOff + (e1[1] * Math.cos(th) + e2[1] * Math.sin(th)) * r,
      c[2] + a[2] * hOff + (e1[2] * Math.cos(th) + e2[2] * Math.sin(th)) * r);
  }

  function buildRobot(pose) {
    const F = [];
    const { p, n, f, s } = pose;
    const T = (u, v, w) => [p[0] + s[0] * u + n[0] * v + f[0] * w, p[1] + s[1] * u + n[1] * v + f[1] * w, p[2] + s[2] * u + n[2] * v + f[2] * w];

    // soft shadow
    object('shadow', 0);
    face(F, [T(-R.hw * 1.1, 0.002, -R.hl - 0.05), T(R.hw * 1.1, 0.002, -R.hl - 0.05), T(R.hw * 1.1, 0.002, R.hl + 0.05), T(-R.hw * 1.1, 0.002, R.hl + 0.05)],
      { fill: 'rgba(20,20,19,0.07)', bias: 50 });

    // chassis + battery + gimbal towers
    object('chassis', 1);
    box(F, T, [0, R.deck, 0], [R.hw, R.thick / 2, R.hl], C.white, C.side, C.ink);
    object('battery', 2);
    box(F, T, [0, R.deck + R.thick / 2 + R.battH / 2, 0], [R.battW / 2, R.battH / 2, R.battL / 2], C.batt, C.battSide, C.ink);
    for (const k of [-1, 1]) for (const su of [-1, 1]) {
      const v0 = R.deck + R.thick / 2, v1 = R.ductV;
      object(`tower${k}${su}`, 2);
      box(F, T, [su * (R.ductR + 0.03), (v0 + v1) / 2, k * R.ductW], [0.012, (v1 - v0) / 2, 0.035], C.white, C.side, C.ink);
    }

    // wheels (front pair steers)
    for (const su of [-1, 1]) for (const sw of [-1, 1]) {
      object(`wheel${su}${sw}`, 2);
      const steer = sw > 0 ? pose.steer : 0;
      const cs = Math.cos(steer), sn = Math.sin(steer);
      const c = [su * R.wheelU, R.wheelR, sw * R.axle];
      const Tw = (u, v, w) => { const du = u - c[0], dw = w - c[2]; return T(c[0] + du * cs + dw * sn, v, c[2] - du * sn + dw * cs); };
      const a = [1, 0, 0], e1 = [0, 1, 0], e2 = [0, 0, 1], N = 16, hw = R.wheelWd / 2;
      const center = Tw(c[0], c[1], c[2]);
      for (let i = 0; i < N; i++) {
        const t0 = (i / N) * 2 * Math.PI, t1 = ((i + 1) / N) * 2 * Math.PI;
        const q = [ring(Tw, c, a, e1, e2, R.wheelR, -hw, t0), ring(Tw, c, a, e1, e2, R.wheelR, -hw, t1), ring(Tw, c, a, e1, e2, R.wheelR, hw, t1), ring(Tw, c, a, e1, e2, R.wheelR, hw, t0)];
        if (facing(q, center)) face(F, q, { fill: C.tire, stroke: C.tire, lw: 0.6 });
      }
      for (const sgn of [-1, 1]) {
        const cap = [];
        for (let i = 0; i < N; i++) cap.push(ring(Tw, c, a, e1, e2, R.wheelR, sgn * hw, (i / N) * 2 * Math.PI));
        if (facing(cap, center)) {
          face(F, cap, { fill: C.hub, stroke: C.ink, lw: 1 });
          const ang = st.roll / R.wheelR;
          face(F, [ring(Tw, c, a, e1, e2, R.wheelR * 0.75, sgn * hw * 1.01, ang), ring(Tw, c, a, e1, e2, R.wheelR * 0.75, sgn * hw * 1.01, ang + Math.PI)],
            { stroke: C.ink3, lw: 1.4, bias: -0.002 });
        }
      }
    }

    // ducts on their gimbals, with props
    for (const [idx, k] of [[0, -1], [1, 1]]) {
      object(`duct${idx}`, 2);
      const cg = Math.cos(pose.gimbal), sg = Math.sin(pose.gimbal);
      const dc = [0, R.ductV, k * R.ductW];
      const Td = (u, v, w) => T(dc[0] + u, dc[1] + v * cg - w * sg, dc[2] + v * sg + w * cg);
      const a = [0, 1, 0], e1 = [1, 0, 0], e2 = [0, 0, 1], N = 28, hh = R.ductH / 2, o = [0, 0, 0];
      const center = Td(0, 0, 0);
      const vis = [];
      const quads = [];
      for (let i = 0; i < N; i++) {
        const t0 = (i / N) * 2 * Math.PI, t1 = ((i + 1) / N) * 2 * Math.PI;
        const q = [ring(Td, o, a, e1, e2, R.ductR, -hh, t0), ring(Td, o, a, e1, e2, R.ductR, -hh, t1), ring(Td, o, a, e1, e2, R.ductR, hh, t1), ring(Td, o, a, e1, e2, R.ductR, hh, t0)];
        quads.push(q); vis.push(facing(q, center));
      }
      for (let i = 0; i < N; i++) {
        const q = quads[i];
        face(F, q, { fill: vis[i] ? C.white : C.ductIn, stroke: vis[i] ? C.white : C.ductIn, lw: 0.6 });
        face(F, [q[3], q[2]], { stroke: C.orange, lw: 1.6, bias: -0.001 });
        if (vis[i]) face(F, [q[0], q[1]], { stroke: C.orange, lw: 1.6, bias: -0.001 });
        if (vis[i] !== vis[(i + N - 1) % N]) face(F, [q[0], q[3]], { stroke: C.orange, lw: 1.6, bias: -0.001 });
      }
      // prop disc (blur), blades, motor
      const disc = [];
      for (let i = 0; i < 24; i++) disc.push(ring(Td, o, a, e1, e2, R.propR, 0.005, (i / 24) * 2 * Math.PI));
      face(F, disc, { fill: `rgba(20,20,19,${0.03 + 0.07 * pose.throttle})` });
      const th = st.prop[idx], bw = 0.018;
      const tip = (sgn) => [Math.cos(th) * R.propR * sgn, Math.sin(th) * R.propR * sgn];
      const side = [-Math.sin(th) * bw, Math.cos(th) * bw];
      const [t1x, t1z] = tip(1), [t2x, t2z] = tip(-1);
      face(F, [Td(t1x + side[0], 0.01, t1z + side[1]), Td(t1x - side[0], 0.01, t1z - side[1]), Td(t2x - side[0], 0.01, t2z - side[1]), Td(t2x + side[0], 0.01, t2z + side[1])],
        { fill: C.ink, alpha: 1 - 0.7 * pose.throttle, bias: -0.002 });
      const hub = [];
      for (let i = 0; i < 12; i++) hub.push(ring(Td, o, a, e1, e2, 0.03, 0.02, (i / 12) * 2 * Math.PI));
      face(F, hub, { fill: C.ink, bias: -0.003 });
      // cross-beam that holds the motor
      face(F, [Td(-R.ductR, -0.01, -0.012), Td(R.ductR, -0.01, -0.012), Td(R.ductR, -0.01, 0.012), Td(-R.ductR, -0.01, 0.012)], { fill: C.side, stroke: C.ink3, lw: 0.8 });
    }
    return F;
  }

  // ---------- drawing ----------
  function poly(pts) {
    ctx.beginPath();
    pts.forEach((P, i) => { const q = proj(P); if (i) ctx.lineTo(q[0], q[1]); else ctx.moveTo(q[0], q[1]); });
    ctx.closePath();
  }
  function line(a, b) { const p = proj(a), q = proj(b); ctx.moveTo(p[0], p[1]); ctx.lineTo(q[0], q[1]); }

  function drawEnv() {
    poly([[-WX, 0, 0], [WX, 0, 0], [WX, WH, 0], [-WX, WH, 0]]);
    ctx.fillStyle = C.wall; ctx.fill();
    ctx.beginPath();
    ctx.strokeStyle = C.grid; ctx.lineWidth = 1;
    for (let x = -WX; x <= WX + 1e-6; x += 0.25) { line([x, 0, 0], [x, WH, 0]); line([x, 0, 0], [x, 0, FZ]); }
    for (let y = 0.25; y <= WH + 1e-6; y += 0.25) line([-WX, y, 0], [WX, y, 0]);
    for (let z = 0.25; z <= FZ + 1e-6; z += 0.25) line([-WX, 0, z], [WX, 0, z]);
    ctx.stroke();
    ctx.beginPath(); ctx.strokeStyle = C.corner; ctx.lineWidth = 1.5;
    line([-WX, 0, 0], [WX, 0, 0]); ctx.stroke();
  }
  function drawFade() {
    // fade the room into the page at the edges
    const c = proj([0.25, 0.7, 0.4]);
    const g = ctx.createRadialGradient(c[0], c[1], Math.min(W, H) * 0.18, c[0], c[1], Math.max(W, H) * 0.62);
    g.addColorStop(0, 'rgba(255,255,255,0)');
    g.addColorStop(1, 'rgba(255,255,255,1)');
    ctx.fillStyle = g; ctx.fillRect(0, 0, W, H);
  }
  function drawTrail() {
    const tr = st.trail;
    ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    ctx.lineWidth = Math.max(2, sc * 0.012);
    for (let i = 1; i < tr.length; i++) {
      const a = 1 - (st.time - tr[i].t) / TRAIL_LIFE;
      if (a <= 0) continue;
      const p = proj(tr[i - 1].P), q = proj(tr[i].P);
      ctx.strokeStyle = `rgba(217,119,87,${(a * 0.9).toFixed(3)})`;
      ctx.beginPath(); ctx.moveTo(p[0], p[1]); ctx.lineTo(q[0], q[1]); ctx.stroke();
    }
  }
  function draw(pose) {
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, W, H);
    drawEnv();
    drawTrail();
    drawFade();
    // order objects (layer, then far to near), then faces inside each object
    const groups = new Map();
    for (const fc of buildRobot(pose)) {
      if (!groups.has(fc.obj)) groups.set(fc.obj, { layer: fc.layer, faces: [], sum: 0 });
      const g = groups.get(fc.obj);
      g.faces.push(fc); g.sum += fc.depth;
    }
    const F = [...groups.values()]
      .map((g) => ({ ...g, depth: g.sum / g.faces.length }))
      .sort((a, b) => a.layer - b.layer || b.depth - a.depth)
      .flatMap((g) => g.faces.sort((a, b) => b.depth - a.depth));
    ctx.lineJoin = 'round';
    for (const fc of F) {
      ctx.globalAlpha = fc.alpha == null ? 1 : fc.alpha;
      ctx.beginPath();
      fc.q.forEach((q, i) => (i ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1])));
      if (fc.q.length > 2) ctx.closePath();
      if (fc.fill) { ctx.fillStyle = fc.fill; ctx.fill(); }
      if (fc.stroke) { ctx.strokeStyle = fc.stroke; ctx.lineWidth = fc.lw; ctx.stroke(); }
    }
    ctx.globalAlpha = 1;
  }

  // ---------- run ----------
  resize();
  window.addEventListener('resize', resize);

  // start partway along the floor with some trail already drawn
  const warm = reduceMotion ? SEGS[0].dur + SEGS[1].dur + SEGS[2].dur + SEGS[3].dur * 0.45 : SEGS[0].dur * 0.55;
  let pose;
  for (let t = 0; t < warm; t += 1 / 30) pose = step(1 / 30);
  draw(pose);
  if (reduceMotion) { window.addEventListener('resize', () => draw(pose)); return; }

  let visible = true, last = performance.now();
  new IntersectionObserver((e) => { visible = e[0].isIntersecting; last = performance.now(); }).observe(canvas);
  function loop(now) {
    const dt = Math.min((now - last) / 1000, 0.05);
    last = now;
    if (visible) draw(step(dt));
    requestAnimationFrame(loop);
  }
  requestAnimationFrame(loop);
})();
