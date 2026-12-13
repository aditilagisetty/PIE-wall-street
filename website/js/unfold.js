// Home page: the car drives into frame, then scrolling takes it apart one
// subsystem at a time (the .step cards in index.html drive the sequence).
//
// USING OUR REAL CAD
//   1. Onshape: right-click the top-level assembly tab > Export > Format: GLTF,
//      binary (.glb). Export the WHOLE robot as one file so every part keeps its
//      assembled position and name. Hide screws/fasteners first to keep it small.
//   2. Save it as media/model/wallstreet.glb (keep it under ~25 MB).
//   3. Reload the home page. If the car comes in on its side, change MODEL_ROTATION.
//   4. If a step highlights the wrong parts, edit PART_GROUPS: each part goes to
//      the first group whose pattern matches its name or any assembly it's in.
//      Open the browser console and run  __wallstreet.names()  to list them.
// Until the .glb exists, a stand-in built from our layout dimensions is shown.

import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

const MODEL_URL = 'media/model/wallstreet.glb';
const MODEL_ROTATION = { x: 0, y: 0, z: 0 };    // degrees, applied to the loaded .glb
// Names below match the "Full_Assembly (CF chassis)" Onshape parts ("gimbal
// ring 3" is the 294 mm ring around each prop). Anything unmatched counts as
// chassis. The per-part build in js/cad-assembly.js sets groups explicitly.
const PART_GROUPS = [                           // first match wins
  ['props',       /prop|blade/i],
  ['motors',      /motor|v3115|stator|bell|shaft|thrust.?washer|bearing|marking.?label/i],
  ['ducts',       /duct|shroud|gimbal ring|inner gimbal/i],
  ['chassis',     /batt|lipo/i],
  ['chassis', /electronic|teensy|raspberry|\bpi\b|imu|icm|vl53|tof|sensor|pcb|\besc\b|buck|lm2596|switch|xt90|splitter|perf/i],
  ['wheels',      /whe+l+|tire|tyre|knuckle|steer|tie.?rod|linkage/i],
  ['gimbal',      /gimbal|servo|yoke|trunnion/i],
  ['chassis',     /frame|chassis|extrusion|corner node|rail|plate|deck|bracket|base|tube|rod|mount|body/i],
];
const ROCK_GROUPS = ['props', 'motors', 'ducts'];   // these tilt together when the gimbal step is on
const LIFT = { props: 0.5, motors: 0.28, ducts: 0.12 }; // extra upward travel when exploded (x radius)
const FADED_OPACITY = 0.12;
const ACCENT = new THREE.Color(0xd97757);

// ---------- renderer / scene ----------
const section = document.getElementById('unfold');
const stage = section.querySelector('.unfold-stage');
const canvas = document.getElementById('unfold-canvas');
// index.html shows a still picture instead (class "no3d") if this script never
// starts, or if the browser can't make a WebGL context (hardware acceleration
// off, old browser, blocked CDN).
section.classList.add('started');
section.classList.remove('no3d');
let renderer;
try {
  renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
} catch (err) {
  if (window.__unfoldFail) window.__unfoldFail();
  throw err;
}
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setClearColor(0xffffff, 0);
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.NeutralToneMapping;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;

const scene = new THREE.Scene();
scene.fog = new THREE.Fog(0xffffff, 3, 7);
const camera = new THREE.PerspectiveCamera(32, 1, 0.01, 50);
scene.add(new THREE.HemisphereLight(0xffffff, 0xe9e4da, 1.6));
const key = new THREE.DirectionalLight(0xffffff, 2.0);
key.position.set(1.5, 3, 2);
key.castShadow = true;
key.shadow.mapSize.set(2048, 2048);
key.shadow.bias = -0.0005;
scene.add(key);
scene.add(key.target);
const fill = new THREE.DirectionalLight(0xfff1ea, 0.6);
fill.position.set(-2, 1.2, -2);
scene.add(fill);

const controls = new OrbitControls(camera, canvas);
controls.enabled = false;
controls.enableZoom = false;      // the mouse wheel keeps scrolling the page
controls.enablePan = false;
controls.enableDamping = true;

// ---------- step cards ----------
const cards = [...section.querySelectorAll('.step')];
const stops = cards.map((c) => {
  const [az, el, dist] = (c.dataset.cam || '30 25 2.4').split(/\s+/).map(Number);
  return {
    groups: (c.dataset.group || 'all').split(/\s+/),
    az: THREE.MathUtils.degToRad(az),
    el: THREE.MathUtils.degToRad(el),
    dist,
    explode: parseFloat(c.dataset.explode || '0'),
    free: c.dataset.free === 'true',
  };
});
const dotsEl = section.querySelector('.step-dots');
cards.forEach(() => dotsEl.appendChild(document.createElement('span')));
const dots = [...dotsEl.children];
const titleEl = section.querySelector('.unfold-title');

function sizeSection() { section.style.height = `${stops.length * 85 + 60}vh`; }
sizeSection();

let enter = 0, progress = 0;
function readScroll() {
  const r = section.getBoundingClientRect();
  const vh = window.innerHeight;
  enter = THREE.MathUtils.clamp(1 - r.top / vh, 0, 1);
  const span = r.height - vh;
  progress = span > 0 ? THREE.MathUtils.clamp(-r.top / span, 0, 1) : 0;
}
window.addEventListener('scroll', readScroll, { passive: true });

// ---------- model state ----------
const model = new THREE.Group();
scene.add(model);
let parts = [];                 // { node, group, base, ex, mats, pop }
const groupCenters = {};        // group -> Vector3 (model space)
let radius = 0.4;
let modelHeight = 0.2;
const pivots = [];              // { node, axis } tilt with the gimbal
const spinners = [];            // { node, dir } spin the props
let ready = false;

function groupOf(obj) {
  for (let o = obj; o; o = o.parent) {
    if (o.userData.group) return o.userData.group;
    const name = (o.name || '').replace(/_/g, ' ');   // the loader turns spaces into underscores
    for (const [g, re] of PART_GROUPS) if (re.test(name)) return g;
  }
  return 'chassis';
}

const centerOf = (obj) => new THREE.Box3().setFromObject(obj).getCenter(new THREE.Vector3());
function centerOfList(list) {
  const b = new THREE.Box3();
  list.forEach((o) => b.expandByObject(o));
  return b.getCenter(new THREE.Vector3());
}

// meshes: every mesh is a direct child of `model`, with its group decided.
function finishModel(meshes, joints = []) {
  model.updateMatrixWorld(true);
  const box = new THREE.Box3().setFromObject(model);
  const sphere = box.getBoundingSphere(new THREE.Sphere());
  radius = sphere.radius;
  modelHeight = box.max.y - box.min.y;
  const center = sphere.center.clone();
  scene.fog.near = radius * 5;
  scene.fog.far = radius * 10;

  // floor that only shows the shadow
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(radius * 12, radius * 12), new THREE.ShadowMaterial({ opacity: 0.1 }));
  floor.rotation.x = -Math.PI / 2;
  floor.position.y = box.min.y - 0.0005;
  floor.receiveShadow = true;
  scene.add(floor);
  const grid = new THREE.GridHelper(radius * 16, 64, 0xe2dfd6, 0xefede6);
  grid.position.y = box.min.y - 0.001;
  scene.add(grid);
  const s = key.shadow.camera;
  s.left = s.bottom = -radius * 2.5; s.right = s.top = radius * 2.5;
  s.near = 0.01; s.far = radius * 12;
  key.position.copy(center).add(new THREE.Vector3(radius * 2, radius * 5, radius * 2.5));
  key.target.position.copy(center);
  s.updateProjectionMatrix();

  meshes.forEach((m) => { m.castShadow = true; m.userData.group = m.userData.group || groupOf(m); });

  // gimbal pivots: split the duct assemblies into two sides along whichever
  // horizontal axis separates them most, tilt each about the other axis
  const rockers = meshes.filter((m) => ROCK_GROUPS.includes(m.userData.group));
  const movers = new Set(meshes);
  if (joints.length) {
    // joints read from the Onshape mates (js/cad-assembly.js); parents come first
    const nodes = {};
    var units = [];
    joints.forEach((jt) => {
      const node = new THREE.Group();
      node.position.copy(jt.origin);
      model.add(node);
      if (jt.parent) nodes[jt.parent].attach(node);
      nodes[jt.name] = node;
      const mine = meshes.filter((m) => m.userData.joint === jt.name);
      mine.forEach((m) => node.attach(m));
      if (jt.type === 'unit') {
        units.push(node);
      } else if (jt.type === 'tilt') {
        pivots.push({ node, axis: jt.axis, rest: THREE.MathUtils.degToRad(jt.rest || 0) });
      } else if (mine.length) {
        // a spinning part explodes as one piece, so it doesn't orbit
        mine.forEach((m) => movers.delete(m));
        node.userData.group = mine[0].userData.group;
        node.userData.meshes = mine;
        movers.add(node);
        // radius from the part's own geometry (its on-screen box changes as spokes turn)
        const g0 = mine[0].geometry;
        g0.computeBoundingBox();
        const gs = g0.boundingBox.getSize(new THREE.Vector3());
        const scale = mine[0].getWorldScale(new THREE.Vector3()).x;
        spinners.push({ node, axis: jt.axis, dir: jt.dir || 1, type: jt.type, radius: (Math.max(gs.x, gs.y, gs.z) / 2) * scale });
      }
    });
    // rest poses go on after every joint exists, so children turn with their gimbal
    pivots.forEach((pv) => {
      pv.node.userData.tilt = pv.rest;
      pv.node.quaternion.setFromAxisAngle(pv.axis, pv.rest);
    });
    model.updateMatrixWorld(true);
  } else if (rockers.length) {
    const cs = rockers.map(centerOf);
    const mean = cs.reduce((a, v) => a.add(v), new THREE.Vector3()).divideScalar(cs.length);
    const spread = (k) => cs.reduce((a, v) => a + (v[k] - mean[k]) ** 2, 0);
    const split = spread('x') > spread('z') ? 'x' : 'z';
    const tilt = split === 'x' ? new THREE.Vector3(0, 0, 1) : new THREE.Vector3(1, 0, 0);
    [-1, 1].forEach((side) => {
      const mine = rockers.filter((m, i) => Math.sign(cs[i][split] - mean[split] || 1) === side);
      if (!mine.length) return;
      const pivot = new THREE.Group();
      pivot.position.copy(centerOfList(mine));
      model.add(pivot);
      pivots.push({ node: pivot, axis: tilt, side });
      const props = mine.filter((m) => m.userData.group === 'props');
      mine.filter((m) => m.userData.group !== 'props').forEach((m) => pivot.attach(m));
      if (props.length) {
        const spinner = new THREE.Group();
        spinner.position.copy(centerOfList(props));
        model.add(spinner);
        pivot.attach(spinner);
        props.forEach((m) => { spinner.attach(m); movers.delete(m); });
        spinner.userData.group = 'props';
        spinner.userData.meshes = props;
        // spin about the prop's thinnest direction (props may be tilted in the CAD)
        const g = props[0].geometry;
        g.computeBoundingBox();
        const ext = g.boundingBox.getSize(new THREE.Vector3());
        const local = ext.x <= ext.y && ext.x <= ext.z ? new THREE.Vector3(1, 0, 0) : ext.y <= ext.z ? new THREE.Vector3(0, 1, 0) : new THREE.Vector3(0, 0, 1);
        const axis = local.transformDirection(props[0].matrixWorld);
        spinners.push({ node: spinner, dir: side, axis });
        movers.add(spinner);
      }
    });
  }

  // one material per mesh so each part can fade on its own
  meshes.forEach((m) => {
    const list = Array.isArray(m.material) ? m.material : [m.material];
    const mats = list.map((mat) => {
      const c = mat.clone();
      c.userData.baseOpacity = mat.opacity ?? 1;
      c.userData.baseEmissive = c.emissive ? c.emissive.clone() : null;
      return c;
    });
    m.material = Array.isArray(m.material) ? mats : mats[0];
    m.userData.mats = mats;
  });

  // parts: things that move when exploded
  model.updateMatrixWorld(true);
  const sums = {};
  movers.forEach((node) => {
    const group = node.userData.group;
    const c = centerOf(node);
    (sums[group] ||= []).push(c);
    const dir = c.clone().sub(center);
    dir.y = Math.max(dir.y, 0) + radius * 0.35;
    dir.normalize().multiplyScalar(radius * 0.6);
    dir.y += radius * (LIFT[group] || 0);
    const meshesOf = node.userData.meshes || [node];
    parts.push({
      node, group, base: node.position.clone(), ex: dir, pop: 0,
      mats: meshesOf.flatMap((m) => m.userData.mats),
    });
  });
  // each gimbal unit moves as one piece (so the ring stays on its pivots and the
  // motor on its bar); its own parts only separate when the whole car explodes
  if (joints.length) {
    (units || []).forEach((u) => {
      const inside = parts.filter((p) => {
        for (let o = p.node.parent; o && o !== model; o = o.parent) if (o === u) return true;
        return false;
      });
      if (!inside.length) return;
      const ex = inside.reduce((a, p) => a.add(p.ex), new THREE.Vector3()).divideScalar(inside.length);
      inside.forEach((p) => { p.ex.sub(ex); p.inner = true; });
      parts.push({ node: u, group: 'gimbal', groups: ['gimbal', 'ducts', 'props', 'motors'], base: u.position.clone(), ex, pop: 0, mats: [] });
    });
  }
  Object.entries(sums).forEach(([g, list]) => {
    groupCenters[g] = list.reduce((a, v) => a.add(v), new THREE.Vector3()).divideScalar(list.length);
  });
  groupCenters.all = center.clone();

  camTarget.copy(center);
  camPos.copy(orbitPoint(stops[0], center));
  camera.position.copy(camPos);
  camera.lookAt(camTarget);
  section.querySelector('.unfold-loading')?.remove();
  window.__wallstreet = {
    parts, groupCenters, THREE, camera, scene, renderer,
    names: () => console.table(meshes.map((m) => ({ mesh: m.name, group: m.userData.group }))),
  };
  ready = true;
  section.classList.add('ready');
  readScroll();
}

// ---------- load the real CAD, or build the stand-in ----------
// 1. media/model/wallstreet.glb (a single-file export of the whole assembly)
// 2. otherwise the per-part exports, put together by js/cad-assembly.js
// 3. otherwise the stand-in
const loader = new GLTFLoader();
const loadingEl = section.querySelector('.unfold-loading');
loader.load(MODEL_URL, (gltf) => useRoot(gltf.scene), undefined, () => {
  loadAssembly().then(useRoot).catch((err) => {
    console.warn('Wall Street CAD: falling back to the stand-in.', err);
    const note = section.querySelector('.unfold-note'); if (note) note.hidden = false;
    finishModel(buildStandIn());
  });
});

async function loadAssembly() {
  const { PART_DIR, GROUPS, PLACEMENTS, JOINTS = [], PALETTE = {}, COLORS = {} } = await import('./cad-assembly.js');
  const paletteMats = {};
  const paletteMat = (key) => (paletteMats[key] ||= new THREE.MeshStandardMaterial({ ...PALETTE[key], side: THREE.DoubleSide }));
  const recolor = (file, sceneRoot) => {
    const spec = COLORS[file];
    if (!spec) return;
    sceneRoot.traverse((o) => {
      if (!o.isMesh) return;
      const key = typeof spec === 'string' ? spec : (spec[o.name] || spec[(o.parent && o.parent.name) || ''] || spec.default);
      if (key && PALETTE[key]) o.material = paletteMat(key);
    });
  };
  const rows = PLACEMENTS.trim().split('\n').map((line) => {
    const [file, nums, joint] = line.trim().split(':');
    const v = nums.split(',').map(Number);
    // translations are in mm, the part files in metres
    const m = new THREE.Matrix4().set(
      v[0], v[1], v[2], v[3] / 1000,
      v[4], v[5], v[6], v[7] / 1000,
      v[8], v[9], v[10], v[11] / 1000,
      0, 0, 0, 1,
    );
    return { file, m, joint };
  });
  const files = [...new Set(rows.map((r) => r.file))];
  let done = 0;
  const scenes = {};
  await Promise.all(files.map((f) => loader.loadAsync(encodeURI(PART_DIR + f + '.glb')).then((g) => {
    done += 1;
    if (loadingEl) loadingEl.textContent = `Loading CAD… ${done}/${files.length}`;
    g.scene.traverse((o) => { if (o.isMesh && !o.geometry.attributes.normal) o.geometry.computeVertexNormals(); });
    recolor(f, g.scene);
    mergePrimitives(g.scene);
    scenes[f] = g.scene;
  })));
  const root = new THREE.Group();          // metres, Onshape axes (z up)
  rows.forEach(({ file, m, joint }) => {
    const copy = scenes[file].clone(true);
    copy.name = file;
    if (GROUPS[file]) copy.userData.group = GROUPS[file];
    if (joint) copy.userData.joint = joint;
    copy.applyMatrix4(m);
    root.add(copy);
  });
  // joint markers: two empty points per joint (origin, origin + axis) that ride
  // along through the re-orienting and scaling in useRoot
  root.userData.joints = JOINTS.map((jt) => {
    const a = new THREE.Object3D();
    a.position.fromArray(jt.origin).multiplyScalar(0.001);
    const b = new THREE.Object3D();
    b.position.copy(a.position).add(new THREE.Vector3().fromArray(jt.axis).normalize().multiplyScalar(0.1));
    root.add(a, b);
    return { ...jt, a, b };
  });
  return root;
}

// Onshape stores every face of a part as its own primitive, which three.js
// loads as one mesh per face. Merge them back into one mesh per part (and
// material) so parts explode as a whole and the page draws ~100 meshes, not ~8000.
function mergePrimitives(root) {
  const groups = [];
  root.traverse((o) => {
    const kids = o.children.filter((c) => c.isMesh && !c.isSkinnedMesh);
    if (kids.length > 1) groups.push([o, kids]);
  });
  groups.forEach(([parent, kids]) => {
    const byMat = new Map();
    kids.forEach((k) => {
      const key = Array.isArray(k.material) ? null : k.material.uuid;
      if (!key) return;
      if (!byMat.has(key)) byMat.set(key, []);
      byMat.get(key).push(k);
    });
    byMat.forEach((list) => {
      if (list.length < 2) return;
      const allIndexed = list.every((k) => k.geometry.index);
      const geos = list.map((k) => {
        k.updateMatrix();
        const g = allIndexed || !k.geometry.index ? k.geometry.clone() : k.geometry.toNonIndexed();
        g.applyMatrix4(k.matrix);
        return g;
      });
      const keep = Object.keys(geos[0].attributes).filter((n) => geos.every((g) => g.attributes[n]));
      geos.forEach((g) => {
        Object.keys(g.attributes).forEach((n) => { if (!keep.includes(n)) g.deleteAttribute(n); });
        g.morphAttributes = {};
      });
      const merged = mergeGeometries(geos, false);
      if (!merged) return;
      const mesh = new THREE.Mesh(merged, list[0].material);
      mesh.name = parent.name;
      list.forEach((k) => parent.remove(k));
      parent.add(mesh);
    });
  });
}

function useRoot(root) {
  {
    mergePrimitives(root);
    root.rotation.set(
      THREE.MathUtils.degToRad(MODEL_ROTATION.x),
      THREE.MathUtils.degToRad(MODEL_ROTATION.y),
      THREE.MathUtils.degToRad(MODEL_ROTATION.z),
    );
    // Onshape exports Z-up; the car is shortest top to bottom, so if its
    // shortest side is along z, stand it up (skip if MODEL_ROTATION is set)
    const raw = new THREE.Box3().setFromObject(root).getSize(new THREE.Vector3());
    if (!MODEL_ROTATION.x && !MODEL_ROTATION.y && !MODEL_ROTATION.z && raw.z < raw.y && raw.z < raw.x) {
      root.rotation.x = -Math.PI / 2;
    }
    // normalize size and sit it on y = 0
    const b = new THREE.Box3().setFromObject(root);
    root.scale.multiplyScalar(0.75 / b.getSize(new THREE.Vector3()).length());
    const b2 = new THREE.Box3().setFromObject(root);
    const c = b2.getCenter(new THREE.Vector3());
    root.position.sub(new THREE.Vector3(c.x, b2.min.y, c.z));
    model.add(root);
    model.updateMatrixWorld(true);
    const meshes = [];
    root.traverse((o) => { if (o.isMesh) meshes.push(o); });
    meshes.forEach((m) => {                                      // decide while the assembly tree is intact
      m.userData.group = groupOf(m);
      for (let o = m; o; o = o.parent) if (o.userData.joint) { m.userData.joint = o.userData.joint; break; }
    });
    const joints = (root.userData.joints || []).map((jt) => {
      const a = model.worldToLocal(jt.a.getWorldPosition(new THREE.Vector3()));
      const b = model.worldToLocal(jt.b.getWorldPosition(new THREE.Vector3()));
      return { ...jt, origin: a, axis: b.sub(a).normalize() };
    });
    meshes.forEach((m) => model.attach(m));                     // then flatten, keeping world positions
    finishModel(meshes, joints);
  }
}

// Stand-in model. Units are meters, +z = front of the car, y = up.
// Positions come from wiring/layout/make_layout_dxf.py (layout x, y in mm, +y toward the rear).
function buildStandIn() {
  const L = (x, y) => [x / 1000, -y / 1000];
  const mat = (color, metal = 0.1, rough = 0.6) => new THREE.MeshStandardMaterial({ color, metalness: metal, roughness: rough });
  const M = {
    frame: mat(0x34363b, 0.5, 0.4),
    print: mat(0xe4e0d6, 0, 0.75),
    printDark: mat(0x45454a, 0, 0.6),
    motor: mat(0xa3a8ae, 0.8, 0.3),
    prop: mat(0x1e1f22, 0, 0.5),
    servo: mat(0x1a1b1d, 0.1, 0.5),
    pcbG: mat(0x2c7a48, 0.1, 0.5),
    pcbB: mat(0x2f57a8, 0.1, 0.5),
    esc: mat(0x2b2f36, 0.3, 0.4),
    batt: mat(0x3a5f95, 0.2, 0.5),
    red: mat(0xd2302c, 0.1, 0.4),
    rubber: mat(0x1a1a1a, 0, 0.9),
  };
  const meshes = [];
  const add = (geo, material, pos, group, rot) => {
    const m = new THREE.Mesh(geo, material);
    m.position.set(...pos);
    if (rot) m.rotation.set(...rot);
    m.name = group;
    m.userData.group = group;
    model.add(m);
    meshes.push(m);
    return m;
  };
  const box = (w, h, d) => new THREE.BoxGeometry(w, h, d);
  const DECK_Y = 0.05;
  const on = (h) => DECK_Y + 0.002 + h / 2;

  // chassis: perimeter rails, center deck, battery bracket
  add(box(0.015, 0.015, 0.557), M.frame, [-0.182, DECK_Y, 0], 'chassis');
  add(box(0.015, 0.015, 0.557), M.frame, [0.182, DECK_Y, 0], 'chassis');
  add(box(0.379, 0.015, 0.015), M.frame, [0, DECK_Y, 0.2785], 'chassis');
  add(box(0.379, 0.015, 0.015), M.frame, [0, DECK_Y, -0.2785], 'chassis');
  add(box(0.364, 0.004, 0.26), M.printDark, [0, DECK_Y, 0], 'chassis');
  add(box(0.117, 0.004, 0.06), M.print, [0, 0.098, 0], 'chassis');
  [-0.056, 0.056].forEach((x) => add(box(0.004, 0.046, 0.06), M.print, [x, 0.075, 0], 'chassis'));

  // two ducted props in two-axis gimbals
  const ductGeo = new THREE.LatheGeometry([
    new THREE.Vector2(0.1374, -0.035), new THREE.Vector2(0.1454, -0.035),
    new THREE.Vector2(0.1454, 0.035), new THREE.Vector2(0.1374, 0.035),
  ], 96);
  [180, -180].forEach((y) => {
    const [, z] = L(0, y);
    const Y = 0.105;
    add(ductGeo, M.print, [0, Y, z], 'ducts');
    add(box(0.282, 0.008, 0.014), M.printDark, [0, Y - 0.02, z], 'ducts');
    add(new THREE.CylinderGeometry(0.0185, 0.0185, 0.03, 32), M.motor, [0, Y, z], 'motors');
    add(new THREE.CylinderGeometry(0.006, 0.006, 0.012, 16), M.motor, [0, Y + 0.02, z], 'motors');
    add(box(0.2667, 0.003, 0.024), M.prop, [0, Y + 0.025, z], 'props');
    add(new THREE.TorusGeometry(0.152, 0.004, 8, 96), M.frame, [0, Y, z], 'gimbal', [Math.PI / 2, 0, 0]);
    [-1, 1].forEach((sx) => add(new THREE.CylinderGeometry(0.006, 0.006, 0.03, 16), M.motor, [sx * 0.165, Y, z], 'gimbal', [0, 0, Math.PI / 2]));
    [-1, 1].forEach((sx) => add(box(0.01, 0.06, 0.03), M.print, [sx * 0.178, 0.08, z], 'gimbal'));
  });
  [[-168.1, 188.2, -1], [168.8, -178.3, 1]].forEach(([x, y, sx]) => {
    const [px, pz] = L(x, y);
    add(box(0.02, 0.038, 0.04), M.servo, [px + sx * 0.02, 0.105, pz], 'gimbal');
  });
  [[0.4, 49.3], [0.4, -49.3]].forEach(([x, y]) => {
    const [px, pz] = L(x, y);
    add(box(0.04, 0.02, 0.02), M.servo, [px, on(0.02), pz], 'gimbal');
  });

  // wheels + steering
  const wheelGeo = new THREE.CylinderGeometry(0.045, 0.045, 0.028, 40);
  const hubGeo = new THREE.CylinderGeometry(0.022, 0.022, 0.03, 24);
  [-1, 1].forEach((sx) => {
    [-0.24, 0.24].forEach((z) => {
      add(wheelGeo, M.rubber, [sx * 0.21, 0.045, z], 'wheels', [0, 0, Math.PI / 2]);
      add(hubGeo, M.print, [sx * 0.21, 0.045, z], 'wheels', [0, 0, Math.PI / 2]);
    });
    add(box(0.012, 0.03, 0.03), M.print, [sx * 0.188, 0.045, 0.24], 'wheels');
    add(box(0.03, 0.012, 0.02), M.print, [sx * 0.19, DECK_Y - 0.004, -0.24], 'chassis');
  });
  [[-159.0, -239.0], [159.7, -239.0]].forEach(([x, y]) => {
    const [px, pz] = L(x, y);
    add(box(0.02, 0.022, 0.04), M.servo, [px, on(0.022), pz - 0.02], 'wheels');
  });
  add(new THREE.CylinderGeometry(0.003, 0.003, 0.37, 8), M.motor, [0, 0.045, 0.262], 'wheels', [0, 0, Math.PI / 2]);

  // battery
  add(box(0.155, 0.04, 0.048), M.batt, [0.0004, on(0.04), 0], 'chassis');

  // electronics: kill switch, buck, ESCs, splitter, Teensy, IMU, Pi, ToF sensors
  const [s1x, s1z] = L(-152.9, 2.3);
  add(box(0.045, 0.028, 0.045), M.servo, [s1x, on(0.028), s1z], 'chassis');
  add(new THREE.CylinderGeometry(0.012, 0.012, 0.02, 24), M.red, [s1x, on(0.028) + 0.024, s1z], 'chassis');
  const [u3x, u3z] = L(-92.2, 15.9);
  add(box(0.043, 0.012, 0.021), M.pcbB, [u3x, on(0.012), u3z], 'chassis');
  [[158.2, 102.4], [-151.4, -102.4]].forEach(([x, y]) => {
    const [px, pz] = L(x, y);
    add(box(0.032, 0.016, 0.075), M.esc, [px, on(0.016), pz], 'chassis');
  });
  const [j2x, j2z] = L(-90.7, -29.6);
  add(box(0.05, 0.01, 0.025), M.pcbG, [j2x, on(0.01), j2z], 'chassis');
  const topY = 0.1;
  const [a1x] = L(-36, 0);
  add(box(0.0356, 0.004, 0.0178), M.pcbG, [a1x, topY + 0.002, 0], 'chassis');
  add(box(0.02, 0.003, 0.02), M.pcbB, [0.002, topY + 0.002, 0], 'chassis');
  const [a2x] = L(95.2, 0);
  add(box(0.065, 0.004, 0.03), M.pcbG, [a2x, on(0.004), 0], 'chassis');
  [[-155.2, -275.5], [155.9, -275.5]].forEach(([x, y]) => {
    const [px, pz] = L(x, y);
    add(box(0.013, 0.018, 0.003), M.pcbB, [px, DECK_Y + 0.02, pz + 0.01], 'chassis');
  });
  return meshes;
}

// ---------- animation ----------
const camPos = new THREE.Vector3();
const camTarget = new THREE.Vector3();
const tmpPos = new THREE.Vector3();
const tmpTgt = new THREE.Vector3();
let explodeNow = 0;
let wasFree = false;
let driveNow = 0;      // 0 = car parked off in the distance, 1 = in place
let lastDriveZ = null;
const clock = new THREE.Clock();

function orbitPoint(stop, target) {
  // pull back on tall, narrow screens (phones) so the car still fits
  const r = stop.dist * radius * Math.max(1, 0.9 / camera.aspect);
  return new THREE.Vector3(
    target.x + r * Math.cos(stop.el) * Math.sin(stop.az),
    target.y + r * Math.sin(stop.el),
    target.z + r * Math.cos(stop.el) * Math.cos(stop.az),
  );
}
const smooth = (t) => t * t * (3 - 2 * t);
const lerpAngle = (a, b, t) => a + Math.atan2(Math.sin(b - a), Math.cos(b - a)) * t;
const centerFor = (groups) => {
  const list = groups.filter((g) => groupCenters[g]);
  if (!list.length || groups.includes('all')) return groupCenters.all;
  return list.reduce((a, g) => a.add(groupCenters[g]), new THREE.Vector3()).divideScalar(list.length);
};

function tick() {
  const dt = Math.min(clock.getDelta(), 0.05);
  const time = clock.elapsedTime;
  if (!ready) return;

  // between stops: hold at each one, then glide to the next
  const s = progress * (stops.length - 1);
  const i = Math.min(Math.floor(s), stops.length - 2);
  const f = s - i;
  const t = smooth(Math.min(Math.max((f - 0.3) / 0.4, 0), 1));
  const A = stops[i], B = stops[i + 1];
  const activeIdx = Math.round(s);
  const active = stops[activeIdx];
  const shown = enter > 0.85;

  cards.forEach((c, k) => c.classList.toggle('active', shown && k === activeIdx));
  dots.forEach((d, k) => d.classList.toggle('on', k === activeIdx));
  if (titleEl) titleEl.style.opacity = activeIdx === 0 ? 1 : 0;

  // drive in along the car's length as the section scrolls into view
  const driveGoal = smooth(THREE.MathUtils.clamp((enter - 0.1) / 0.8, 0, 1));
  driveNow += (driveGoal - driveNow) * (1 - Math.pow(0.002, dt));
  model.position.z = -(1 - driveNow) * radius * 7;
  const driveDz = lastDriveZ === null ? 0 : model.position.z - lastDriveZ;
  lastDriveZ = model.position.z;

  // camera
  tmpTgt.lerpVectors(centerFor(A.groups), centerFor(B.groups), t);
  const blend = {
    az: lerpAngle(A.az, B.az, t),
    el: THREE.MathUtils.lerp(A.el, B.el, t),
    dist: THREE.MathUtils.lerp(A.dist, B.dist, t),
  };
  tmpPos.copy(orbitPoint(blend, tmpTgt));
  tmpPos.x += Math.sin(time * 0.3) * radius * 0.03;   // small drift so it never looks frozen

  const free = active.free && Math.abs(s - activeIdx) < 0.15;
  if (free !== wasFree) {
    controls.enabled = free;
    section.classList.toggle('free', free);
    if (free) controls.target.copy(camTarget);
    wasFree = free;
  }
  if (free) {
    controls.update();
    camPos.copy(camera.position);
    camTarget.copy(controls.target);
  } else {
    camPos.lerp(tmpPos, 1 - Math.pow(0.001, dt));
    camTarget.lerp(tmpTgt, 1 - Math.pow(0.001, dt));
    camera.position.copy(camPos);
    camera.lookAt(camTarget);
  }

  // explode, with the focused group popping out a little further
  const focus = t < 0.5 ? A.groups : B.groups;
  const all = focus.includes('all');
  const explodeGoal = THREE.MathUtils.lerp(A.explode, B.explode, t);
  explodeNow += (explodeGoal - explodeNow) * (1 - Math.pow(0.002, dt));
  const k = 1 - Math.pow(0.001, dt);
  const innerExplode = smooth(THREE.MathUtils.clamp((explodeNow - 0.75) / 0.25, 0, 1));
  parts.forEach((p) => {
    const on = all || (p.groups || [p.group]).some((g) => focus.includes(g));
    p.pop += ((on && !all && !p.inner ? 1 : 0) - p.pop) * k;
    p.node.position.copy(p.base).addScaledVector(p.ex, (p.inner ? innerExplode : explodeNow) + 0.3 * p.pop);
    p.mats.forEach((m) => {
      const goal = on ? m.userData.baseOpacity : FADED_OPACITY;
      m.opacity += (goal - m.opacity) * k;
      const faded = m.opacity < 0.98;
      if (m.transparent !== faded) {
        m.transparent = faded;
        m.depthWrite = !faded;
        m.needsUpdate = true;
      }
      if (m.emissive && m.userData.baseEmissive) {
        m.emissive.copy(m.userData.baseEmissive);   // no tint: fading the rest is the highlight (a tint turns black parts brown)
      }
    });
  });

  // props spin (fast on their own step), gimbals rock on theirs
  const throttle = focus.includes('props') ? 1 : focus.includes('gimbal') || focus.includes('motors') ? 0.5 : 0.08;
  spinners.forEach((sp) => {
    const speed = sp.type === 'wheel' ? (focus.includes('wheels') ? 4 : 0) : 40 * throttle;
    // wheels also roll with the drive-in: angle = distance / radius
    const roll = sp.type === 'wheel' && sp.radius ? driveDz / sp.radius : 0;
    sp.node.rotateOnAxis(sp.axis, sp.dir * dt * speed + roll);
  });
  const tilt = focus.includes('gimbal') ? Math.sin(time * 1.4) * 0.35 : 0;
  pivots.forEach((pv) => {
    const cur = pv.node.userData.tilt || 0;
    const next = cur + ((pv.rest || 0) + tilt - cur) * 0.08;
    pv.node.userData.tilt = next;
    pv.node.quaternion.setFromAxisAngle(pv.axis, next);
  });

  renderer.render(scene, camera);
}

function resize() {
  const w = stage.clientWidth, h = stage.clientHeight;
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  renderer.setSize(w, h, false);
  sizeSection();
  readScroll();
}
window.addEventListener('resize', resize);
resize();

// only render while the section is on screen
new IntersectionObserver((e) => {
  if (e[0].isIntersecting) { clock.getDelta(); renderer.setAnimationLoop(tick); } else renderer.setAnimationLoop(null);
}, { rootMargin: '200px 0px' }).observe(section);
