// Robot twin page: 3D scene + joint panel. Read-only view, nothing is sent to the PLC.
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import URDFLoader from 'urdf-loader';

const URDF_URL = 'robot/r2000ic210f.urdf';
const JOINTS = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'];
const DEG = Math.PI / 180;

const state = {
  k: 1,              // J2/J3 coupling: URDF joint_3 = J3 + k * J2
  wsUp: false,       // the WebSocket to our own server is open
  online: false,     // the server has fresh values from the PLC
  live: null,        // last J1..J6 from the PLC, degrees
  lastT: null,       // time of the last PLC value, epoch seconds
  demoManual: null,  // null = automatic (demo while the PLC is offline), true/false = chosen by the user
  demo: [0, 0, 0, 0, 0, 0],
  robot: null,
};

const el = (id) => document.getElementById(id);
const fmt = (v) => (v === null || v === undefined ? '—' : v.toFixed(3));

// ---------- 3D scene ----------
const viewport = el('viewport');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
viewport.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0xe9edf2);

const camera = new THREE.PerspectiveCamera(45, 1, 0.05, 100);
camera.position.set(4.5, 3.0, 4.5);

const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0, 1.2, 0);
controls.enableDamping = true;

scene.add(new THREE.HemisphereLight(0xffffff, 0x8a96a3, 2.2));
const sun = new THREE.DirectionalLight(0xffffff, 2.4);
sun.position.set(4, 8, 5);
scene.add(sun);

// Floor grid: 10 x 10 m, one cell = 0.5 m.
scene.add(new THREE.GridHelper(10, 20, 0x8a96a3, 0xc5ccd4));

// The URDF is Z-up (ROS and FANUC world), three.js is Y-up: rotate the whole robot world once.
const world = new THREE.Group();
world.rotation.x = -Math.PI / 2;
scene.add(world);
// Robot world axes: X red (forward), Y green (left), Z blue (up).
world.add(new THREE.AxesHelper(1.5));

function resize() {
  const w = viewport.clientWidth;
  const h = viewport.clientHeight;
  if (!w || !h) return;
  renderer.setSize(w, h);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(viewport);
resize();

renderer.setAnimationLoop(() => {
  controls.update();
  renderer.render(scene, camera);
});

// Put the camera so that the whole robot is inside the view, whatever the window shape is.
function frameRobot() {
  if (!state.robot) return;
  scene.updateMatrixWorld(true);
  const box = new THREE.Box3().setFromObject(state.robot);
  if (box.isEmpty()) return;
  const sphere = box.getBoundingSphere(new THREE.Sphere());
  const vFov = camera.fov * DEG;
  const hFov = 2 * Math.atan(Math.tan(vFov / 2) * camera.aspect);
  const distance = (sphere.radius / Math.sin(Math.min(vFov, hFov) / 2)) * 1.05;
  controls.target.copy(sphere.center);
  camera.position.copy(sphere.center)
    .add(new THREE.Vector3(1, 0.45, 1).normalize().multiplyScalar(distance));
  controls.update();
}

// ---------- robot model ----------
const manager = new THREE.LoadingManager();
manager.onLoad = () => {
  el('loading').hidden = true;
  applyPose();
  frameRobot();
};
manager.onError = (url) => {
  el('loading').textContent = `Не удалось загрузить ${url}`;
  el('loading').classList.add('error');
};

new URDFLoader(manager).load(URDF_URL, (robot) => {
  state.robot = robot;
  // Show the real pose even if a value is a little outside the URDF limits.
  JOINTS.forEach((name) => { robot.joints[name].ignoreLimits = true; });
  world.add(robot);
  buildSliders();
  applyPose();
});

// ---------- pose ----------
const isDemo = () => (state.demoManual !== null ? state.demoManual : !state.online);

function currentJoints() {
  if (isDemo()) return state.demo;
  return state.live;
}

function applyPose() {
  const j = currentJoints();
  const cells = document.querySelectorAll('#joints td.val');
  cells.forEach((td, i) => { td.textContent = j ? fmt(j[i]) : '—'; });
  if (!j) {
    el('j3-model').textContent = '—';
    return;
  }
  // FANUC J2/J3 interaction: the URDF joint_3 angle is J3 + k * J2.
  const model = [j[0], j[1], j[2] + state.k * j[1], j[3], j[4], j[5]];
  el('j3-model').textContent = `${fmt(model[2])}°`;
  if (state.robot) {
    JOINTS.forEach((name, i) => state.robot.setJointValue(name, model[i] * DEG));
  }
}

// ---------- panel ----------
const tbody = document.querySelector('#joints tbody');
for (let i = 1; i <= 6; i += 1) {
  const tr = document.createElement('tr');
  tr.innerHTML = `<td>J${i}</td><td class="val">—</td>`;
  tbody.appendChild(tr);
}

function buildSliders() {
  const box = el('sliders');
  box.innerHTML = '';
  JOINTS.forEach((name, i) => {
    const limit = state.robot.joints[name].limit;
    const row = document.createElement('label');
    row.className = 'slider';
    row.title = `Ползунок оси J${i + 1} для демо-режима, пределы взяты из модели робота, шаг одна десятая градуса`;
    const input = document.createElement('input');
    input.type = 'range';
    input.min = Math.round(limit.lower / DEG);
    input.max = Math.round(limit.upper / DEG);
    input.step = 0.1;
    input.value = state.demo[i];
    const out = document.createElement('output');
    out.textContent = `${state.demo[i].toFixed(1)}°`;
    input.addEventListener('input', () => {
      state.demo[i] = Number(input.value);
      out.textContent = `${state.demo[i].toFixed(1)}°`;
      applyPose();
    });
    row.append(`J${i + 1}`, input, out);
    box.appendChild(row);
  });
}

function syncSliders() {
  document.querySelectorAll('#sliders .slider').forEach((row, i) => {
    row.querySelector('input').value = state.demo[i];
    row.querySelector('output').textContent = `${state.demo[i].toFixed(1)}°`;
  });
}

function updateStatus() {
  const link = el('link');
  let text = 'Нет связи с ПЛК';
  if (!state.wsUp) text = 'Нет связи с сервером';
  else if (state.online) text = 'ПЛК на связи';
  link.className = `link ${state.wsUp && state.online ? 'ok' : 'bad'}`;
  el('link-text').textContent = text;

  el('last-time').textContent = state.lastT
    ? new Date(state.lastT * 1000).toLocaleTimeString('ru-RU')
    : 'ещё не было';

  const demo = isDemo();
  const source = el('source');
  source.textContent = demo ? 'демо (ползунки)' : 'ПЛК';
  source.className = demo ? 'demo' : 'live';
  el('demo').checked = demo;
  el('sliders').hidden = !demo;
  el('zero').hidden = !demo;
}

function setCoupling(k) {
  state.k = k;
  document.querySelectorAll('#coupling button').forEach((b) => {
    b.classList.toggle('on', Number(b.dataset.k) === k);
  });
  applyPose();
}

document.querySelectorAll('#coupling button').forEach((b) => {
  b.addEventListener('click', () => setCoupling(Number(b.dataset.k)));
});

el('demo').addEventListener('change', (e) => {
  state.demoManual = e.target.checked;
  if (state.demoManual && state.live) {
    // Start the sliders from the pose the robot is in right now.
    state.demo = state.live.slice();
    syncSliders();
  }
  updateStatus();
  applyPose();
});

el('zero').addEventListener('click', () => {
  state.demo = [0, 0, 0, 0, 0, 0];
  syncSliders();
  applyPose();
});

// ---------- data ----------
function connect() {
  const proto = window.location.protocol === 'https:' ? 'wss' : 'ws';
  const ws = new WebSocket(`${proto}://${window.location.host}/ws`);
  ws.onopen = () => { state.wsUp = true; updateStatus(); };
  ws.onmessage = (event) => {
    const msg = JSON.parse(event.data);
    state.online = Boolean(msg.online);
    state.live = Array.isArray(msg.joints_deg) ? msg.joints_deg : null;
    state.lastT = msg.t;
    updateStatus();
    if (!isDemo()) applyPose();
  };
  ws.onclose = () => {
    state.wsUp = false;
    state.online = false;
    updateStatus();
    applyPose();
    setTimeout(connect, 2000);
  };
}

async function start() {
  try {
    const cfg = await (await fetch('api/config')).json();
    if ([-1, 0, 1].includes(cfg.j23_coupling)) state.k = cfg.j23_coupling;
  } catch (err) {
    // The default k = 1 stays; the WebSocket status shows that the server is unreachable.
  }
  setCoupling(state.k);
  updateStatus();
  connect();
}

start();
