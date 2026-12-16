// Robot twin page: 3D scene + joint panel.
// The only thing this page can send to the PLC is one target pose, by the button
// "Отправить цель в ПЛК" after a confirmation, and only when the server has ALLOW_WRITE=1.
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import URDFLoader from 'urdf-loader';
import { createArmCamera } from './camera.js';

// The detailed shape from FANUC's own description package (meshes/fanuc/*.dae).
const URDF_URL = 'robot/r2000ic210f_fanuc.urdf';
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
  ghost: null,         // second, blue transparent copy of the robot: the target pose
  targetOn: false,     // the target model and its controls are shown
  target: [0, 0, 0, 0, 0, 0],  // target pose, pendant J1..J6, degrees
  writeEnabled: false, // the server allows sending a target (ALLOW_WRITE=1)
  cmdDb: null,         // number of the command DB, for messages
  direct: false,       // angles come straight from the robot (PLC_SOURCE=snpx), not from the PLC
  cmd: null,           // command channel state from the server: ok, cmd_id, ready, busy, done, fault
  sending: false,
  camOn: false,        // the camera drives the screen model (arm control); never the real robot
  cam: null,           // last J1..J6 from the arm, degrees
  limits: null,        // joint limits from the server, [[lower, upper] x 6], degrees
};

const el = (id) => document.getElementById(id);
const fmt = (v) => (v === null || v === undefined ? '—' : v.toFixed(3));

// ---------- 3D scene ----------
const viewport = el('viewport');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
viewport.appendChild(renderer.domElement);

const BACKGROUND = 0xe9edf2;
const scene = new THREE.Scene();
scene.background = new THREE.Color(BACKGROUND);
scene.fog = new THREE.Fog(BACKGROUND, 14, 34);  // the floor fades into the background far away

const camera = new THREE.PerspectiveCamera(45, 1, 0.05, 100);
camera.position.set(4.5, 3.0, 4.5);

const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0, 1.2, 0);
controls.enableDamping = true;

// What the paint reflects: a plain room with a ceiling lamp and two wall lamps, drawn once
// into an environment map. No picture file is needed.
function studioEnvironment() {
  const room = new THREE.Scene();
  const lamp = (intensity) => new THREE.MeshBasicMaterial({ color: new THREE.Color().setScalar(intensity) });
  const box = new THREE.BoxGeometry(1, 1, 1);
  const walls = new THREE.Mesh(box, new THREE.MeshBasicMaterial({ color: 0x3c4046, side: THREE.BackSide }));
  walls.scale.set(20, 12, 20);
  walls.position.y = 5;
  room.add(walls);
  const place = (intensity, x, y, z, sx, sy, sz) => {
    const mesh = new THREE.Mesh(box, lamp(intensity));
    mesh.position.set(x, y, z);
    mesh.scale.set(sx, sy, sz);
    room.add(mesh);
  };
  place(4.5, 0, 10.8, 0, 9, 0.2, 9);      // ceiling
  place(2.2, -9.8, 5, 2, 0.2, 5, 8);       // left wall
  place(1.2, 3, 5, -9.8, 9, 5, 0.2);       // back wall
  const pmrem = new THREE.PMREMGenerator(renderer);
  const texture = pmrem.fromScene(room, 0.04).texture;
  pmrem.dispose();
  return texture;
}
scene.environment = studioEnvironment();

scene.add(new THREE.HemisphereLight(0xffffff, 0x8a96a3, 0.3));
// The main lamp; the only light that casts a shadow.
const sun = new THREE.DirectionalLight(0xffffff, 1.7);
sun.position.set(4, 9, 5);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
sun.shadow.camera.left = -4.5;
sun.shadow.camera.right = 4.5;
sun.shadow.camera.top = 4.5;
sun.shadow.camera.bottom = -4.5;
sun.shadow.camera.near = 1;
sun.shadow.camera.far = 25;
sun.shadow.bias = -0.0004;
sun.shadow.normalBias = 0.02;
sun.shadow.radius = 5;
scene.add(sun);

// The floor shows only the shadow of the robot; the grid lies on top of it.
const floor = new THREE.Mesh(new THREE.PlaneGeometry(60, 60), new THREE.ShadowMaterial({ opacity: 0.28 }));
floor.rotation.x = -Math.PI / 2;
floor.position.y = -0.002;
floor.receiveShadow = true;
scene.add(floor);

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
// FANUC yellow body paint, slightly glossy. The colour is given as on the screen (sRGB).
const FANUC_YELLOW = new THREE.MeshPhysicalMaterial({
  color: 0xf2b705, roughness: 0.45, metalness: 0, clearcoat: 0.4, clearcoatRoughness: 0.3,
});

// The FANUC parts carry their own colours, one material per colour. Each colour gets one
// paint that reacts to the studio light; the colour itself is kept.
// The body is pure yellow in the files (two shades of it); on the screen it is FANUC yellow.
const paints = new Map();
function paintFor(source) {
  const hex = source.color.getHex();
  if (!paints.has(hex)) {
    const hsl = source.color.getHSL({});
    const bodyYellow = Math.abs(hsl.h - 1 / 6) < 0.01 && hsl.s > 0.9;
    paints.set(hex, bodyYellow
      ? FANUC_YELLOW
      : new THREE.MeshStandardMaterial({ color: hex, roughness: 0.5, metalness: 0.1 }));
  }
  return paints.get(hex);
}

// Called when all parts of a model are loaded: paint and shadows. `material` paints the
// whole model in one material (the target model).
function dress(model, material) {
  model.traverse((obj) => {
    if (!obj.isMesh) return;
    if (material) obj.material = material;
    else if (Array.isArray(obj.material)) obj.material = obj.material.map(paintFor);
    else obj.material = paintFor(obj.material);
    obj.castShadow = !material;
    obj.receiveShadow = !material;
  });
}

const manager = new THREE.LoadingManager();
manager.onLoad = () => {
  el('loading').hidden = true;
  dress(state.robot);
  applyPose();
  frameRobot();
  loadGhost();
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
  buildTargetRows();
  applyPose();
});

// The target model: the same URDF again, painted blue and transparent, hidden until asked for.
const ghostManager = new THREE.LoadingManager();
const ghostMaterial = new THREE.MeshStandardMaterial({
  color: 0x1565c0, transparent: true, opacity: 0.35, depthWrite: false,
});
ghostManager.onLoad = () => {
  if (!state.ghost) return;
  dress(state.ghost, ghostMaterial);  // blue, transparent, casts no shadow
  world.add(state.ghost);
  applyTarget();
};
// Called after the main robot is complete. Loading both at once would share the mesh requests,
// and this manager would report "loaded" before the meshes of the target model arrive.
function loadGhost() {
  new URDFLoader(ghostManager).load(URDF_URL, (ghost) => {
    JOINTS.forEach((name) => { ghost.joints[name].ignoreLimits = true; });
    state.ghost = ghost;
  });
}

// ---------- pose ----------
const isDemo = () => (state.demoManual !== null ? state.demoManual : !state.online);

function currentJoints() {
  if (state.camOn && state.cam) return state.cam;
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

// ---------- target pose ----------
const limitsDeg = (i) => {
  const limit = state.robot.joints[JOINTS[i]].limit;
  return [Math.round(limit.lower / DEG), Math.round(limit.upper / DEG)];
};

function applyTarget() {
  if (!state.ghost) return;
  state.ghost.visible = state.targetOn;
  const t = state.target;
  const model = [t[0], t[1], t[2] + state.k * t[1], t[3], t[4], t[5]];
  JOINTS.forEach((name, i) => state.ghost.setJointValue(name, model[i] * DEG));
}

function setTarget(i, value) {
  if (!state.robot) return;  // the limits come from the model, wait until it is loaded
  const [lower, upper] = limitsDeg(i);
  const v = Number.isFinite(value) ? Math.min(upper, Math.max(lower, value)) : state.target[i];
  state.target[i] = Math.round(v * 10) / 10;
  hideConfirm();  // a confirmation is valid only for the values that were on the screen
  setResult('', '');
  syncTargetRows();
  applyTarget();
}

function buildTargetRows() {
  const box = el('target-rows');
  box.innerHTML = '<div class="trow thead"><span></span><span>Сейчас</span><span>Цель</span><span></span></div>';
  JOINTS.forEach((name, i) => {
    const [lower, upper] = limitsDeg(i);
    const row = document.createElement('div');
    row.className = 'trow';
    const number = document.createElement('input');
    number.type = 'number';
    number.min = lower;
    number.max = upper;
    number.step = 0.1;
    number.title = `Угол цели для оси J${i + 1} в градусах, допустимо от ${lower} до ${upper}, как на пульте робота`;
    const range = document.createElement('input');
    range.type = 'range';
    range.min = lower;
    range.max = upper;
    range.step = 0.1;
    range.title = `Ползунок цели для оси J${i + 1}: двигает только синюю модель, настоящий робот остаётся на месте`;
    number.addEventListener('change', () => setTarget(i, Number(number.value)));
    range.addEventListener('input', () => setTarget(i, Number(range.value)));
    const now = document.createElement('span');
    now.className = 'now';
    row.append(`J${i + 1}`, now, number, range);
    box.appendChild(row);
  });
  syncTargetRows();
  updateTarget();
}

function syncTargetRows() {
  document.querySelectorAll('#target-rows .trow:not(.thead)').forEach((row, i) => {
    row.querySelector('input[type="number"]').value = state.target[i].toFixed(1);
    row.querySelector('input[type="range"]').value = state.target[i];
  });
}

// Why the target cannot be sent right now; an empty string means it can.
function sendBlockReason() {
  if (state.direct) return 'В режиме чтения напрямую из робота (SNPX) отправка цели пока не сделана';
  if (!state.writeEnabled) return 'Запись в ПЛК выключена: в .env нужно ALLOW_WRITE=1';
  if (!state.wsUp) return 'Нет связи с сервером';
  if (!state.online) return 'ПЛК не на связи';
  if (!state.cmd || !state.cmd.ok) return `Блок команды DB${state.cmdDb} в ПЛК не читается`;
  if (state.cmd.fault) return 'Робот в аварии: сначала сбросьте её';
  if (state.cmd.busy) return 'Робот едет: дождитесь остановки';
  return '';
}

// Result of the last send; stays on the screen until the target is changed.
function setResult(text, kind) {
  const result = el('target-result');
  result.textContent = text;
  result.className = `hint ${kind || ''}`;
  result.hidden = !text;
}

function hideConfirm() {
  el('target-confirm').hidden = true;
}

function updateTarget() {
  el('target-box').hidden = !state.targetOn;
  if (!state.targetOn) return;
  document.querySelectorAll('#target-rows .now').forEach((span, i) => {
    span.textContent = state.live && state.online ? fmt(state.live[i]) : '—';
  });

  const reason = sendBlockReason();
  el('target-send').disabled = Boolean(reason) || state.sending;
  if (reason) hideConfirm();
  el('target-note').textContent = reason;
  el('target-note').hidden = !reason;

  const robot = el('robot-state');
  const cmd = state.cmd && state.cmd.ok && state.online ? state.cmd : null;
  let text = 'нет данных';
  let cls = '';
  if (cmd) {
    if (cmd.fault) { text = 'авария'; cls = 'bad'; }
    else if (cmd.busy) { text = 'едет'; cls = 'move'; }
    else if (cmd.done) { text = 'на месте'; cls = 'ok'; }
    else if (cmd.ready) { text = 'готов'; cls = 'ok'; }
    else text = 'не готов';
  }
  robot.textContent = text;
  robot.className = cls;
  el('cmd-id').textContent = cmd ? `№ ${cmd.cmd_id}` : '—';
}

el('target-on').addEventListener('change', (e) => {
  state.targetOn = e.target.checked;
  if (state.targetOn && state.robot) {
    // Start the target from the pose drawn now, so the blue model appears on top of the robot.
    const j = currentJoints();
    if (j) j.forEach((v, i) => setTarget(i, v));
  }
  updateTarget();
  applyTarget();
});

el('target-copy').addEventListener('click', () => {
  const j = currentJoints();
  if (j) j.forEach((v, i) => setTarget(i, v));
});

el('target-send').addEventListener('click', () => {
  if (sendBlockReason()) return;
  const list = state.target.map((v, i) => `J${i + 1} ${v.toFixed(1)}°`).join(', ');
  el('target-confirm-text').textContent = `Отправить в ПЛК цель: ${list}? Робот может начать движение.`;
  el('target-confirm').hidden = false;
});

el('target-no').addEventListener('click', hideConfirm);

el('target-yes').addEventListener('click', async () => {
  hideConfirm();
  if (sendBlockReason() || state.sending) return;
  state.sending = true;
  updateTarget();
  try {
    const response = await fetch('api/target', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ joints_deg: state.target }),
    });
    const body = await response.json().catch(() => ({}));
    if (response.ok) setResult(`Цель отправлена в ПЛК, команда № ${body.cmd_id}`, 'ok');
    else setResult(`Не отправлено: ${body.detail || `ошибка ${response.status}`}`, 'bad');
  } catch (err) {
    setResult('Не отправлено: нет связи с сервером', 'bad');
  }
  state.sending = false;
  updateTarget();
});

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
  // In the snpx mode the angles come straight from the robot controller, not from the PLC.
  let text = state.direct ? 'Нет связи с роботом' : 'Нет связи с ПЛК';
  if (!state.wsUp) text = 'Нет связи с сервером';
  else if (state.online) text = state.direct ? 'Робот на связи' : 'ПЛК на связи';
  link.className = `link ${state.wsUp && state.online ? 'ok' : 'bad'}`;
  el('link-text').textContent = text;

  el('last-time').textContent = state.lastT
    ? new Date(state.lastT * 1000).toLocaleTimeString('ru-RU')
    : 'ещё не было';

  const demo = isDemo();
  const source = el('source');
  source.textContent = demo ? 'демо (ползунки)' : (state.direct ? 'робот (SNPX)' : 'ПЛК');
  source.className = demo ? 'demo' : 'live';
  if (state.camOn) {
    source.textContent = 'камера (ваша рука)';
    source.className = 'cam';
  }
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
  applyTarget();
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

// ---------- torque per axis (SNPX only, read from the robot by our server) ----------
const torqueRows = {};   // axis number -> { bar, val, scale }
const TORQUE_MIN_SCALE = 5;

function buildTorqueRows(axes) {
  const box = el('torque-rows');
  box.replaceChildren();
  [...axes].sort((a, b) => a - b).forEach((axis) => {
    const row = document.createElement('div');
    row.className = 'trq';
    const name = document.createElement('span');
    name.textContent = `J${axis}`;
    const track = document.createElement('div');
    track.className = 'trq-track';
    const bar = document.createElement('div');
    bar.className = 'trq-bar';
    track.append(bar);
    const val = document.createElement('b');
    val.textContent = '—';
    row.append(name, track, val);
    box.append(row);
    torqueRows[axis] = { bar, val, scale: TORQUE_MIN_SCALE };
  });
  el('torque').hidden = false;
}

function updateTorque(torque) {
  Object.entries(torqueRows).forEach(([axis, r]) => {
    const v = Array.isArray(torque) ? torque[axis - 1] : null;
    if (typeof v !== 'number') {
      r.val.textContent = '—';
      r.bar.style.width = '0';
      return;
    }
    r.scale = Math.max(r.scale, Math.abs(v));
    const half = Math.min(Math.abs(v) / r.scale, 1) * 50;
    r.bar.style.width = `${half}%`;
    r.bar.style.left = v >= 0 ? '50%' : `${50 - half}%`;
    r.bar.classList.toggle('neg', v < 0);
    r.val.textContent = v.toFixed(2);
  });
}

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
    state.cmd = msg.cmd || null;
    updateTorque(msg.torque);
    updateStatus();
    updateTarget();
    if (!isDemo() && !state.camOn) applyPose();
  };
  ws.onclose = () => {
    state.wsUp = false;
    state.online = false;
    updateStatus();
    updateTarget();
    applyPose();
    setTimeout(connect, 2000);
  };
}

// ---------- robot alarms (read from the controller's web server by our server) ----------
const ALARM_HISTORY_SHORT = 15;
let alarmShowAll = false;
let alarmData = null;

function alarmItem(a) {
  const li = document.createElement('li');
  const sev = (a.severity || '').toUpperCase();
  li.className = 'alarm ' + (a.reset ? 'reset' : sev === 'WARN' || sev === '' ? 'warn' : 'stop');
  const code = document.createElement('span');
  code.className = 'code';
  code.textContent = a.reset ? 'RESET' : a.code || '—';
  const msg = document.createElement('span');
  msg.className = 'msg';
  msg.textContent = a.reset ? 'сброс аварий' : a.message;
  const when = document.createElement('span');
  when.className = 'when';
  when.textContent = a.time + (a.severity ? ` · ${a.severity}` : '') + (a.cause ? ` · ${a.cause}` : '');
  li.append(code, msg, when);
  return li;
}

function renderAlarms() {
  const d = alarmData;
  if (!d) return;
  el('alarm-clock').textContent = d.robot_time || '—';
  const err = el('alarm-error');
  err.hidden = d.online && !d.error;
  err.textContent = d.online ? (d.error || '') : `Нет списка аварий${d.t ? ' (показан последний полученный)' : ''}: ${d.error}`;

  const active = el('alarm-active');
  active.replaceChildren();
  if (d.active.length) {
    const ul = document.createElement('ul');
    ul.className = 'alarms';
    d.active.forEach((a) => ul.append(alarmItem(a)));
    active.append(ul);
  } else if (d.t) {
    const none = document.createElement('div');
    none.className = 'none';
    none.textContent = 'Активных аварий нет';
    active.append(none);
  }

  const list = alarmShowAll ? d.history : d.history.slice(0, ALARM_HISTORY_SHORT);
  el('alarm-history').replaceChildren(...list.map(alarmItem));
  const more = el('alarm-more');
  more.hidden = d.history.length <= ALARM_HISTORY_SHORT;
  more.textContent = alarmShowAll ? 'Показать только последние' : `Показать все (${d.history.length})`;
}

async function pollAlarms() {
  try {
    const d = await (await fetch('api/alarms')).json();
    if (!d.enabled) return;  // ROBOT_IP (or PLC_IP for ALARM_SOURCE=plc) is not set: the section stays hidden, no more polling
    el('alarms').hidden = false;
    alarmData = d;
    renderAlarms();
  } catch (err) {
    // our own server is unreachable; the connection indicator already shows it
  }
  setTimeout(pollAlarms, 3000);
}

el('alarm-more').addEventListener('click', () => {
  alarmShowAll = !alarmShowAll;
  renderAlarms();
});

// ---------- camera: arm control of the screen model (camera.js); sends nothing anywhere ----------
const camLimits = () => state.limits
  || (state.robot ? JOINTS.map((_, i) => limitsDeg(i)) : [[-185, 185], [-60, 76], [-132, 180], [-360, 360], [-125, 125], [-360, 360]]);

const armCam = createArmCamera({
  video: el('cam-video'),
  canvas: el('cam-canvas'),
  getLimits: camLimits,
  onPose: (j) => {
    state.cam = j;
    j.forEach((v, i) => { const b = document.querySelector(`#cam-axes b[data-i="${i}"]`); if (b) b.textContent = `${v.toFixed(1)}°`; });
    applyPose();
  },
  onStatus: ({ status, fps, wristCalibrated }) => {
    const s = el('cam-status');
    s.textContent = status;
    s.className = status.startsWith('рука') && !status.startsWith('рука не') ? 'ok' : 'bad';
    el('cam-fps').textContent = fps ? fps.toFixed(0) : '—';
    el('cam-cal-note').hidden = wristCalibrated;
  },
});

function buildCamAxes() {
  const box = el('cam-axes');
  const { follow, invert } = armCam.defaults();
  for (let i = 0; i < 6; i++) {
    const row = document.createElement('div');
    row.className = 'crow';
    row.innerHTML = `<span>J${i + 1}</span><b data-i="${i}">—</b>`
      + `<label><input type="checkbox" data-f="${i}"${follow[i] ? ' checked' : ''}> следит</label>`
      + `<label><input type="checkbox" data-v="${i}"${invert[i] ? ' checked' : ''}> инв.</label>`;
    box.append(row);
  }
  box.addEventListener('change', (e) => {
    const t = e.target;
    if (t.dataset.f !== undefined) armCam.setFollow(Number(t.dataset.f), t.checked);
    if (t.dataset.v !== undefined) armCam.setInvert(Number(t.dataset.v), t.checked);
  });
}
buildCamAxes();

el('cam-start').addEventListener('click', async () => {
  const btn = el('cam-start');
  btn.disabled = true;
  el('cam-box').hidden = false;
  try {
    // Start from the pose on screen now, so the model does not jump.
    await armCam.start(currentJoints() || [0, 0, 0, 0, 0, 0]);
    state.camOn = true;
    btn.hidden = true;
    el('cam-stop').hidden = false;
  } catch (err) {
    el('cam-status').textContent = `камера не включилась: ${err.name || err}`;
    el('cam-status').className = 'bad';
    btn.disabled = false;
  }
  updateStatus();
});

el('cam-stop').addEventListener('click', () => {
  armCam.stop();
  state.camOn = false;
  state.cam = null;
  el('cam-box').hidden = true;
  el('cam-stop').hidden = true;
  el('cam-start').hidden = false;
  el('cam-start').disabled = false;
  updateStatus();
  applyPose();
});

el('cam-cal').addEventListener('click', () => {
  const ok = armCam.calibrate();
  el('cam-status').textContent = ok ? 'калибровка сохранена' : 'нет руки в кадре: калибровка не сделана';
});

document.querySelectorAll('#cam-side button').forEach((b) => {
  b.addEventListener('click', () => {
    document.querySelectorAll('#cam-side button').forEach((x) => x.classList.toggle('on', x === b));
    armCam.setSide(b.dataset.side);
  });
});

async function start() {
  try {
    const cfg = await (await fetch('api/config')).json();
    if (Array.isArray(cfg.limits_deg) && cfg.limits_deg.length === 6) state.limits = cfg.limits_deg;
    if ([-1, 0, 1].includes(cfg.j23_coupling)) state.k = cfg.j23_coupling;
    state.writeEnabled = Boolean(cfg.write_enabled);
    state.cmdDb = cfg.cmd_db;
    state.direct = cfg.plc_source === 'snpx';
    if (Array.isArray(cfg.torque_axes) && cfg.torque_axes.length) buildTorqueRows(cfg.torque_axes);
    if (state.direct) {
      el('mode-sub').textContent = 'Цифровой двойник, чтение напрямую из робота (SNPX)';
      el('last-label').textContent = 'Последнее значение из робота';
    }
    if (state.writeEnabled) {
      el('mode-sub').textContent = `Цифровой двойник, отправка цели в ПЛК включена (DB${cfg.cmd_db})`;
    }
  } catch (err) {
    // The default k = 1 stays; the WebSocket status shows that the server is unreachable.
  }
  setCoupling(state.k);
  updateStatus();
  connect();
  pollAlarms();
}

start();
