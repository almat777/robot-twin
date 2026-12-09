// Arm control from the laptop camera: MediaPipe Pose + Hands in the browser, nothing leaves the PC.
// Output: six pendant angles J1..J6 for the 3D model on THIS page only. This module sends nothing
// to the server and nothing to the robot.
//
// Mapping (robot base = your shoulder, robot "forward" = the direction you face at calibration):
//   J1  where the arm points left/right around the body (shoulder -> wrist, seen from above)
//   J2  upper arm swing: hanging down = 0, elbow forward = +
//   J3  forearm elevation: horizontal = 0, up = + (FANUC J3 is counted from horizontal, k = +1)
//   J4  palm roll around the forearm, J5 wrist bend up/down, J6 wrist bend sideways (x2)
// Neutral pose for calibration: upper arm hanging down, elbow bent 90 deg, forearm pointing
// forward and level, palm down. That pose becomes robot J1..J6 = 0.

const MP = './vendor/mediapipe';
const L = { lSh: 11, rSh: 12, lEl: 13, rEl: 14, lWr: 15, rWr: 16, lHip: 23, rHip: 24 };
const HAND = { wrist: 0, indexMcp: 5, middleMcp: 9, pinkyMcp: 17 };
const R2D = 180 / Math.PI;

// Per axis: gain, and whether it follows the arm by default (J6 off: sideways wrist bend is small and noisy).
const AXES = [
  { gain: 1, follow: true }, { gain: 1, follow: true }, { gain: 1, follow: true },
  { gain: 1, follow: true }, { gain: 1, follow: true }, { gain: 2, follow: false },
];
const MAX_SPEED = 90;       // deg/s the screen model may turn, against jumps of the tracking
const MIN_VISIBILITY = 0.5;

// ---------- small vector helpers ----------
const sub = (a, b) => [a.x - b.x, a.y - b.y, a.z - b.z];
const mid = (a, b) => ({ x: (a.x + b.x) / 2, y: (a.y + b.y) / 2, z: (a.z + b.z) / 2 });
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm = (a) => { const n = Math.hypot(...a) || 1; return scale(a, 1 / n); };
const perp = (v, axis) => sub3(v, scale(axis, dot(v, axis)));
function sub3(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
const wrap = (d) => ((((d + 180) % 360) + 360) % 360) - 180;
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

// One Euro filter: smooth when still, quick when moving (Casiez et al., 2012).
class OneEuro {
  constructor(minCutoff = 1.0, beta = 0.02, dCutoff = 1.0) {
    Object.assign(this, { minCutoff, beta, dCutoff, x: null, dx: 0, t: null });
  }
  static alpha(cutoff, dt) { const r = 2 * Math.PI * cutoff * dt; return r / (r + 1); }
  filter(value, t) {
    if (this.x === null) { this.x = value; this.t = t; return value; }
    const dt = Math.max((t - this.t) / 1000, 1e-3);
    this.t = t;
    const dx = wrap(value - this.x) / dt;
    this.dx += OneEuro.alpha(this.dCutoff, dt) * (dx - this.dx);
    const cutoff = this.minCutoff + this.beta * Math.abs(this.dx);
    this.x += OneEuro.alpha(cutoff, dt) * wrap(value - this.x);
    return this.x;
  }
  reset() { this.x = null; }
}

// ---------- arm angles from landmarks ----------
// Body frame from the torso: F forward (out of the chest), Lf to the person's left, U up.
function bodyFrame(w) {
  const shMid = mid(w[L.lSh], w[L.rSh]);
  const hipMid = mid(w[L.lHip], w[L.rHip]);
  const U = norm(sub(shMid, hipMid));
  let Lf = norm(perp(sub(w[L.lSh], w[L.rSh]), U));
  let F = cross(Lf, U);
  // Camera coordinates: z grows away from the camera. The person faces the camera, so F.z < 0.
  if (F[2] > 0) { F = scale(F, -1); Lf = scale(Lf, -1); }
  return { F, Lf, U, toBody: (v) => [dot(v, F), dot(v, Lf), dot(v, U)] };
}

export function rawAngles(poseWorld, handWorld, side) {
  const w = poseWorld;
  const sh = w[side === 'right' ? L.rSh : L.lSh];
  const el = w[side === 'right' ? L.rEl : L.lEl];
  const wr = w[side === 'right' ? L.rWr : L.lWr];
  const body = bodyFrame(w);
  const a = body.toBody(sub(el, sh));   // upper arm
  const b = body.toBody(sub(wr, el));   // forearm
  const reach = body.toBody(sub(wr, sh));

  const j1 = Math.atan2(reach[1], reach[0]) * R2D;
  const c = Math.cos(j1 / R2D), s = Math.sin(j1 / R2D);
  const aFwd = a[0] * c + a[1] * s;
  const bFwd = b[0] * c + b[1] * s;
  const j2 = Math.atan2(aFwd, -a[2]) * R2D;
  const j3 = Math.atan2(b[2], bFwd) * R2D;

  let wrist = null;
  if (handWorld) {
    const h = handWorld;
    const x = norm(b);                                         // forearm axis
    let z = perp([0, 0, 1], x);                                // "up" around the forearm
    if (Math.hypot(...z) < 0.2) z = perp([1, 0, 0], x);
    z = norm(z);
    const y = cross(z, x);
    const dir = norm(body.toBody(sub(h[HAND.middleMcp], h[HAND.wrist])));       // hand points
    const across = norm(body.toBody(sub(h[HAND.indexMcp], h[HAND.pinkyMcp])));  // across the palm
    // Palm normal, pointing out of the palm (down when the palm faces down). The thumb side is on
    // opposite sides for the two hands, hence the sign.
    const n = scale(norm(cross(dir, across)), side === 'right' ? -1 : 1);
    const j4 = Math.atan2(dot(n, y), -dot(n, z)) * R2D;
    const r = j4 / R2D;
    const z4 = add(scale(z, Math.cos(r)), scale(y, -Math.sin(r)));
    const y4 = cross(z4, x);
    const j5 = Math.atan2(dot(dir, z4), dot(dir, x)) * R2D;
    const j6 = Math.atan2(dot(dir, y4), dot(dir, x)) * R2D;
    wrist = [j4, j5, j6];
  }
  return { arm: [j1, j2, j3], wrist };
}

// ---------- the camera controller ----------
export function createArmCamera({ video, canvas, getLimits, onPose, onStatus }) {
  let pose = null, hands = null, stream = null, running = false;
  let side = 'right';
  let lastVideoTime = -1;
  const filters = AXES.map(() => new OneEuro());
  const offset = [0, 0, 0, 0, 0, 0];
  let wristCalibrated = false;
  const follow = AXES.map((a) => a.follow);
  const invert = [false, false, false, false, false, false];
  let out = [0, 0, 0, 0, 0, 0];
  let lastRaw = null;
  let lastT = null;
  let fps = 0;

  async function load() {
    const { FilesetResolver, PoseLandmarker, HandLandmarker } = await import('@mediapipe/tasks-vision');
    const fileset = await FilesetResolver.forVisionTasks(`${MP}/wasm`);
    const make = async (delegate) => {
      pose = await PoseLandmarker.createFromOptions(fileset, {
        baseOptions: { modelAssetPath: `${MP}/models/pose_landmarker_full.task`, delegate },
        runningMode: 'VIDEO', numPoses: 1,
      });
      hands = await HandLandmarker.createFromOptions(fileset, {
        baseOptions: { modelAssetPath: `${MP}/models/hand_landmarker.task`, delegate },
        runningMode: 'VIDEO', numHands: 2,
      });
    };
    try { await make('GPU'); } catch (err) { await make('CPU'); }
  }

  // The hand that belongs to the chosen arm: its wrist is closest to the pose's wrist in the image.
  function pickHand(handResult, poseImg) {
    if (!handResult || !handResult.landmarks.length) return null;
    const pw = poseImg[side === 'right' ? L.rWr : L.lWr];
    let best = null, bestD = 0.12;  // at most 12 % of the image away
    handResult.landmarks.forEach((lm, i) => {
      const d = Math.hypot(lm[0].x - pw.x, lm[0].y - pw.y);
      if (d < bestD) { bestD = d; best = i; }
    });
    return best === null ? null : { img: handResult.landmarks[best], world: handResult.worldLandmarks[best] };
  }

  function draw(poseImg, hand) {
    const ctx = canvas.getContext('2d');
    canvas.width = video.videoWidth;
    canvas.height = video.videoHeight;
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    if (!poseImg) return;
    const P = (i) => [poseImg[i].x * canvas.width, poseImg[i].y * canvas.height];
    const line = (p, q, color, width) => {
      ctx.strokeStyle = color; ctx.lineWidth = width;
      ctx.beginPath(); ctx.moveTo(...p); ctx.lineTo(...q); ctx.stroke();
    };
    const torso = [[L.lSh, L.rSh], [L.lSh, L.lHip], [L.rSh, L.rHip], [L.lHip, L.rHip]];
    torso.forEach(([i, j]) => line(P(i), P(j), 'rgba(255,255,255,0.7)', 3));
    const arm = side === 'right' ? [L.rSh, L.rEl, L.rWr] : [L.lSh, L.lEl, L.lWr];
    line(P(arm[0]), P(arm[1]), '#f5b400', 6);
    line(P(arm[1]), P(arm[2]), '#f5b400', 6);
    if (hand) {
      ctx.fillStyle = '#1565c0';
      hand.img.forEach((p) => { ctx.beginPath(); ctx.arc(p.x * canvas.width, p.y * canvas.height, 4, 0, 7); ctx.fill(); });
    }
  }

  function step() {
    if (!running) return;
    const now = performance.now();
    if (video.readyState >= 2 && video.currentTime !== lastVideoTime) {
      lastVideoTime = video.currentTime;
      const pr = pose.detectForVideo(video, now);
      const hr = hands.detectForVideo(video, now);
      const poseImg = pr.landmarks && pr.landmarks[0];
      const poseWorld = pr.worldLandmarks && pr.worldLandmarks[0];
      let status = 'нет человека в кадре';
      let hand = null;
      if (poseImg && poseWorld) {
        const arm = side === 'right' ? [L.rSh, L.rEl, L.rWr] : [L.lSh, L.lEl, L.lWr];
        const visible = [...arm, L.lSh, L.rSh].every((i) => (poseImg[i].visibility ?? 1) >= MIN_VISIBILITY);
        hand = pickHand(hr, poseImg);
        if (!visible) {
          status = 'рука не видна целиком: плечо, локоть и кисть должны быть в кадре';
        } else {
          lastRaw = rawAngles(poseWorld, hand && hand.world, side);
          update(now);
          status = hand ? 'рука и кисть найдены' : 'рука найдена, кисть не видна (J4–J6 стоят)';
        }
      }
      draw(poseImg, hand);
      if (lastT) fps = 0.9 * fps + 0.1 * (1000 / Math.max(now - lastT, 1));
      lastT = now;
      onStatus({ status, fps, wristCalibrated, side });
    }
    video.requestVideoFrameCallback ? video.requestVideoFrameCallback(step) : requestAnimationFrame(step);
  }

  function update(now) {
    const limits = getLimits();
    const raw = [...lastRaw.arm, ...(lastRaw.wrist || [null, null, null])];
    let dtS = 0.033;
    if (update.t) dtS = Math.min((now - update.t) / 1000, 0.2);
    update.t = now;
    raw.forEach((v, i) => {
      if (v === null || !follow[i]) return;                 // no hand, or axis locked: hold
      if (i >= 3 && !wristCalibrated) return;               // the wrist needs a calibration first
      const sgn = invert[i] ? -1 : 1;
      const want = clamp(sgn * AXES[i].gain * wrap(v - offset[i]), limits[i][0], limits[i][1]);
      const smooth = filters[i].filter(want, now);
      const maxStep = MAX_SPEED * dtS;
      out[i] = clamp(out[i] + clamp(smooth - out[i], -maxStep, maxStep), limits[i][0], limits[i][1]);
    });
    onPose(out.slice());
  }

  return {
    async start(startPose) {
      onStatus({ status: 'загрузка модели…', fps: 0, wristCalibrated, side });
      if (!pose) await load();
      stream = await navigator.mediaDevices.getUserMedia({ video: { width: 640, height: 480, facingMode: 'user' }, audio: false });
      video.srcObject = stream;
      await video.play();
      out = (startPose || out).slice();
      filters.forEach((f) => f.reset());
      running = true;
      step();
    },
    stop() {
      running = false;
      if (stream) stream.getTracks().forEach((t) => t.stop());
      stream = null;
      video.srcObject = null;
      canvas.getContext('2d').clearRect(0, 0, canvas.width, canvas.height);
    },
    // Stores the current arm as the neutral pose = robot J1..J6 = 0. Returns false without an arm.
    calibrate() {
      if (!lastRaw) return false;
      lastRaw.arm.forEach((v, i) => { offset[i] = v; });
      if (lastRaw.wrist) {
        lastRaw.wrist.forEach((v, i) => { offset[3 + i] = v; });
        wristCalibrated = true;
      }
      filters.forEach((f) => f.reset());
      return true;
    },
    setSide(s) {
      side = s;
      offset.fill(0);
      wristCalibrated = false;
      filters.forEach((f) => f.reset());
    },
    setFollow(i, on) { follow[i] = on; },
    setInvert(i, on) { invert[i] = on; filters[i].reset(); },
    defaults: () => ({ follow: follow.slice(), invert: invert.slice() }),
    get running() { return running; },
  };
}
