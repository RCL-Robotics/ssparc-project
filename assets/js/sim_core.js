// SSPARC live simulation core: the 116k tracker on the Unitree G1 in MuJoCo, without any DOM code, so that the same
// module runs in the browser and in Node (parity tests against the Python release harness).
//
// It mirrors the evaluation harness of the release tree (controller/.../supermimic/harness.py and motion.py): 5 ms
// physics, 50 Hz control (4 physics steps per policy step), MuJoCo position actuators, friction 1.0 on every geom, the
// reference resampled from 30 fps to 50 Hz (linear positions and joints, slerp of the root quaternion), velocities by
// central differences, the 10-frame look-ahead goal every 5 steps, and the 99-value observation with a 10-step history.

export const CONTROL_DT = 0.02;
export const DECIMATION = 4;
export const HIST = 10;
export const OBS_DIM = 99;
export const GOAL_FRAMES = 10;
export const GOAL_STRIDE = 5;
export const FRAME_DIM = 73;
export const NJ = 29;

// ---------------------------------------------------------------- small rotation helpers (row-major 3x3)
function quatToMat(qw, qx, qy, qz, out, o) {
  const n = Math.hypot(qw, qx, qy, qz) || 1;
  const w = qw / n, x = qx / n, y = qy / n, z = qz / n;
  out[o] = 1 - 2 * (y * y + z * z); out[o + 1] = 2 * (x * y - w * z); out[o + 2] = 2 * (x * z + w * y);
  out[o + 3] = 2 * (x * y + w * z); out[o + 4] = 1 - 2 * (x * x + z * z); out[o + 5] = 2 * (y * z - w * x);
  out[o + 6] = 2 * (x * z - w * y); out[o + 7] = 2 * (y * z + w * x); out[o + 8] = 1 - 2 * (x * x + y * y);
}

// mat_to_quat of the release geometry (largest-component branch, w >= 0)
export function matToQuat(m, o = 0) {
  const m00 = m[o], m01 = m[o + 1], m02 = m[o + 2], m10 = m[o + 3], m11 = m[o + 4], m12 = m[o + 5];
  const m20 = m[o + 6], m21 = m[o + 7], m22 = m[o + 8];
  const qw = Math.sqrt(Math.max(1 + m00 + m11 + m22, 1e-10)) / 2;
  const qx = Math.sqrt(Math.max(1 + m00 - m11 - m22, 1e-10)) / 2;
  const qy = Math.sqrt(Math.max(1 - m00 + m11 - m22, 1e-10)) / 2;
  const qz = Math.sqrt(Math.max(1 - m00 - m11 + m22, 1e-10)) / 2;
  let q;
  const big = Math.max(qw, qx, qy, qz);
  if (big === qw) q = [qw, (m21 - m12) / (4 * qw), (m02 - m20) / (4 * qw), (m10 - m01) / (4 * qw)];
  else if (big === qx) q = [(m21 - m12) / (4 * qx), qx, (m01 + m10) / (4 * qx), (m02 + m20) / (4 * qx)];
  else if (big === qy) q = [(m02 - m20) / (4 * qy), (m01 + m10) / (4 * qy), qy, (m12 + m21) / (4 * qy)];
  else q = [(m10 - m01) / (4 * qz), (m02 + m20) / (4 * qz), (m12 + m21) / (4 * qz), qz];
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  const s = q[0] < 0 ? -1 / n : 1 / n;
  return [q[0] * s, q[1] * s, q[2] * s, q[3] * s];
}

// so3_log(A B^T) as rotation vector, via mat_to_quat and quat_to_rotvec of the release geometry
function logOfProduct(A, a, B, b, out, o) {
  const m = new Float64Array(9);
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
    m[3 * i + j] = A[a + 3 * i] * B[b + 3 * j] + A[a + 3 * i + 1] * B[b + 3 * j + 1] + A[a + 3 * i + 2] * B[b + 3 * j + 2];
  }
  const q = matToQuat(m);
  const sinHalf = Math.hypot(q[1], q[2], q[3]);
  const half = Math.atan2(sinHalf, q[0]);
  const scale = sinHalf < 1e-6 ? 2 / Math.max(q[0], 1e-6) : (2 * half) / (sinHalf + 1e-12);
  out[o] = q[1] * scale; out[o + 1] = q[2] * scale; out[o + 2] = q[3] * scale;
}

// ---------------------------------------------------------------- reference timeline at 50 Hz
// src: Float64Array/Float32Array of T x 36 MuJoCo qpos rows (root xyz, root quat wxyz, 29 joints) at srcFps.
export function buildReference(src, T, srcFps = 30) {
  const N = Math.floor((T - 1) / srcFps / CONTROL_DT + 1e-9) + 1;
  const p = new Float64Array(N * 3), R = new Float64Array(N * 9), q = new Float64Array(N * NJ);
  for (let f = 0; f < N; f++) {
    const sample = f * CONTROL_DT * srcFps;
    const lower = Math.min(Math.floor(sample), T - 2);
    const alpha = Math.min(Math.max(sample - lower, 0), 1);
    const i0 = lower * 36, i1 = (lower + 1) * 36;
    for (let k = 0; k < 3; k++) p[3 * f + k] = src[i0 + k] * (1 - alpha) + src[i1 + k] * alpha;
    for (let k = 0; k < NJ; k++) q[NJ * f + k] = src[i0 + 7 + k] * (1 - alpha) + src[i1 + 7 + k] * alpha;
    // quat_slerp of the release geometry
    let a0 = src[i0 + 3], a1 = src[i0 + 4], a2 = src[i0 + 5], a3 = src[i0 + 6];
    let b0 = src[i1 + 3], b1 = src[i1 + 4], b2 = src[i1 + 5], b3 = src[i1 + 6];
    let dot = a0 * b0 + a1 * b1 + a2 * b2 + a3 * b3;
    if (dot < 0) { b0 = -b0; b1 = -b1; b2 = -b2; b3 = -b3; }
    dot = Math.min(Math.abs(dot), 1);
    const theta = Math.acos(dot), sin = Math.sin(theta);
    const wa = sin < 1e-6 ? 1 - alpha : Math.sin((1 - alpha) * theta) / (sin + 1e-12);
    const wb = sin < 1e-6 ? alpha : Math.sin(alpha * theta) / (sin + 1e-12);
    quatToMat(wa * a0 + wb * b0, wa * a1 + wb * b1, wa * a2 + wb * b2, wa * a3 + wb * b3, R, 9 * f);
  }
  const v = new Float64Array(N * 3), w = new Float64Array(N * 3), qd = new Float64Array(N * NJ);
  for (let f = 0; f < N; f++) {
    const prev = Math.max(f - 1, 0), next = Math.min(f + 1, N - 1);
    const div = next - prev === 2 ? 2 * CONTROL_DT : CONTROL_DT;
    for (let k = 0; k < 3; k++) v[3 * f + k] = (p[3 * next + k] - p[3 * prev + k]) / div;
    for (let k = 0; k < NJ; k++) qd[NJ * f + k] = (q[NJ * next + k] - q[NJ * prev + k]) / div;
    logOfProduct(R, 9 * next, R, 9 * prev, w, 3 * f);
    for (let k = 0; k < 3; k++) w[3 * f + k] /= div;
  }
  return { N, p, R, v, w, q, qd, duration: (N - 1) * CONTROL_DT };
}

// The 730-value goal of frame t (heading frame of the reference at t)
export function buildGoal(ref, t, out) {
  const { N, p, R, v, w, q, qd } = ref;
  t = Math.min(Math.max(t, 0), N - 1);
  const r = 9 * t;
  const fx = R[r], fy = R[r + 3];
  const norm = Math.sqrt(fx * fx + fy * fy + 1e-9);
  const c = fx / norm, s = fy / norm; // H = [[c,-s,0],[s,c,0],[0,0,1]]; H^T x = (c x0 + s x1, -s x0 + c x1, x2)
  let o = 0;
  for (let k = 0; k < GOAL_FRAMES; k++) {
    const a = Math.min(t + 1 + GOAL_STRIDE * k, N - 1);
    const dx = p[3 * a] - p[3 * t], dy = p[3 * a + 1] - p[3 * t + 1], dz = p[3 * a + 2] - p[3 * t + 2];
    out[o++] = c * dx + s * dy; out[o++] = -s * dx + c * dy; out[o++] = dz;
    const ra = 9 * a;
    // H^T R[a], first two columns, row by row
    const h00 = c * R[ra] + s * R[ra + 3], h01 = c * R[ra + 1] + s * R[ra + 4];
    const h10 = -s * R[ra] + c * R[ra + 3], h11 = -s * R[ra + 1] + c * R[ra + 4];
    out[o++] = h00; out[o++] = h01; out[o++] = h10; out[o++] = h11; out[o++] = R[ra + 6]; out[o++] = R[ra + 7];
    // R[a]^T v[a], R[a]^T w[a]
    for (const vec of [v, w]) {
      const x = vec[3 * a], y = vec[3 * a + 1], z = vec[3 * a + 2];
      out[o++] = R[ra] * x + R[ra + 3] * y + R[ra + 6] * z;
      out[o++] = R[ra + 1] * x + R[ra + 4] * y + R[ra + 7] * z;
      out[o++] = R[ra + 2] * x + R[ra + 5] * y + R[ra + 8] * z;
    }
    for (let j = 0; j < NJ; j++) out[o++] = q[NJ * a + j];
    for (let j = 0; j < NJ; j++) out[o++] = 0.1 * qd[NJ * a + j];
  }
  return out;
}

// ---------------------------------------------------------------- the robot in MuJoCo
export const JOINT_NAMES = [
  "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint", "left_knee_joint", "left_ankle_pitch_joint",
  "left_ankle_roll_joint", "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint", "right_knee_joint",
  "right_ankle_pitch_joint", "right_ankle_roll_joint", "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
  "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint", "left_elbow_joint",
  "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint", "right_shoulder_pitch_joint",
  "right_shoulder_roll_joint", "right_shoulder_yaw_joint", "right_elbow_joint", "right_wrist_roll_joint",
  "right_wrist_pitch_joint", "right_wrist_yaw_joint",
];

export class Robot {
  // mujoco: the loaded module; model: MjModel of the training scene; meta: the tracker JSON (default pose, scales)
  constructor(mujoco, model, meta) {
    this.mujoco = mujoco;
    this.model = model;
    this.data = new mujoco.MjData(model);
    const id = (type, name) => {
      const i = mujoco.mj_name2id(model, type, name);
      if (i < 0) throw new Error(`${name} not in the model`);
      return i;
    };
    const BODY = mujoco.mjtObj.mjOBJ_BODY.value, JOINT = mujoco.mjtObj.mjOBJ_JOINT.value;
    this.pelvis = id(BODY, "pelvis");
    this.torso = id(BODY, "torso_link");
    const joints = JOINT_NAMES.map((n) => id(JOINT, n));
    this.qadr = joints.map((j) => model.jnt_qposadr[j]);
    this.vadr = joints.map((j) => model.jnt_dofadr[j]);
    const range = model.jnt_range;
    this.qlo = joints.map((j) => range[2 * j]);
    this.qhi = joints.map((j) => range[2 * j + 1]);
    const trn = model.actuator_trnid, byJoint = new Map();
    for (let a = 0; a < model.nu; a++) byJoint.set(trn[2 * a], a);
    this.act = joints.map((j) => byJoint.get(j));
    const friction = model.geom_friction; // evaluation context: friction 1.0 on the robot and the ground
    for (let g = 0; g < model.ngeom; g++) friction[3 * g] = 1.0;
    this.defaultQ = Float64Array.from(meta.default_joint_pos);
    this.scale = Float64Array.from(meta.action_scale);
    this.force = new Float64Array(3);   // world force on the torso during the next control step (N)
    this.dragBody = -1;                 // body dragged with the mouse, its spring force set by the caller
    this.dragForce = new Float64Array(3);
    this.dragPoint = new Float64Array(3);
  }

  // Robot on reference frame t with the reference velocities (joints clipped to their ranges), as the harness reset
  reset(ref, t) {
    const { mujoco, model, data } = this;
    mujoco.mj_resetData(model, data);
    const qpos = data.qpos, qvel = data.qvel;
    const r = 9 * t;
    for (let k = 0; k < 3; k++) qpos[k] = ref.p[3 * t + k];
    const quat = matToQuat(ref.R, r);
    for (let k = 0; k < 4; k++) qpos[3 + k] = quat[k];
    for (let j = 0; j < NJ; j++) {
      qpos[this.qadr[j]] = Math.min(Math.max(ref.q[NJ * t + j], this.qlo[j]), this.qhi[j]);
      qvel[this.vadr[j]] = ref.qd[NJ * t + j];
    }
    for (let k = 0; k < 3; k++) qvel[k] = ref.v[3 * t + k];
    const wx = ref.w[3 * t], wy = ref.w[3 * t + 1], wz = ref.w[3 * t + 2];
    for (let k = 0; k < 3; k++) qvel[3 + k] = ref.R[r + k] * wx + ref.R[r + 3 + k] * wy + ref.R[r + 6 + k] * wz;
    mujoco.mj_forward(model, data);
  }

  // The 99-value observation against reference frame t; prev: the previous raw action
  observe(ref, t, prev, out) {
    const { data } = this;
    const qpos = data.qpos, qvel = data.qvel, xm = data.xmat;
    const b = 9 * this.pelvis;
    const Rm = [xm[b], xm[b + 1], xm[b + 2], xm[b + 3], xm[b + 4], xm[b + 5], xm[b + 6], xm[b + 7], xm[b + 8]];
    let o = 0;
    for (let j = 0; j < NJ; j++) out[o++] = qpos[this.qadr[j]] - this.defaultQ[j];
    for (let j = 0; j < NJ; j++) out[o++] = qvel[this.vadr[j]];
    // angular velocity of the free joint is already in the pelvis frame
    out[o++] = qvel[3]; out[o++] = qvel[4]; out[o++] = qvel[5];
    out[o++] = -Rm[6]; out[o++] = -Rm[7]; out[o++] = -Rm[8];
    for (let j = 0; j < NJ; j++) out[o++] = prev[j];
    t = Math.min(Math.max(t, 0), ref.N - 1);
    const r = 9 * t, Q = ref.R;
    // sixd(R^T R_ref): rows i, columns 0..1
    for (let i = 0; i < 3; i++) for (let c = 0; c < 2; c++) {
      out[o++] = Rm[i] * Q[r + c] + Rm[3 + i] * Q[r + 3 + c] + Rm[6 + i] * Q[r + 6 + c];
    }
    return out;
  }

  // One control step: joint targets from the raw action, torso force (if any) and mouse spring, 4 physics steps
  step(action) {
    const { mujoco, model, data } = this;
    const ctrl = data.ctrl;
    for (let j = 0; j < NJ; j++) ctrl[this.act[j]] = this.defaultQ[j] + this.scale[j] * action[j];
    for (let s = 0; s < DECIMATION; s++) {
      const xfrc = data.xfrc_applied;
      xfrc.fill(0);
      const tb = 6 * this.torso;
      xfrc[tb] = this.force[0]; xfrc[tb + 1] = this.force[1]; xfrc[tb + 2] = this.force[2];
      if (this.dragBody > 0) this.applyDrag(xfrc);
      mujoco.mj_step(model, data);
    }
    data.xfrc_applied.fill(0);
    mujoco.mj_forward(model, data);
  }

  // Mouse spring: force at a point of the dragged body, as a force + torque about the body's centre of mass
  applyDrag(xfrc) {
    const b = this.dragBody, d = this.data;
    const xipos = d.xipos;
    const fx = this.dragForce[0], fy = this.dragForce[1], fz = this.dragForce[2];
    const rx = this.dragPoint[0] - xipos[3 * b], ry = this.dragPoint[1] - xipos[3 * b + 1], rz = this.dragPoint[2] - xipos[3 * b + 2];
    const o = 6 * b;
    xfrc[o] += fx; xfrc[o + 1] += fy; xfrc[o + 2] += fz;
    xfrc[o + 3] += ry * fz - rz * fy; xfrc[o + 4] += rz * fx - rx * fz; xfrc[o + 5] += rx * fy - ry * fx;
  }

  tiltDeg() {
    const zz = this.data.xmat[9 * this.pelvis + 8];
    return (Math.acos(Math.min(Math.max(zz, -1), 1)) * 180) / Math.PI;
  }
}

// ---------------------------------------------------------------- policy glue (history, previous action)
export class Tracker {
  // run(histFloat32[990], goalFloat32[730]) -> Promise<Float32Array[29]>: the ONNX session call
  constructor(robot, run) {
    this.robot = robot;
    this.run = run;
    this.hist = new Float32Array(HIST * OBS_DIM);
    this.goal = new Float32Array(GOAL_FRAMES * FRAME_DIM);
    this.obs = new Float64Array(OBS_DIM);
    this.prev = new Float64Array(NJ);
    this.fresh = true;
  }

  restart() { this.prev.fill(0); this.fresh = true; }

  // Policy on reference frame t, then one control step of the physics. Returns the raw action.
  async step(ref, t) {
    const obs = this.robot.observe(ref, t, this.prev, this.obs);
    const h = this.hist;
    if (this.fresh) {
      for (let k = 0; k < HIST; k++) for (let i = 0; i < OBS_DIM; i++) h[k * OBS_DIM + i] = obs[i];
      this.fresh = false;
    } else {
      h.copyWithin(0, OBS_DIM);
      for (let i = 0; i < OBS_DIM; i++) h[(HIST - 1) * OBS_DIM + i] = obs[i];
    }
    buildGoal(ref, t, this.goal);
    const action = await this.run(h, this.goal);
    this.robot.step(action);
    for (let j = 0; j < NJ; j++) this.prev[j] = action[j];
    return action;
  }
}

// ---------------------------------------------------------------- model loading
// Binary STL bytes of an indexed mesh (float32 vertices, uint32 faces); facet normals are recomputed.
export function stlBytes(verts, faces) {
  const nf = faces.length / 3;
  const buf = new ArrayBuffer(84 + 50 * nf), dv = new DataView(buf);
  dv.setUint32(80, nf, true);
  let o = 84;
  for (let f = 0; f < nf; f++) {
    const a = 3 * faces[3 * f], b = 3 * faces[3 * f + 1], c = 3 * faces[3 * f + 2];
    const ux = verts[b] - verts[a], uy = verts[b + 1] - verts[a + 1], uz = verts[b + 2] - verts[a + 2];
    const vx = verts[c] - verts[a], vy = verts[c + 1] - verts[a + 1], vz = verts[c + 2] - verts[a + 2];
    let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const n = Math.hypot(nx, ny, nz) || 1;
    nx /= n; ny /= n; nz /= n;
    for (const x of [nx, ny, nz]) { dv.setFloat32(o, x, true); o += 4; }
    for (const i of [a, b, c]) for (let k = 0; k < 3; k++) { dv.setFloat32(o, verts[i + k], true); o += 4; }
    o += 2;
  }
  return new Uint8Array(buf);
}

// The training scene from the files of media/live/: scene and robot XML (strings), the indexed meshes (ArrayBuffer)
// and their manifest ({name: {offset, nv, nf}}).
export function loadModel(mujoco, { scene, robot, meshes, manifest }) {
  const vfs = new mujoco.MjVFS();
  const enc = new TextEncoder();
  vfs.addBuffer("scene.xml", enc.encode(scene));
  vfs.addBuffer("g1.xml", enc.encode(robot));
  for (const [name, m] of Object.entries(manifest)) {
    const verts = new Float32Array(meshes, m.offset, 3 * m.nv);
    const faces = new Uint32Array(meshes, m.offset + 12 * m.nv, 3 * m.nf);
    vfs.addBuffer(`assets/${name}`, stlBytes(verts, faces));
  }
  const model = mujoco.MjModel.from_xml_path("scene.xml", vfs);
  vfs.delete();
  return model;
}
