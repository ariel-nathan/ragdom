/**
 * Clip format and sampler: a small, rig-independent container for joint-space animation (baked mocap / keyframe clips,
 * hand-authored key poses) that any feature can play back. Used by the clip gait (clipGait.ts) and meant to be shared
 * with get-up playback.
 *
 *   const clip = decodeClipPack(UAL1).get('Walk_Loop')!;       // or createClip({ ... }) from your own arrays
 *   const smp = new ClipSampler(rig, clip);                    // maps the clip's joint names onto the rig
 *   const fr = createClipFrame(rig);
 *   smp.sample(time, fr);                                       // or smp.sample(time, fr, true) for the mirror image
 *   fr.pose (joint targets, pose convention), fr.pelvisPos / fr.pelvisRot (heading frame), fr.root (integrated root
 *   motion x, z, yaw), fr.rootVel, fr.yawRate, fr.contact (left, right), fr.phase
 *
 * Conventions (same as rig/types.ts and gaitSource.ts): SI units, Y up, the character faces +Z, LEFT = +X, quaternions
 * xyzw. Every frame is in the clip's HEADING frame: the root moves on the ground, the pelvis is given relative to it.
 *  - pose: joint deltas D_j by JOINT NAME (pose convention: identity = the rig's rest pose; R_child = R_parent·Rp0⁻¹·D·Rc0).
 *    Names: lumbar, thoracic, neck, head, clavicle_l, shoulder_l, elbow_l, wrist_l, hip_l, knee_l, ankle_l, ... _r. On
 *    the stock rig's split spine a clip writes the LEADER joints (lumbar, thoracic) with the whole pair's rotation and the
 *    followers (lumbar_upper, thoracic_upper) stay identity: the pose convention of the split spine (pose.ts
 *    clampPoseToLimits / forwardKinematics fold and split pairs the same way). Joints a clip does not name are identity.
 *  - pelvisPos: pelvis body origin (its centre of mass), x left / z forward of the root, y = height above the ground.
 *  - pelvisRot: pelvis rotation relative to the heading frame (identity = upright, facing +Z).
 *  - rootVel: root velocity (m/s, heading frame); yawRate: rad/s, + turns toward +X (left).
 *  - contact: 1 when the clip has that foot on the ground.
 *  - Loop clips: frame 0 = phase 0 = left touchdown (gait clips); the last frame wraps to frame 0.
 * Mirroring (sample(t, out, true)) reflects the clip across the sagittal plane: left and right joints swap and every
 * rotation (x, y, z, w) becomes (x, −y, −z, w); x positions and velocities change sign, yaw rate changes sign, contacts
 * swap, and the phase shifts by 0.5 (so phase 0 is still a left touchdown). mirrorClipFrame() does the same to a frame.
 *
 * Allocation-free per sample. Linear interpolation between frames (positions), slerp (rotations).
 */
import type { RigInfo } from '../../../../rig/types.js';
import { slerp32t, slerp32to64t } from './qtyped.js';

export interface ClipData {
  readonly name: string;
  /** Frames per second of the stored frames. */
  readonly fps: number;
  readonly frames: number;
  readonly loop: boolean;
  /** Joint names (the two-segment trunk joint names; on a split spine they are the leaders). */
  readonly joints: readonly string[];
  /** frames × joints × 4. */
  readonly pose: Float32Array;
  /** frames × 3 (heading frame; y = height above the ground). */
  readonly pelvisPos: Float32Array;
  /** frames × 4. */
  readonly pelvisRot: Float32Array;
  /** frames × 3 (m/s, heading frame). */
  readonly rootVel: Float32Array;
  /** frames (rad/s). */
  readonly yawRate: Float32Array;
  /** frames × 2 (left, right), 0 / 1. */
  readonly contact: Uint8Array;
  /** Natural root speed (m/s, mean over the clip). */
  readonly speed: number;
  /** Loop gait clips: phase (0..1) of left lift-off, right touchdown, right lift-off (left touchdown = 0). */
  readonly events?: { readonly lOff: number; readonly rOn: number; readonly rOff: number };
}

/** Duration (s): loop clips frames / fps (the last frame wraps to the first), one-shots (frames − 1) / fps. */
export function clipDuration(c: ClipData): number {
  return c.loop ? c.frames / c.fps : Math.max(0, c.frames - 1) / c.fps;
}

export interface ClipFrame {
  readonly pose: Float32Array;
  readonly pelvisPos: Float64Array;
  readonly pelvisRot: Float64Array;
  readonly rootVel: Float64Array;
  /** Root motion integrated from time 0 (x, z, yaw; heading frame of time 0). */
  readonly root: Float64Array;
  readonly contact: Float64Array;
  yawRate: number;
  phase: number;
}

export function createClipFrame(rig: RigInfo): ClipFrame {
  const pose = new Float32Array(4 * rig.jointCount);
  for (let j = 0; j < rig.jointCount; j++) pose[4 * j + 3] = 1;
  const f: ClipFrame = {
    pose, pelvisPos: new Float64Array(3), pelvisRot: Float64Array.of(0, 0, 0, 1), rootVel: new Float64Array(3),
    root: new Float64Array(3), contact: new Float64Array(2), yawRate: 0.5, phase: 0.5,
  };
  f.yawRate = 0; f.phase = 0;
  return f;
}

/** Build a clip from plain arrays (missing channels: identity / zero / both feet down). */
export function createClip(d: {
  name: string; fps: number; loop: boolean; joints: readonly string[]; pose: ArrayLike<number>;
  pelvisPos?: ArrayLike<number>; pelvisRot?: ArrayLike<number>; rootVel?: ArrayLike<number>; yawRate?: ArrayLike<number>;
  contact?: ArrayLike<number>; events?: ClipData['events'];
}): ClipData {
  const J = d.joints.length;
  const frames = d.pose.length / (4 * J);
  if (!Number.isInteger(frames) || frames < 1) throw new Error(`createClip ${d.name}: pose length ${d.pose.length} is not frames × ${J} × 4`);
  const arr = (a: ArrayLike<number> | undefined, n: number, fill: (k: number) => number): Float32Array => {
    if (a) { if (a.length !== frames * n) throw new Error(`createClip ${d.name}: channel length ${a.length}, expected ${frames * n}`); return Float32Array.from(a); }
    return Float32Array.from({ length: frames * n }, (_, i) => fill(i % n));
  };
  const rootVel = arr(d.rootVel, 3, () => 0);
  let sp = 0;
  for (let i = 0; i < frames; i++) sp += Math.hypot(rootVel[3 * i]!, rootVel[3 * i + 2]!);
  return {
    name: d.name, fps: d.fps, frames, loop: d.loop, joints: [...d.joints], pose: Float32Array.from(d.pose),
    pelvisPos: arr(d.pelvisPos, 3, () => 0), pelvisRot: arr(d.pelvisRot, 4, (k) => (k === 3 ? 1 : 0)), rootVel,
    yawRate: arr(d.yawRate, 1, () => 0), contact: Uint8Array.from(d.contact ?? Array.from({ length: frames * 2 }, () => 1)),
    speed: sp / frames, ...(d.events ? { events: d.events } : {}),
  };
}

const mirrorName = (n: string): string => (n.endsWith('_l') ? `${n.slice(0, -2)}_r` : n.endsWith('_r') ? `${n.slice(0, -2)}_l` : n);

/**
 * Plays one clip on one rig. sample(time) wraps a loop clip and clamps a one-shot; samplePhase(phase) takes a phase
 * 0..1 of the clip's length. Allocation-free per call.
 */
export class ClipSampler {
  readonly clip: ClipData;
  readonly rig: RigInfo;
  readonly duration: number;
  /** Rig joint index per clip joint (−1: not on this rig, dropped). */
  private readonly map: Int32Array;
  /** Mirror pairs of rig joints (j, partner; a centre joint is its own partner), each pair once. */
  private readonly pairs: Int32Array;
  /** Cumulative root motion per frame (x, z, yaw), and the whole clip's (loop) displacement. */
  private readonly cum: Float64Array;
  private readonly cyc = new Float64Array(3);
  private readonly ta = new Float64Array(4);
  private readonly tb = new Float64Array(4);
  /** Scratch: [0] interpolation weight, [1] fractional frame (passed in arrays: no boxed double arguments). */
  private readonly su = new Float64Array(2);

  constructor(rig: RigInfo, clip: ClipData) {
    this.rig = rig;
    this.clip = clip;
    this.duration = clipDuration(clip);
    const J = clip.joints.length;
    this.map = new Int32Array(J);
    for (let k = 0; k < J; k++) this.map[k] = rig.jointIndex(clip.joints[k]!);
    const pairs: number[] = [];
    for (let j = 0; j < rig.jointCount; j++) {
      const m = rig.jointIndex(mirrorName(rig.jointNames[j]!));
      const mm = m < 0 ? j : m;
      if (mm >= j) pairs.push(j, mm);
    }
    this.pairs = Int32Array.from(pairs);
    // cumulative root motion, trapezoid between frames, in the heading frame of frame 0
    const F = clip.frames, dt = 1 / clip.fps, n = clip.loop ? F + 1 : F;
    this.cum = new Float64Array(3 * n);
    for (let i = 1; i < n; i++) {
      const a = (i - 1) % F, b = i % F;
      const yawA = this.cum[3 * (i - 1) + 2]!;
      const w = 0.5 * (clip.yawRate[a]! + clip.yawRate[b]!);
      const yawM = yawA + 0.5 * w * dt;
      const vx = 0.5 * (clip.rootVel[3 * a]! + clip.rootVel[3 * b]!), vz = 0.5 * (clip.rootVel[3 * a + 2]! + clip.rootVel[3 * b + 2]!);
      const c = Math.cos(yawM), s = Math.sin(yawM);
      this.cum[3 * i] = this.cum[3 * (i - 1)]! + (c * vx + s * vz) * dt;
      this.cum[3 * i + 1] = this.cum[3 * (i - 1) + 1]! + (-s * vx + c * vz) * dt;
      this.cum[3 * i + 2] = yawA + w * dt;
    }
    if (clip.loop) for (let c = 0; c < 3; c++) this.cyc[c] = this.cum[3 * F + c]!;
  }

  /** Sample at `time` (s). */
  sample(time: number, out: ClipFrame, mirror = false): void {
    const D = this.duration;
    let t = time, loops = 0;
    if (this.clip.loop) {
      if (D > 0) { loops = Math.floor(t / D); t -= loops * D; }
    } else if (t < 0) t = 0; else if (t > D) t = D;
    this.su[1] = t * this.clip.fps;
    this.at(out);
    if (mirror) this.mirrorFrame(out);
    // root motion: whole loops first (composed in sequence), then the part of the current loop
    let x = 0, z = 0, yaw = 0;
    for (let l = 0; l < loops; l++) {
      const c = Math.cos(yaw), s = Math.sin(yaw);
      x += c * this.cyc[0]! + s * this.cyc[1]!; z += -s * this.cyc[0]! + c * this.cyc[1]!; yaw += this.cyc[2]!;
    }
    const r = out.root, c = Math.cos(yaw), s = Math.sin(yaw);
    const px = r[0]!, pz = r[1]!;
    r[0] = x + c * px + s * pz; r[1] = z - s * px + c * pz; r[2] = yaw + r[2]!;
    if (mirror) { r[0] = -r[0]!; r[2] = -r[2]!; }
  }

  /** Sample at phase 0..1 of the clip (loop clips wrap, one-shots clamp). out.root is the motion from phase 0. */
  samplePhase(phase: number, out: ClipFrame, mirror = false): void {
    let p = phase;
    if (this.clip.loop) p -= Math.floor(p); else p = p < 0 ? 0 : p > 1 ? 1 : p;
    this.su[1] = p * (this.clip.loop ? this.clip.frames : this.clip.frames - 1);
    this.at(out);
    if (mirror) { this.mirrorFrame(out); out.root[0] = -out.root[0]!; out.root[2] = -out.root[2]!; }
  }

  /** Fractional frame su[1] (already wrapped / clamped). */
  private at(out: ClipFrame): void {
    const c = this.clip, F = c.frames, J = c.joints.length, su = this.su, f = su[1]!;
    let i0 = Math.floor(f);
    let u = f - i0;
    if (i0 >= (c.loop ? F : F - 1)) { i0 = c.loop ? F - 1 : F - 1; u = c.loop ? u : 0; }
    if (i0 < 0) { i0 = 0; u = 0; }
    const i1 = c.loop ? (i0 + 1) % F : Math.min(F - 1, i0 + 1);
    su[0] = u;
    const pose = out.pose, map = this.map;
    for (let k = 0; k < J; k++) {
      const j = map[k]!;
      if (j < 0) continue;
      slerp32t(pose, 4 * j, c.pose, 4 * (i0 * J + k), c.pose, 4 * (i1 * J + k), su);
    }
    for (let q = 0; q < 3; q++) {
      out.pelvisPos[q] = c.pelvisPos[3 * i0 + q]! + u * (c.pelvisPos[3 * i1 + q]! - c.pelvisPos[3 * i0 + q]!);
      out.rootVel[q] = c.rootVel[3 * i0 + q]! + u * (c.rootVel[3 * i1 + q]! - c.rootVel[3 * i0 + q]!);
    }
    slerp32to64t(out.pelvisRot, 0, c.pelvisRot, 4 * i0, c.pelvisRot, 4 * i1, su);
    out.yawRate = c.yawRate[i0]! + u * (c.yawRate[i1]! - c.yawRate[i0]!);
    // contact: the nearer frame's flag
    const ic = u < 0.5 ? i0 : i1;
    const cl = c.contact[2 * ic]!, cr = c.contact[2 * ic + 1]!;
    // root motion within the clip, in the heading frame of frame 0
    const cum = this.cum, n0 = 3 * i0, n1 = 3 * (c.loop ? i0 + 1 : i1);
    out.root[0] = cum[n0]! + u * (cum[n1]! - cum[n0]!);
    out.root[1] = cum[n0 + 1]! + u * (cum[n1 + 1]! - cum[n0 + 1]!);
    out.root[2] = cum[n0 + 2]! + u * (cum[n1 + 2]! - cum[n0 + 2]!);
    out.contact[0] = cl; out.contact[1] = cr;
    out.phase = c.loop ? f / F : F > 1 ? f / (F - 1) : 0;
  }

  /** Mirror the frame at() wrote (all but the root, which the callers mirror after composing it). */
  private mirrorFrame(out: ClipFrame): void {
    const P = this.pairs, pose = out.pose;
    for (let i = 0; i < P.length; i += 2) {
      const a = 4 * P[i]!, b = 4 * P[i + 1]!;
      const ax = pose[a]!, ay = pose[a + 1]!, az = pose[a + 2]!, aw = pose[a + 3]!;
      pose[a] = pose[b]!; pose[a + 1] = -pose[b + 1]!; pose[a + 2] = -pose[b + 2]!; pose[a + 3] = pose[b + 3]!;
      pose[b] = ax; pose[b + 1] = -ay; pose[b + 2] = -az; pose[b + 3] = aw;
    }
    out.pelvisPos[0] = -out.pelvisPos[0]!;
    out.rootVel[0] = -out.rootVel[0]!;
    out.pelvisRot[1] = -out.pelvisRot[1]!; out.pelvisRot[2] = -out.pelvisRot[2]!;
    out.yawRate = -out.yawRate;
    const cl = out.contact[0]!; out.contact[0] = out.contact[1]!; out.contact[1] = cl;
    if (this.clip.loop) { const ph = out.phase + 0.5; out.phase = ph >= 1 ? ph - 1 : ph; }
  }
}

/** Mirror a frame in place or into dst (see the module comment). `rig` gives the left/right joint pairs. */
export function mirrorClipFrame(rig: RigInfo, src: ClipFrame, dst: ClipFrame): void {
  const J = rig.jointCount;
  const pose = src.pose;
  // pairwise swap through a stack-free loop: handle each pair once
  for (let j = 0; j < J; j++) {
    const m = rig.jointIndex(mirrorName(rig.jointNames[j]!));
    const mm = m < 0 ? j : m;
    if (mm < j) continue;
    const ax = pose[4 * j]!, ay = pose[4 * j + 1]!, az = pose[4 * j + 2]!, aw = pose[4 * j + 3]!;
    const bx = pose[4 * mm]!, by = pose[4 * mm + 1]!, bz = pose[4 * mm + 2]!, bw = pose[4 * mm + 3]!;
    dst.pose[4 * mm] = ax; dst.pose[4 * mm + 1] = 0 - ay; dst.pose[4 * mm + 2] = 0 - az; dst.pose[4 * mm + 3] = aw;
    dst.pose[4 * j] = bx; dst.pose[4 * j + 1] = 0 - by; dst.pose[4 * j + 2] = 0 - bz; dst.pose[4 * j + 3] = bw;
  }
  dst.pelvisPos[0] = 0 - src.pelvisPos[0]!; dst.pelvisPos[1] = src.pelvisPos[1]!; dst.pelvisPos[2] = src.pelvisPos[2]!;
  dst.pelvisRot[0] = src.pelvisRot[0]!; dst.pelvisRot[1] = 0 - src.pelvisRot[1]!; dst.pelvisRot[2] = 0 - src.pelvisRot[2]!; dst.pelvisRot[3] = src.pelvisRot[3]!;
  dst.rootVel[0] = 0 - src.rootVel[0]!; dst.rootVel[1] = src.rootVel[1]!; dst.rootVel[2] = src.rootVel[2]!;
  dst.root[0] = 0 - src.root[0]!; dst.root[1] = src.root[1]!; dst.root[2] = 0 - src.root[2]!;
  const l = src.contact[0]!; dst.contact[0] = src.contact[1]!; dst.contact[1] = l;
  dst.yawRate = 0 - src.yawRate;
  dst.phase = src.phase + 0.5 >= 1 ? src.phase - 0.5 : src.phase + 0.5;
}

// ---------------------------------------------------------------------------------------------------------------------
// Packed form (what the bake writes): Int16 frames in base64, one string per clip.

export interface ClipPackData {
  readonly version: 1;
  readonly source: string;
  readonly joints: readonly string[];
  readonly clips: readonly {
    readonly name: string; readonly fps: number; readonly frames: number; readonly loop: boolean; readonly speed: number;
    readonly events?: { readonly lOff: number; readonly rOn: number; readonly rOff: number };
    /** base64 of Int16 little-endian, per frame: joints×4 quaternion (/32767), pelvisPos 3 (/POS), pelvisRot 4 (/32767),
     *  rootVel 3 (/VEL), yawRate 1 (/VEL), contact bits 1 (bit 0 left, bit 1 right). */
    readonly data: string;
  }[];
}

export const PACK_POS = 32767 / 4;
export const PACK_VEL = 32767 / 16;

const B64 = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/';

function b64encode(bytes: Uint8Array): string {
  let s = '';
  for (let i = 0; i < bytes.length; i += 3) {
    const a = bytes[i]!, b = i + 1 < bytes.length ? bytes[i + 1]! : 0, c = i + 2 < bytes.length ? bytes[i + 2]! : 0;
    const n = (a << 16) | (b << 8) | c;
    s += B64[(n >> 18) & 63]! + B64[(n >> 12) & 63]! + (i + 1 < bytes.length ? B64[(n >> 6) & 63]! : '=') + (i + 2 < bytes.length ? B64[n & 63]! : '=');
  }
  return s;
}

function b64decode(s: string): Uint8Array {
  const lut = new Int16Array(128).fill(-1);
  for (let i = 0; i < 64; i++) lut[B64.charCodeAt(i)] = i;
  const clean = s.replace(/=+$/, '');
  const out = new Uint8Array(Math.floor((clean.length * 3) / 4));
  let o = 0;
  for (let i = 0; i < clean.length; i += 4) {
    const n = (lut[clean.charCodeAt(i)]! << 18) | (lut[clean.charCodeAt(i + 1)]! << 12) | ((i + 2 < clean.length ? lut[clean.charCodeAt(i + 2)]! : 0) << 6) | (i + 3 < clean.length ? lut[clean.charCodeAt(i + 3)]! : 0);
    if (o < out.length) out[o++] = (n >> 16) & 255;
    if (o < out.length) out[o++] = (n >> 8) & 255;
    if (o < out.length) out[o++] = n & 255;
  }
  return out;
}

const q16 = (x: number, s: number): number => Math.max(-32767, Math.min(32767, Math.round(x * s)));

/** Encode clips (sharing one joint list) into the packed form. Deterministic. */
export function encodeClipPack(source: string, clips: readonly ClipData[]): ClipPackData {
  const joints = clips[0]?.joints ?? [];
  const J = joints.length, W = 4 * J + 12;
  return {
    version: 1, source, joints: [...joints],
    clips: clips.map((c) => {
      if (c.joints.join() !== joints.join()) throw new Error('encodeClipPack: clips must share one joint list');
      const v = new Int16Array(c.frames * W);
      for (let i = 0; i < c.frames; i++) {
        let o = i * W;
        for (let k = 0; k < 4 * J; k++) v[o++] = q16(c.pose[4 * J * i + k]!, 32767);
        for (let k = 0; k < 3; k++) v[o++] = q16(c.pelvisPos[3 * i + k]!, PACK_POS);
        for (let k = 0; k < 4; k++) v[o++] = q16(c.pelvisRot[4 * i + k]!, 32767);
        for (let k = 0; k < 3; k++) v[o++] = q16(c.rootVel[3 * i + k]!, PACK_VEL);
        v[o++] = q16(c.yawRate[i]!, PACK_VEL);
        v[o++] = (c.contact[2 * i]! ? 1 : 0) | (c.contact[2 * i + 1]! ? 2 : 0);
      }
      const bytes = new Uint8Array(v.length * 2);
      for (let k = 0; k < v.length; k++) { bytes[2 * k] = v[k]! & 255; bytes[2 * k + 1] = (v[k]! >> 8) & 255; }
      const round = (x: number): number => Math.round(x * 1e4) / 1e4;
      return {
        name: c.name, fps: c.fps, frames: c.frames, loop: c.loop, speed: round(c.speed),
        ...(c.events ? { events: { lOff: round(c.events.lOff), rOn: round(c.events.rOn), rOff: round(c.events.rOff) } } : {}),
        data: b64encode(bytes),
      };
    }),
  };
}

/** Decode a pack into clips by name (quaternions renormalised). */
export function decodeClipPack(pack: ClipPackData): Map<string, ClipData> {
  const J = pack.joints.length, W = 4 * J + 12;
  const out = new Map<string, ClipData>();
  for (const c of pack.clips) {
    const bytes = b64decode(c.data);
    const F = c.frames;
    if (bytes.length !== F * W * 2) throw new Error(`decodeClipPack ${c.name}: ${bytes.length} bytes, expected ${F * W * 2}`);
    const rd = (k: number): number => { const v = bytes[2 * k]! | (bytes[2 * k + 1]! << 8); return v >= 32768 ? v - 65536 : v; };
    const pose = new Float32Array(F * 4 * J), pelvisPos = new Float32Array(F * 3), pelvisRot = new Float32Array(F * 4);
    const rootVel = new Float32Array(F * 3), yawRate = new Float32Array(F), contact = new Uint8Array(F * 2);
    const nq = (a: Float32Array, o: number): void => {
      const l = Math.hypot(a[o]!, a[o + 1]!, a[o + 2]!, a[o + 3]!) || 1;
      for (let q = 0; q < 4; q++) a[o + q] = a[o + q]! / l;
    };
    for (let i = 0; i < F; i++) {
      let o = i * W;
      for (let k = 0; k < 4 * J; k++) pose[4 * J * i + k] = rd(o++) / 32767;
      for (let k = 0; k < J; k++) nq(pose, 4 * (J * i + k));
      for (let k = 0; k < 3; k++) pelvisPos[3 * i + k] = rd(o++) / PACK_POS;
      for (let k = 0; k < 4; k++) pelvisRot[4 * i + k] = rd(o++) / 32767;
      nq(pelvisRot, 4 * i);
      for (let k = 0; k < 3; k++) rootVel[3 * i + k] = rd(o++) / PACK_VEL;
      yawRate[i] = rd(o++) / PACK_VEL;
      const b = rd(o++);
      contact[2 * i] = b & 1; contact[2 * i + 1] = (b >> 1) & 1;
    }
    out.set(c.name, {
      name: c.name, fps: c.fps, frames: F, loop: c.loop, joints: pack.joints, pose, pelvisPos, pelvisRot, rootVel, yawRate,
      contact, speed: c.speed, ...(c.events ? { events: c.events } : {}),
    });
  }
  return out;
}
