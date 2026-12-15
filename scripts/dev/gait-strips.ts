/**
 * Dev viewer + numbers for the clip gait at running speeds.
 *   npx tsx scripts/dev/gait-strips.ts [--glb <UAL1_Standard_RM.glb>] [--out reports/gait/<name>] [--speeds 1,1.4,2,...]
 * Writes <out>.html (side and front stick-figure strips of one cycle per row) and <out>.md / <out>.json (gait numbers):
 *  (a) the source clips (Walk / Jog / Sprint) on the source skeleton (needs the GLB; skipped when it is absent),
 *  (b) the retargeted clips at their natural speed (ClipSampler + FK),
 *  (c) createClipGait's output (pose + pelvis, heading frame, before the animated mode's ground / foot-lock pass) at each
 *      speed, at steady state.
 * Numbers per row: cadence (steps/s), stride (m per full cycle), duty factor and flight fraction (geometric: lowest sole
 * point within 1.5 cm of the ground), pelvis bounce (hip-centre height range), trunk lean (hip centre -> neck base from
 * vertical, + forward), arm swing (upper-arm sagittal angle range), elbow flexion (mean), wrist distance from the midline,
 * peak knee flexion in swing / stance, thigh angle to the trunk (peak flexion / extension), foot slip of a down foot
 * (heading frame, |sole speed + v|), joint-limit clamping (gait: leg IK and other joints, deg max / mean), ground
 * penetration (lowest sole corner below 0).
 */
import { existsSync, mkdirSync, writeFileSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { createRigInfo, HUMANOID } from '../../src/rig/index.js';
import type { RigInfo } from '../../src/rig/types.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';
import { ClipSampler, createClipFrame, createClipGait, decodeClipPack, UAL1 } from '../../src/behaviours/library/locomotion/animated/index.js';
import { createGaitSample } from '../../src/behaviours/library/locomotion/gaitSource.js';
import { readGltf } from '../anim-glb.js';
import { SourceSkeleton } from '../anim-bake.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '../..');
const { values } = parseArgs({ options: {
  glb: { type: 'string', default: resolve(root, '../../../reports/models/quaternius-animation-library/Universal Animation Library[Standard]/Unreal-Godot/UAL1_Standard_RM.glb') },
  out: { type: 'string', default: 'reports/gait/strips' }, speeds: { type: 'string', default: '1,1.4,2,2.5,3,4,5.4' }, scale: { type: 'string', default: '72' }, gaitOnly: { type: 'boolean', default: false },
}, strict: true });
const speeds = values.speeds!.split(',').map(Number);
const out = resolve(root, values.out!);
mkdirSync(dirname(out), { recursive: true });

type V = [number, number, number];
/** Landmarks of one sample (heading frame: x left, y up, z forward; metres). */
interface Lm {
  hipL: V; hipR: V; kneeL: V; kneeR: V; ankL: V; ankR: V; heelL: V; heelR: V; toeL: V; toeR: V;
  neck: V; head: V; shL: V; shR: V; elL: V; elR: V; wrL: V; wrR: V; hdL: V; hdR: V; chest: V;
  /** Lowest sole point height per foot, and its horizontal position (x, z). */
  lowL: number; lowR: number; lowPL: V; lowPR: V;
  /** Foot contact points (ragdom: 4 sole corners; source: heel, ball, toe). */
  cL: V[]; cR: V[];
  /** Skeleton segments to draw: [a, b, side 0 centre / 1 left / 2 right]. */
  seg: [V, V, number][];
  flagL?: number; flagR?: number;
}
const sub = (a: V, b: V): V => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mid = (a: V, b: V): V => [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2];
const len = (a: V): number => Math.hypot(a[0], a[1], a[2]);
const ang = (a: V, b: V): number => Math.acos(Math.max(-1, Math.min(1, (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (len(a) * len(b))))) * 180 / Math.PI;
const qrot = (q: ArrayLike<number>, v: ArrayLike<number>): V => {
  const x = q[0]!, y = q[1]!, z = q[2]!, w = q[3]!;
  const tx = 2 * (y * v[2]! - z * v[1]!), ty = 2 * (z * v[0]! - x * v[2]!), tz = 2 * (x * v[1]! - y * v[0]!);
  return [v[0]! + w * tx + y * tz - z * ty, v[1]! + w * ty + z * tx - x * tz, v[2]! + w * tz + x * ty - y * tx];
};

// ---- ragdom landmarks from FK ----
const rig = createRigInfo(HUMANOID);
function ragdomLm(rig: RigInfo, st: Float64Array): Lm {
  const P = (i: number): V => [st[7 * i]!, st[7 * i + 1]!, st[7 * i + 2]!];
  const Q = (i: number): number[] => [st[7 * i + 3]!, st[7 * i + 4]!, st[7 * i + 5]!, st[7 * i + 6]!];
  const rp = rig.partRestPosition, rr = rig.partRestRotation;
  const inv = (i: number): number[] => [-rr[4 * i]!, -rr[4 * i + 1]!, -rr[4 * i + 2]!, rr[4 * i + 3]!];
  const qm = (a: number[], b: number[]): number[] => [
    a[3]! * b[0]! + a[0]! * b[3]! + a[1]! * b[2]! - a[2]! * b[1]!, a[3]! * b[1]! - a[0]! * b[2]! + a[1]! * b[3]! + a[2]! * b[0]!,
    a[3]! * b[2]! + a[0]! * b[1]! - a[1]! * b[0]! + a[2]! * b[3]!, a[3]! * b[3]! - a[0]! * b[0]! - a[1]! * b[1]! - a[2]! * b[2]!];
  /** World position of a point given in the rest pose, attached to part i. */
  const at = (i: number, p0: ArrayLike<number>): V => {
    const d: V = [p0[0]! - rp[3 * i]!, p0[1]! - rp[3 * i + 1]!, p0[2]! - rp[3 * i + 2]!];
    const v = qrot(qm(Q(i), inv(i)), d), p = P(i);
    return [p[0] + v[0], p[1] + v[1], p[2] + v[2]];
  };
  const J = (name: string): V => { const j = rig.jointIndex(name), c = rig.jointChild[j]!; return at(c, rig.def.parts[c]!.joint!.anchor); };
  const part = (n: string): number => rig.partIndex(n);
  const fs = rig.def.parts[rig.footL]!.shape;
  const [hx, hy, hz] = fs.kind === 'box' ? fs.halfExtents : [0.05, 0.03, 0.12];
  const foot = (fi: number): { heel: V; toe: V; low: number; lowP: V; cs: V[] } => {
    const c = [rp[3 * fi]!, rp[3 * fi + 1]!, rp[3 * fi + 2]!];
    let low = Infinity, lowP: V = [0, 0, 0];
    const cs: V[] = [];
    for (let k = 0; k < 4; k++) {
      const p = at(fi, [c[0]! + (k & 1 ? -hx : hx), c[1]! - hy, c[2]! + (k & 2 ? -hz : hz)]);
      cs.push(p);
      if (p[1] < low) { low = p[1]; lowP = p; }
    }
    return { heel: at(fi, [c[0]!, c[1]! - hy, c[2]! - hz]), toe: at(fi, [c[0]!, c[1]! - hy, c[2]! + hz]), low, lowP, cs };
  };
  const fl = foot(rig.footL), fr = foot(rig.footR);
  const hand = (s: string): V => { const i = part(`hand_${s}`); const w = J(`wrist_${s}`); const c = P(i); return [2 * c[0] - w[0], 2 * c[1] - w[1], 2 * c[2] - w[2]]; };
  const L: Lm = {
    hipL: J('hip_l'), hipR: J('hip_r'), kneeL: J('knee_l'), kneeR: J('knee_r'), ankL: J('ankle_l'), ankR: J('ankle_r'),
    heelL: fl.heel, heelR: fr.heel, toeL: fl.toe, toeR: fr.toe, neck: J('neck'), head: P(rig.head), chest: J('thoracic'),
    shL: J('shoulder_l'), shR: J('shoulder_r'), elL: J('elbow_l'), elR: J('elbow_r'), wrL: J('wrist_l'), wrR: J('wrist_r'),
    hdL: hand('l'), hdR: hand('r'), lowL: fl.low, lowR: fr.low, lowPL: fl.lowP, lowPR: fr.lowP, cL: fl.cs, cR: fr.cs, seg: [],
  };
  // skeleton: every joint to its parent part's joint (pelvis: its COM)
  for (let j = 0; j < rig.jointCount; j++) {
    const c = rig.jointChild[j]!, p = rig.partParent[c]!, pj = rig.partJoint[p]!;
    const a = at(c, rig.def.parts[c]!.joint!.anchor), b = pj >= 0 ? at(p, rig.def.parts[p]!.joint!.anchor) : P(p);
    const n = rig.jointNames[j]!;
    L.seg.push([b, a, n.endsWith('_l') ? 1 : n.endsWith('_r') ? 2 : 0]);
  }
  L.seg.push([L.wrL, L.hdL, 1], [L.wrR, L.hdR, 2], [L.ankL, L.heelL, 1], [L.heelL, L.toeL, 1], [L.toeL, L.ankL, 1], [L.ankR, L.heelR, 2], [L.heelR, L.toeR, 2], [L.toeR, L.ankR, 2]);
  return L;
}

// ---- source landmarks ----
let src: SourceSkeleton | null = null;
if (existsSync(values.glb!)) src = new SourceSkeleton(readGltf(values.glb!));
function srcLm(anim: string, t: number): Lm {
  const s = src!, { P, R } = s.pose(anim, t), rest = s.pose(null, 0);
  const B = (n: string): number => s.bone(n);
  const rq = R[B('root')]!, rr = rest.R[B('root')]!;
  const rel = [rq[3] * -rr[0] + rq[0] * rr[3] + rq[1] * -rr[2] - rq[2] * -rr[1], rq[3] * -rr[1] - rq[0] * -rr[2] + rq[1] * rr[3] + rq[2] * -rr[0],
    rq[3] * -rr[2] + rq[0] * -rr[1] - rq[1] * -rr[0] + rq[2] * rr[3], rq[3] * rr[3] - rq[0] * -rr[0] - rq[1] * -rr[1] - rq[2] * -rr[2]];
  const f = qrot(rel, [0, 0, 1]), yaw = Math.atan2(f[0], f[2]);
  const rp = P[B('root')]!, hi = [0, Math.sin(-yaw / 2), 0, Math.cos(-yaw / 2)];
  const H = (n: string): V => { const p = P[B(n)]!; return qrot(hi, [p[0] - rp[0], p[1], p[2] - rp[2]]); };
  const ah = rest.P[B('foot_l')]![1];
  const heel = (side: string): V => { const a = H(`foot_${side}`), b = H(`ball_${side}`); const d = sub(b, a); const l = Math.hypot(d[0], d[2]) || 1; return [a[0] - 0.05 * d[0] / l, a[1] - ah, a[2] - 0.05 * d[2] / l]; };
  const L: Lm = {
    hipL: H('thigh_l'), hipR: H('thigh_r'), kneeL: H('calf_l'), kneeR: H('calf_r'), ankL: H('foot_l'), ankR: H('foot_r'),
    heelL: heel('l'), heelR: heel('r'), toeL: H('ball_leaf_l'), toeR: H('ball_leaf_r'), neck: H('neck_01'), head: H('Head'), chest: H('spine_03'),
    shL: H('upperarm_l'), shR: H('upperarm_r'), elL: H('lowerarm_l'), elR: H('lowerarm_r'), wrL: H('hand_l'), wrR: H('hand_r'),
    hdL: H('middle_01_l'), hdR: H('middle_01_r'), lowL: 0, lowR: 0, lowPL: [0, 0, 0], lowPR: [0, 0, 0], cL: [], cR: [], seg: [],
  };
  for (const s2 of ['l', 'r'] as const) {
    const pts = [s2 === 'l' ? L.heelL : L.heelR, H(`ball_${s2}`), s2 === 'l' ? L.toeL : L.toeR];
    let low = Infinity, lp: V = [0, 0, 0];
    for (const p of pts) if (p[1] < low) { low = p[1]; lp = p; }
    if (s2 === 'l') { L.lowL = low; L.lowPL = lp; L.cL = pts; } else { L.lowR = low; L.lowPR = lp; L.cR = pts; }
  }
  const ch: [string, string, number][] = [['pelvis', 'spine_01', 0], ['spine_01', 'spine_02', 0], ['spine_02', 'spine_03', 0], ['spine_03', 'neck_01', 0], ['neck_01', 'Head', 0]];
  for (const [s2, k] of [['l', 1], ['r', 2]] as const) ch.push(['spine_03', `clavicle_${s2}`, k], [`clavicle_${s2}`, `upperarm_${s2}`, k], [`upperarm_${s2}`, `lowerarm_${s2}`, k], [`lowerarm_${s2}`, `hand_${s2}`, k], [`hand_${s2}`, `middle_01_${s2}`, k],
    ['pelvis', `thigh_${s2}`, k], [`thigh_${s2}`, `calf_${s2}`, k], [`calf_${s2}`, `foot_${s2}`, k], [`foot_${s2}`, `ball_${s2}`, k], [`ball_${s2}`, `ball_leaf_${s2}`, k]);
  for (const [a, b, k] of ch) L.seg.push([H(a), H(b), k]);
  L.seg.push([L.ankL, L.heelL, 1], [L.heelL, H('ball_l'), 1], [L.ankR, L.heelR, 2], [L.heelR, H('ball_r'), 2]);
  return L;
}

// ---- metrics ----
interface Row { label: string; kind: string; v: number; f: number; frames: Lm[]; dense: Lm[]; dt: number; clamp?: number[][] }
function metrics(r: Row): Record<string, number> {
  const D = r.dense, n = D.length;
  const ground = r.kind === 'source' ? Math.min(...D.map((l) => Math.min(l.lowL, l.lowR))) : 0;
  const tol = r.kind === 'source' ? 0.03 : 0.015;
  const down = (l: Lm, s: number): boolean => (s === 0 ? l.lowL : l.lowR) < ground + tol;
  let dl = 0, fl = 0;
  for (const l of D) { const a = down(l, 0), b = down(l, 1); dl += (a ? 1 : 0) + (b ? 1 : 0); if (!a && !b) fl++; }
  const hipY = D.map((l) => mid(l.hipL, l.hipR)[1]);
  const lean = D.map((l) => { const d = sub(l.neck, mid(l.hipL, l.hipR)); return Math.atan2(d[2], d[1]) * 180 / Math.PI; });
  const arm = (s: number): number[] => D.map((l) => { const d = sub(s === 0 ? l.elL : l.elR, s === 0 ? l.shL : l.shR); return Math.atan2(d[2], -d[1]) * 180 / Math.PI; });
  const elb = D.map((l) => 180 - 0.5 * (ang(sub(l.shL, l.elL), sub(l.wrL, l.elL)) + ang(sub(l.shR, l.elR), sub(l.wrR, l.elR))));
  const wrX = D.map((l) => 0.5 * (Math.abs(l.wrL[0] - mid(l.hipL, l.hipR)[0]) + Math.abs(l.wrR[0] - mid(l.hipL, l.hipR)[0])));
  const knee = (l: Lm, s: number): number => 180 - (s === 0 ? ang(sub(l.hipL, l.kneeL), sub(l.ankL, l.kneeL)) : ang(sub(l.hipR, l.kneeR), sub(l.ankR, l.kneeR)));
  const thigh = (l: Lm, s: number): number => {
    const tr = sub(mid(l.hipL, l.hipR), l.neck), th = s === 0 ? sub(l.kneeL, l.hipL) : sub(l.kneeR, l.hipR);
    const a1 = Math.atan2(tr[2], -tr[1]), a2 = Math.atan2(th[2], -th[1]);
    return (a2 - a1) * 180 / Math.PI;
  };
  let kSw = 0, kSt = 0, hF = -1e9, hE = 1e9, tF = -1e9, tE = 1e9;
  for (const l of D) for (let s = 0; s < 2; s++) {
    const k = knee(l, s);
    if (down(l, s)) kSt = Math.max(kSt, k); else kSw = Math.max(kSw, k);
    const t = thigh(l, s); hF = Math.max(hF, t); hE = Math.min(hE, t);
    const th = s === 0 ? sub(l.kneeL, l.hipL) : sub(l.kneeR, l.hipR), tv = Math.atan2(th[2], -th[1]) * 180 / Math.PI;
    tF = Math.max(tF, tv); tE = Math.min(tE, tv);
  }
  let slip = 0, sn = 0, pen = 0;
  for (let i = 0; i + 1 < n; i++) for (let s = 0; s < 2; s++) {
    const a = D[i]!, b = D[i + 1]!;
    if (!down(a, s) || !down(b, s)) continue;
    const ca = s === 0 ? a.cL : a.cR, cb = s === 0 ? b.cL : b.cR;
    let ki = 0;
    for (let k = 1; k < ca.length; k++) if (ca[k]![1] < ca[ki]![1]) ki = k;
    const pa = ca[ki]!, pb = cb[ki]!;
    slip += Math.hypot((pb[0] - pa[0]) / r.dt, (pb[2] - pa[2]) / r.dt + r.v); sn++;
  }
  for (const l of D) pen = Math.max(pen, -Math.min(l.lowL, l.lowR));
  const range = (a: number[]): number => Math.max(...a) - Math.min(...a);
  const mean = (a: number[]): number => a.reduce((x, y) => x + y, 0) / a.length;
  const m: Record<string, number> = {
    v: r.v, cadence: 2 * r.f, stride: r.f > 0 ? r.v / r.f : 0, duty: dl / (2 * n), flight: fl / n,
    bounce: range(hipY), hipH: mean(hipY), lean: mean(lean), leanRange: range(lean), armSwing: 0.5 * (range(arm(0)) + range(arm(1))),
    elbow: mean(elb), wristX: mean(wrX), kneeSwing: kSw, kneeStance: kSt, hipFlex: hF, hipExt: hE, thighFwd: tF, thighBack: tE, slip: sn ? slip / sn : 0, pen,
  };
  if (r.clamp) {
    const names = ['hip', 'knee', 'ankle'];
    for (let k = 0; k < 3; k++) {
      const a = r.clamp.flatMap((c) => [c[k]!, c[3 + k]!]).map((x) => x * 180 / Math.PI);
      m[`clamp_${names[k]}_max`] = Math.max(...a); m[`clamp_${names[k]}_mean`] = mean(a);
    }
    const o = r.clamp.map((c) => c[6]! * 180 / Math.PI);
    m.clamp_other_max = Math.max(...o); m.clamp_other_mean = mean(o);
  }
  return m;
}

// ---- rest-pose trunk lean (hip centre -> neck base), to read the lean columns against ----
{
  const fr0 = createClipFrame(rig), stR = new Float64Array(7 * rig.partCount);
  const pr = [rig.partRestPosition[3 * rig.pelvis]!, rig.partRestPosition[3 * rig.pelvis + 1]!, rig.partRestPosition[3 * rig.pelvis + 2]!];
  forwardKinematics(rig, fr0.pose, pr, [0, 0, 0, 1], stR, 7);
  const l = ragdomLm(rig, stR), d = sub(l.neck, mid(l.hipL, l.hipR));
  console.log(`rest lean ragdom ${(Math.atan2(d[2], d[1]) * 180 / Math.PI).toFixed(1)} deg, shoulder width ${(l.shL[0] - l.shR[0]).toFixed(3)} m, hip width ${(l.hipL[0] - l.hipR[0]).toFixed(3)} m`);
  if (src) {
    const rs = src.pose(null, 0), B = (n: string): V => rs.P[src!.bone(n)]! as V;
    const d2 = sub(B('neck_01'), mid(B('thigh_l'), B('thigh_r')));
    console.log(`rest lean source ${(Math.atan2(d2[2], d2[1]) * 180 / Math.PI).toFixed(1)} deg, shoulder width ${(B('upperarm_l')[0] - B('upperarm_r')[0]).toFixed(3)} m, hip width ${(B('thigh_l')[0] - B('thigh_r')[0]).toFixed(3)} m`);
  }
}

// ---- rows ----
const rows: Row[] = [];
const clips = decodeClipPack(UAL1);
const NF = 8, DENSE = 240;
const st = new Float64Array(7 * rig.partCount);
for (const name of ['Walk_Loop', 'Jog_Fwd_Loop', 'Sprint_Loop']) {
  const c = clips.get(name)!, T = c.frames / c.fps;
  if (src) {
    const frames = Array.from({ length: NF }, (_, i) => srcLm(name, ((i / NF + (c.events ? 0 : 0)) * T) % T));
    // source phase 0 is the source's own frame 0, not a left touchdown; fine for looks
    const dense = Array.from({ length: 120 }, (_, i) => srcLm(name, (i / 120) * T));
    rows.push({ label: `(a) source ${name}`, kind: 'source', v: c.speed / 1.0121, f: 1 / T, frames, dense, dt: T / 120 });
  }
  const smp = new ClipSampler(rig, c), fr = createClipFrame(rig);
  const lm = (p: number): Lm => { smp.samplePhase(p, fr); forwardKinematics(rig, fr.pose, fr.pelvisPos, fr.pelvisRot, st, 7); const l = ragdomLm(rig, st); l.flagL = fr.contact[0]; l.flagR = fr.contact[1]; return l; };
  rows.push({ label: `(b) retargeted ${name} @ ${c.speed.toFixed(2)}`, kind: 'retarget', v: c.speed, f: 1 / T, frames: Array.from({ length: NF }, (_, i) => lm(i / NF)), dense: Array.from({ length: 120 }, (_, i) => lm(i / 120)), dt: T / 120 });
}
// ---- retarget fidelity: retargeted clip vs source, frame-aligned (the bake rotates loops to a left touchdown) ----
const fid: string[] = ['| clip | thigh dir | shin dir | trunk dir (hip->neck) | upper arm dir | forearm dir | wrist pos (m, rel. shoulder) | hip-centre pos (m) | ankle pos (m) |', '|---|---|---|---|---|---|---|---|---|'];
if (src) for (const name of ['Walk_Loop', 'Jog_Fwd_Loop', 'Sprint_Loop']) {
  const c = clips.get(name)!, F = c.frames, T = F / c.fps, k = 1.0121;
  const smp = new ClipSampler(rig, c), fr = createClipFrame(rig);
  const S = Array.from({ length: F }, (_, i) => srcLm(name, (i / F) * T));
  const R = Array.from({ length: F }, (_, i) => { smp.samplePhase(i / F, fr); forwardKinematics(rig, fr.pose, fr.pelvisPos, fr.pelvisRot, st, 7); return ragdomLm(rig, st); });
  let best = 0, bestE = Infinity;
  for (let sh = 0; sh < F; sh++) {
    let e = 0;
    for (let f = 0; f < F; f++) { const a = S[(f + sh) % F]!, b = R[f]!; e += len(sub(b.ankL, a.ankL.map((x) => x * k) as V)); }
    if (e < bestE) { bestE = e; best = sh; }
  }
  const acc: Record<string, number[]> = {};
  const add = (n: string, x: number): void => { (acc[n] ??= []).push(x); };
  for (let f = 0; f < F; f++) {
    const a = S[(f + best) % F]!, b = R[f]!;
    for (const [sa, sb] of ([[a.hipL, a.kneeL, a.ankL, a.shL, a.elL, a.wrL], [a.hipR, a.kneeR, a.ankR, a.shR, a.elR, a.wrR]].map((x, i) => [x, i === 0 ? [b.hipL, b.kneeL, b.ankL, b.shL, b.elL, b.wrL] : [b.hipR, b.kneeR, b.ankR, b.shR, b.elR, b.wrR]] as [V[], V[]])) as [[V, V, V, V, V, V], [V, V, V, V, V, V]][]) {
      add('thigh', ang(sub(sa[1], sa[0]), sub(sb[1], sb[0])));
      add('shin', ang(sub(sa[2], sa[1]), sub(sb[2], sb[1])));
      add('uarm', ang(sub(sa[4], sa[3]), sub(sb[4], sb[3])));
      add('farm', ang(sub(sa[5], sa[4]), sub(sb[5], sb[4])));
      add('wrist', len(sub(sub(sb[5], sb[3]), sub(sa[5], sa[3]).map((x) => x * k) as V)));
      add('ankle', len(sub(sb[2], sa[2].map((x) => x * k) as V)));
    }
    add('trunk', ang(sub(a.neck, mid(a.hipL, a.hipR)), sub(b.neck, mid(b.hipL, b.hipR))));
    add('hipc', len(sub(mid(b.hipL, b.hipR), mid(a.hipL, a.hipR).map((x) => x * k) as V)));
  }
  const ms = (n: string, d = 1): string => { const a = acc[n]!; return `${(a.reduce((x, y) => x + y, 0) / a.length).toFixed(d)} / ${Math.max(...a).toFixed(d)}`; };
  fid.push(`| ${name} (shift ${best}) | ${ms('thigh')} | ${ms('shin')} | ${ms('trunk')} | ${ms('uarm')} | ${ms('farm')} | ${ms('wrist', 3)} | ${ms('hipc', 3)} | ${ms('ankle', 3)} |`);
}
console.log('\nRetarget fidelity (mean / max over the cycle; directions in degrees, positions in metres; source scaled by k):');
console.log(fid.join('\n'));

for (const v of speeds) {
  const g = createClipGait(rig), s = createGaitSample(rig);
  g.setCommand(v, 0); g.reset(0, v);
  const dt = 1 / DENSE;
  let t = 0;
  for (let i = 0; i < 4 * DENSE; i++) { t += dt; g.sample(t, s); }
  // capture from the next phase wrap (left touchdown) for one cycle
  let prev = s.phase;
  for (let i = 0; i < 4 * DENSE; i++) { t += dt; g.sample(t, s); if (s.phase < prev) break; prev = s.phase; }
  const f = g.info[6]!;
  const dense: Lm[] = [], phases: number[] = [], cl: number[][] = [];
  const n = Math.round(DENSE / f);
  for (let i = 0; i < n; i++) {
    forwardKinematics(rig, s.pose, s.pelvisPosition!, s.pelvisRotation, st, 7);
    const l = ragdomLm(rig, st); l.flagL = s.contact[0]; l.flagR = s.contact[1];
    dense.push(l); phases.push(s.phase); cl.push([...g.clamp]);
    t += dt; g.sample(t, s);
  }
  const frames = Array.from({ length: NF }, (_, k) => dense[Math.round((k / NF) * n) % n]!);
  rows.push({ label: `(c) clip gait @ ${v.toFixed(1)} m/s (blend ${g.info[4]!.toFixed(2)}, f ${f.toFixed(2)} Hz)`, kind: 'gait', v, f, frames, dense, dt, clamp: cl });
}

// ---- SVG ----
const SC = Number(values.scale), CW = Math.round(1.32 * SC), CH = Math.round(2.08 * SC);
const col = ['#333', '#1f6fd1', '#d1361f'];
function fig(l: Lm, view: 'side' | 'front', ox: number, oy: number): string {
  const X = (p: V): number => ox + CW / 2 + SC * (view === 'side' ? p[2] : p[0]);
  const Y = (p: V): number => oy + CH - 12 - SC * p[1];
  let s = `<line x1="${ox + 4}" y1="${oy + CH - 12}" x2="${ox + CW - 4}" y2="${oy + CH - 12}" stroke="#aaa"/>`;
  const segs = [...l.seg].sort((a, b) => (view === 'side' ? (a[2] === 2 ? -1 : 1) - (b[2] === 2 ? -1 : 1) : 0));
  for (const [a, b, k] of segs) s += `<line x1="${X(a).toFixed(1)}" y1="${Y(a).toFixed(1)}" x2="${X(b).toFixed(1)}" y2="${Y(b).toFixed(1)}" stroke="${col[k]}" stroke-width="${k === 2 && view === 'side' ? 2 : 2.5}" stroke-linecap="round" opacity="${k === 2 && view === 'side' ? 0.6 : 1}"/>`;
  s += `<circle cx="${X(l.head).toFixed(1)}" cy="${Y(l.head).toFixed(1)}" r="${(0.1 * SC).toFixed(1)}" fill="none" stroke="#333" stroke-width="2"/>`;
  if (l.flagL !== undefined) {
    s += `<text x="${ox + 6}" y="${oy + 14}" font-size="10" fill="${col[1]}">${l.flagL ? 'L' : ''}</text><text x="${ox + 18}" y="${oy + 14}" font-size="10" fill="${col[2]}">${l.flagR ? 'R' : ''}</text>`;
  }
  return s;
}
const fmt = (x: number, d = 2): string => (Number.isFinite(x) ? x.toFixed(d) : '-');
type Mx = Record<string, number> & { cadence: number; stride: number; duty: number; flight: number; bounce: number; lean: number; armSwing: number; kneeSwing: number };
const M = rows.map((r) => metrics(r) as Mx);
let html = `<!doctype html><meta charset="utf-8"><title>ragdom gait strips ${values.out}</title><style>body{font:12px sans-serif;margin:10px} h3{margin:14px 0 2px} table{border-collapse:collapse} td,th{border:1px solid #ccc;padding:2px 5px;text-align:right}</style>`;
html += `<h2>${values.out}: one cycle per row (8 frames from left touchdown for (b)/(c); source frame 0 for (a)). Blue = left, red = right; L/R = contact flags. Side: forward to the right. Front: viewer faces the character (its left on the right).</h2>`;
rows.forEach((r, i) => {
  const m = M[i]!;
  if (values.gaitOnly && r.kind !== 'gait') return;
  html += `<h3>${r.label}</h3><div>cadence ${fmt(m.cadence)} steps/s, stride ${fmt(m.stride)} m, duty ${fmt(m.duty)}, flight ${fmt(m.flight)}, bounce ${fmt(m.bounce * 100, 1)} cm, lean ${fmt(m.lean, 1)} deg, arm swing ${fmt(m.armSwing, 0)} deg, knee swing ${fmt(m.kneeSwing, 0)} deg</div>`;
  for (const view of ['side', 'front'] as const) {
    html += `<svg width="${NF * CW}" height="${CH}" style="border:1px solid #eee;margin-right:6px">`;
    r.frames.forEach((l, k) => { html += fig(l, view, k * CW, 0); });
    html += '</svg>';
  }
});
const cols = ['v', 'cadence', 'stride', 'duty', 'flight', 'bounce', 'hipH', 'lean', 'leanRange', 'armSwing', 'elbow', 'wristX', 'kneeSwing', 'kneeStance', 'hipFlex', 'hipExt', 'thighFwd', 'thighBack', 'slip', 'pen', 'clamp_hip_max', 'clamp_hip_mean', 'clamp_knee_max', 'clamp_ankle_max', 'clamp_ankle_mean', 'clamp_other_max'];
const md = [`| row | ${cols.join(' | ')} |`, `|---|${cols.map(() => '---').join('|')}|`, ...M.map((m, i) => `| ${rows[i]!.label} | ${cols.map((c) => fmt((m as Record<string, number>)[c] ?? Number.NaN, c === 'slip' || c === 'pen' || c === 'bounce' ? 3 : c.startsWith('clamp') || c === 'lean' ? 1 : 2)).join(' | ')} |`)];
html += `<h3>Numbers</h3><table>${md.filter((_, i) => i !== 1).map((l, i) => `<tr>${l.split('|').slice(1, -1).map((c) => (i ? `<td>${c}</td>` : `<th>${c}</th>`)).join('')}</tr>`).join('')}</table>`;
writeFileSync(`${out}.html`, html);
writeFileSync(`${out}.md`, md.join('\n') + '\n');
writeFileSync(`${out}.json`, JSON.stringify(M, null, 1));
console.log(md.join('\n'));
console.log(`wrote ${out}.html`);
