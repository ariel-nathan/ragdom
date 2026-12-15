/**
 * Offline clip bake: Quaternius Universal Animation Library (Standard, CC0) -> ragdom clip pack.
 *
 *   npx tsx scripts/anim-bake.ts <path/to/UAL1_Standard_RM.glb> [--inplace <UAL1_Standard.glb>] [--out <file.ts>] [--check]
 *
 * Reads the root-motion GLB (and, when present, the in-place GLB next to it for a root-speed cross-check), samples the
 * clips below at 60 Hz, retargets them to the 19-part rig's joints (the 21-part rig takes the same data: leaders) and
 * writes src/behaviours/library/locomotion/animated/clips/ual1.ts (a generated module; the raw GLB is not committed).
 * --check: bake and compare with the committed file instead of writing (exit 1 when different).
 *
 * Retarget (see docs/CLIPS-NOTES.md for the evidence of every convention):
 *  - Source frame: glTF, metres, Y up after the skeleton's root node (-90 deg about X), character faces +Z, left = +X: the
 *    same axes as ragdom, so no axis change is applied (verified from the data in the bake log: toes +Z of the ankles,
 *    *_l bones at +X, root motion along +Z).
 *  - Heading frame per frame: the source root bone's ground position and yaw (root motion).
 *  - Rotations: per mapped source bone b a world "rest match" S_b = A_b · Qrest_b. A_b is the shortest rotation that turns
 *    the source rest bone direction (joint -> child joint) onto the ragdom rest segment direction for the arms (source
 *    T-pose -> ragdom arms hanging, palms in); identity for the trunk, neck, head, clavicles and feet, whose rest poses
 *    are both neutral standing (the computed direction mismatches are printed: they are anatomy, spinal curvature and
 *    ankle height, not posture). The ragdom part's world rotation is Delta_b · R0_part with Delta_b = Q_b(t) · S_b^-1, and
 *    a joint delta is D_j = Delta_parent^-1 · Delta_child (pose convention, rig/types.ts).
 *  - Spine: ragdom spine_lower <- slerp(Delta spine_01, Delta spine_02, 1/2), spine_upper <- spine_03, neck <- neck_01,
 *    head <- Head. Written as the 19-part joints lumbar / thoracic = the 21-part rig's leaders.
 *  - Legs: by IK (ik/leg.ts) to the source sole point (ankle + foot rotation · (0, -ankle height, 0.07)) scaled by the
 *    leg-length ratio k = ragdom leg / source leg about the ground point under the root, foot rotation from the source.
 *    Root motion, pelvis position and soles are all scaled by k. Toes, fingers, ball / leaf bones are dropped.
 *  - Contacts from the retargeted lowest sole corner: height and speed with hysteresis; loop clips are rotated so frame 0
 *    is a left touchdown. Foot lock: a planted foot's contact edge (heel / centre / toe) is held in the world, the leg
 *    re-solved; the shift fades out over the swing.
 *  - Every non-leg joint is clamped into the ragdom limits (pose.ts); legs by the IK's clamp. The amount is reported.
 */
import { readFileSync, writeFileSync, existsSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { readGltf, sampleChannel, type GltfDoc } from './anim-glb.js';
// the clips are stored in the two-segment trunk convention (lumbar, thoracic; the split spine's leaders read them), so the
// bake runs on the two-segment base the stock body is split from
import { HUMANOID_BASE } from '../src/rig/humanoidBase.js';
import { createRigInfo } from '../src/rig/rigInfo.js';
import type { RigInfo } from '../src/rig/types.js';
import { createLegIk } from '../src/behaviours/ik/leg.js';
import { clampJointToLimits } from '../src/behaviours/pose.js';
import { forwardKinematics } from '../src/behaviours/kinematics.js';
import { encodeClipPack, decodeClipPack, ClipSampler, createClipFrame, type ClipData, type ClipPackData } from '../src/behaviours/library/locomotion/animated/clip.js';

type Q = [number, number, number, number];
type V = [number, number, number];
const qmul = (a: readonly number[], b: readonly number[]): Q => [
  a[3]! * b[0]! + a[0]! * b[3]! + a[1]! * b[2]! - a[2]! * b[1]!, a[3]! * b[1]! - a[0]! * b[2]! + a[1]! * b[3]! + a[2]! * b[0]!,
  a[3]! * b[2]! + a[0]! * b[1]! - a[1]! * b[0]! + a[2]! * b[3]!, a[3]! * b[3]! - a[0]! * b[0]! - a[1]! * b[1]! - a[2]! * b[2]!];
const qinv = (q: readonly number[]): Q => [-q[0]!, -q[1]!, -q[2]!, q[3]!];
const qrot = (q: readonly number[], v: readonly number[]): V => {
  const [x, y, z, w] = q as Q;
  const tx = 2 * (y * v[2]! - z * v[1]!), ty = 2 * (z * v[0]! - x * v[2]!), tz = 2 * (x * v[1]! - y * v[0]!);
  return [v[0]! + w * tx + y * tz - z * ty, v[1]! + w * ty + z * tx - x * tz, v[2]! + w * tz + x * ty - y * tx];
};
const qnorm = (q: readonly number[]): Q => { const l = Math.hypot(...q); const s = q[3]! < 0 ? -1 / l : 1 / l; return [q[0]! * s, q[1]! * s, q[2]! * s, q[3]! * s]; };
const qyaw = (a: number): Q => [0, Math.sin(a / 2), 0, Math.cos(a / 2)];
const qslerp = (a: readonly number[], b: readonly number[], t: number): Q => {
  let d = a[0]! * b[0]! + a[1]! * b[1]! + a[2]! * b[2]! + a[3]! * b[3]!;
  const bb = d < 0 ? b.map((x) => -x) : [...b];
  d = Math.abs(d);
  if (d > 0.9995) return qnorm(a.map((x, i) => x + t * (bb[i]! - x)));
  const th = Math.acos(d), s = Math.sin(th);
  return qnorm(a.map((x, i) => (Math.sin((1 - t) * th) * x + Math.sin(t * th) * bb[i]!) / s));
};
/** Shortest rotation taking unit-ish vector a onto b. */
const qbetween = (a: V, b: V): Q => {
  const la = Math.hypot(...a), lb = Math.hypot(...b);
  const ax = a.map((x) => x / la) as V, bx = b.map((x) => x / lb) as V;
  const c: V = [ax[1] * bx[2] - ax[2] * bx[1], ax[2] * bx[0] - ax[0] * bx[2], ax[0] * bx[1] - ax[1] * bx[0]];
  const d = ax[0] * bx[0] + ax[1] * bx[1] + ax[2] * bx[2];
  return qnorm([c[0], c[1], c[2], 1 + d]);
};
const qangle = (q: readonly number[]): number => 2 * Math.acos(Math.min(1, Math.abs(q[3]!))) * 180 / Math.PI;
const yawOfQ = (q: readonly number[]): number => { const f = qrot(q, [0, 0, 1]); return Math.atan2(f[0], f[2]); };
const sub = (a: readonly number[], b: readonly number[]): V => [a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!];
const wrap = (a: number): number => a - 2 * Math.PI * Math.round(a / (2 * Math.PI));

/** Clips baked by default: [source name, loop]. */
export const UAL1_CLIPS: readonly (readonly [string, boolean])[] = [
  ['Idle_Loop', true], ['Walk_Loop', true], ['Jog_Fwd_Loop', true], ['Sprint_Loop', true], ['Crouch_Idle_Loop', true], ['Crouch_Fwd_Loop', true],
];
const FPS = 60;
/** Contact hysteresis on the retargeted lowest sole corner: height (m) and horizontal speed (m/s); gap / blip frames. */
const CONTACT_ON_H = 0.03, CONTACT_ON_V = 1.2, CONTACT_OFF_H = 0.05, CONTACT_OFF_V = 2.0, GAP_FILL = 5, BLIP_DROP = 2;

export class SourceSkeleton {
  readonly idx = new Map<string, number>();
  constructor(readonly doc: GltfDoc) { doc.nodes.forEach((n, i) => this.idx.set(n.name, i)); }
  bone(name: string): number { const i = this.idx.get(name); if (i === undefined) throw new Error(`source bone ${name} missing`); return i; }
  /** World positions / rotations of every node at time t of animation `anim` (null = rest). */
  pose(anim: string | null, t: number): { P: V[]; R: Q[] } {
    const d = this.doc, N = d.nodes.length;
    const T = d.nodes.map((n) => [...n.t] as V), R = d.nodes.map((n) => [...n.r] as Q);
    const tmp = new Float64Array(4);
    if (anim !== null) {
      const a = d.animations.find((x) => x.name === anim);
      if (!a) throw new Error(`animation ${anim} missing`);
      for (const ch of a.channels) {
        sampleChannel(ch, t, tmp, 0);
        if (ch.path === 'translation') T[ch.node] = [tmp[0]!, tmp[1]!, tmp[2]!];
        else if (ch.path === 'rotation') R[ch.node] = [tmp[0]!, tmp[1]!, tmp[2]!, tmp[3]!];
        else if (ch.path === 'scale' && (Math.abs(tmp[0]! - 1) > 1e-3 || Math.abs(tmp[1]! - 1) > 1e-3 || Math.abs(tmp[2]! - 1) > 1e-3)) throw new Error(`${anim}: non-unit scale on ${d.nodes[ch.node]!.name}`);
      }
    }
    const P: V[] = new Array(N), W: Q[] = new Array(N);
    const go = (i: number): void => {
      if (W[i]) return;
      const p = d.nodes[i]!.parent;
      if (p < 0) { P[i] = T[i]!; W[i] = qnorm(R[i]!); return; }
      go(p);
      W[i] = qnorm(qmul(W[p]!, R[i]!));
      const v = qrot(W[p]!, T[i]!);
      P[i] = [P[p]![0] + v[0], P[p]![1] + v[1], P[p]![2] + v[2]];
    };
    for (let i = 0; i < N; i++) go(i);
    return { P, R: W };
  }
}

export interface BakeReport {
  readonly axes: Record<string, unknown>;
  readonly restOffsets: Record<string, { readonly dirMismatchDeg: number; readonly applied: boolean }>;
  readonly legRatio: number;
  readonly clips: Record<string, {
    frames: number; duration: number; speed: number; srcRootSpeed: number; inplaceStanceSpeed: number;
    duty: [number, number]; events?: ClipData['events'];
    clampDeg: Record<string, { max: number; mean: number; fracOver1: number }>;
    slipBefore: { mean: number; max: number }; slipAfter: { mean: number; max: number };
    stanceHeightMax: number;
  }>;
}

/** Bake the pack (deterministic: same input bytes -> same output). */
export function bakeUal1(rmPath: string, inplacePath?: string): { pack: ClipPackData; report: BakeReport } {
  const rig = createRigInfo(HUMANOID_BASE);
  const src = new SourceSkeleton(readGltf(rmPath));
  const inplace = inplacePath && existsSync(inplacePath) ? new SourceSkeleton(readGltf(inplacePath)) : null;
  const rest = src.pose(null, 0);
  const B = (n: string): number => src.bone(n);
  // ---- axes, from the data ----
  const ankL = rest.P[B('foot_l')]!, toeL = rest.P[B('ball_leaf_l')]!, thL = rest.P[B('thigh_l')]!, thR = rest.P[B('thigh_r')]!;
  const axes = {
    toeMinusAnkle: sub(toeL, ankL).map((x) => +x.toFixed(3)),
    thighL_x: +thL[0].toFixed(3), thighR_x: +thR[0].toFixed(3),
    head_y: +rest.P[B('Head')]![1].toFixed(3),
    restArmDirL: sub(rest.P[B('lowerarm_l')]!, rest.P[B('upperarm_l')]!).map((x) => +x.toFixed(3)),
  };
  if (!(axes.toeMinusAnkle[2]! > 0.1 && axes.thighL_x > 0.05 && axes.thighR_x < -0.05 && axes.head_y > 1.3)) throw new Error(`unexpected source axes ${JSON.stringify(axes)}`);
  // ---- ragdom rest geometry ----
  const jAnchor = (name: string): V => { const p = rig.def.parts[rig.jointChild[rig.jointIndex(name)]!]!; return [...p.joint!.anchor] as V; };
  const restPos = (part: string): V => { const i = rig.partIndex(part); return [rig.partRestPosition[3 * i]!, rig.partRestPosition[3 * i + 1]!, rig.partRestPosition[3 * i + 2]!]; };
  const hipMid0: V = [0, 0.5 * (jAnchor('hip_l')[1] + jAnchor('hip_r')[1]), 0];
  const pelvisFromHip = sub(restPos('pelvis'), hipMid0);
  const fs = rig.def.parts[rig.footL]!.shape;
  if (fs.kind !== 'box') throw new Error('foot must be a box');
  const fhx = fs.halfExtents[0], fhy = fs.halfExtents[1], fhz = fs.halfExtents[2];
  const soleOff0 = sub([restPos('foot_l')[0], restPos('foot_l')[1] - fhy, restPos('foot_l')[2]], jAnchor('ankle_l'));
  const legRagdom = rig.legLength!;
  const legSrc = 0.5 * (thL[1] + thR[1]); // source ground at y = 0
  const k = legRagdom / legSrc;
  const srcAnkleH = rest.P[B('foot_l')]![1];
  const srcSoleOff: V = [0, -srcAnkleH, soleOff0[2]];
  // ---- bone map and rest offsets ----
  interface Map1 { part: string; bones: readonly string[]; child: readonly string[]; ragdomDir: V; apply: boolean }
  const side = (s: 'l' | 'r'): Map1[] => {
    const sh = jAnchor(`shoulder_${s}`), el = jAnchor(`elbow_${s}`), wr = jAnchor(`wrist_${s}`), cl = jAnchor(`clavicle_${s}`);
    const handTip: V = [wr[0], restPos(`hand_${s}`)[1] - (wr[1] - restPos(`hand_${s}`)[1]), wr[2]];
    return [
      { part: `clavicle_${s}`, bones: [`clavicle_${s}`], child: [`upperarm_${s}`], ragdomDir: sub(sh, cl), apply: false },
      { part: `upperarm_${s}`, bones: [`upperarm_${s}`], child: [`lowerarm_${s}`], ragdomDir: sub(el, sh), apply: true },
      { part: `forearm_${s}`, bones: [`lowerarm_${s}`], child: [`hand_${s}`], ragdomDir: sub(wr, el), apply: true },
      { part: `hand_${s}`, bones: [`hand_${s}`], child: [`middle_01_${s}`], ragdomDir: sub(handTip, wr), apply: true },
      { part: `foot_${s}`, bones: [`foot_${s}`], child: [`ball_leaf_${s}`], ragdomDir: [0, -jAnchor(`ankle_${s}`)[1], restPos(`foot_${s}`)[2] + fhz], apply: false },
    ];
  };
  const maps: Map1[] = [
    { part: 'pelvis', bones: ['pelvis'], child: ['spine_01'], ragdomDir: [0, 1, 0], apply: false },
    { part: 'spine_lower', bones: ['spine_01', 'spine_02'], child: ['spine_02', 'spine_03'], ragdomDir: sub(jAnchor('thoracic'), jAnchor('lumbar')), apply: false },
    { part: 'spine_upper', bones: ['spine_03'], child: ['neck_01'], ragdomDir: sub(jAnchor('neck'), jAnchor('thoracic')), apply: false },
    { part: 'neck', bones: ['neck_01'], child: ['Head'], ragdomDir: sub(jAnchor('head'), jAnchor('neck')), apply: false },
    { part: 'head', bones: ['Head'], child: [], ragdomDir: [0, 1, 0], apply: false },
    ...side('l'), ...side('r'),
  ];
  const restOffsets: BakeReport['restOffsets'] = {};
  const S = new Map<string, Q>(); // per source bone: S_b
  for (const m of maps) {
    m.bones.forEach((b, i) => {
      const qr = rest.R[B(b)]!;
      let A: Q = [0, 0, 0, 1];
      let mis = Number.NaN;
      const c = m.child[i];
      if (c) {
        const d = sub(rest.P[B(c)]!, rest.P[B(b)]!);
        const Ab = qbetween(d, m.ragdomDir);
        mis = qangle(Ab);
        if (m.apply) A = Ab;
      }
      restOffsets[b] = { dirMismatchDeg: +mis.toFixed(2), applied: m.apply };
      S.set(b, qnorm(qmul(A, qr)));
    });
  }
  // ---- per clip ----
  const J = rig.jointCount;
  const ikL = createLegIk(rig, 'l'), ikR = createLegIk(rig, 'r');
  const legJ = new Set([ikL.hipJoint, ikL.kneeJoint, ikL.ankleJoint, ikR.hipJoint, ikR.kneeJoint, ikR.ankleJoint]);
  const rootRest = rest.R[B('root')]!;
  const clips: ClipData[] = [];
  const report: BakeReport = { axes, restOffsets, legRatio: +k.toFixed(4), clips: {} };
  for (const [name, loop] of UAL1_CLIPS) {
    const anim = src.doc.animations.find((a) => a.name === name);
    if (!anim) throw new Error(`clip ${name} missing`);
    const dur = anim.duration;
    const N = Math.max(1, Math.round(dur * FPS));
    const dt = dur / N;
    const fps = N / dur;
    const nS = loop ? N + 1 : N;
    // per sample: root (x, z, yaw), Delta per ragdom part (heading frame), pelvis pos, soles, foot rots (heading frame)
    const root: V[] = [], delta: Map<string, Q>[] = [], pel: V[] = [], sole: V[][] = [], footR: Q[][] = [];
    for (let i = 0; i < nS; i++) {
      const t = Math.min(dur, i * dt);
      const { P, R } = src.pose(name, t);
      const rq = R[B('root')]!, rp = P[B('root')]!;
      const yaw = yawOfQ(qmul(rq, qinv(rootRest)));
      root.push([k * rp[0], k * rp[2], yaw]);
      const Hinv = qyaw(-yaw);
      const d = new Map<string, Q>();
      const dOf = (b: string): Q => qnorm(qmul(Hinv, qmul(R[B(b)]!, qinv(S.get(b)!))));
      for (const m of maps) d.set(m.part, m.bones.length === 2 ? qslerp(dOf(m.bones[0]!), dOf(m.bones[1]!), 0.5) : dOf(m.bones[0]!));
      delta.push(d);
      const toH = (p: readonly number[]): V => { const v = qrot(Hinv, [p[0]! - rp[0], p[1]!, p[2]! - rp[2]]); return [k * v[0], k * v[1], k * v[2]]; };
      const hm = toH([(P[B('thigh_l')]![0] + P[B('thigh_r')]![0]) / 2, (P[B('thigh_l')]![1] + P[B('thigh_r')]![1]) / 2, (P[B('thigh_l')]![2] + P[B('thigh_r')]![2]) / 2]);
      const pq = d.get('pelvis')!;
      const po = qrot(pq, pelvisFromHip);
      pel.push([hm[0] + po[0], hm[1] + po[1], hm[2] + po[2]]);
      const ss: V[] = [], fr: Q[] = [];
      for (const s of ['l', 'r'] as const) {
        const fq = d.get(`foot_${s}`)!;
        const ank = P[B(`foot_${s}`)]!;
        const dw = qmul(R[B(`foot_${s}`)]!, qinv(S.get(`foot_${s}`)!));
        const o = qrot(dw, srcSoleOff);
        ss.push(toH([ank[0] + o[0], ank[1] + o[1], ank[2] + o[2]]));
        fr.push(fq);
      }
      sole.push(ss); footR.push(fr);
    }
    // ---- world soles and lowest corners (ragdom scale) ----
    const F = N; // stored frames
    const cornerOf = (i: number, s: number): { y: number; idx: number; p: V[] } => {
      const H = qyaw(root[i]![2]), q = qmul(H, footR[i]![s]!), so = sole[i]![s]!;
      const sw = qrot(H, so);
      const base: V = [root[i]![0] + sw[0], so[1], root[i]![1] + sw[2]];
      const p: V[] = [];
      let y = Infinity, idx = 0;
      for (let c = 0; c < 4; c++) {
        const v = qrot(q, [(c & 1 ? -1 : 1) * fhx, 0, (c & 2 ? -1 : 1) * fhz]);
        const w: V = [base[0] + v[0], base[1] + v[1], base[2] + v[2]];
        p.push(w);
        if (w[1] < y) { y = w[1]; idx = c; }
      }
      return { y, idx, p };
    };
    const contact = new Uint8Array(2 * F);
    for (let s = 0; s < 2; s++) {
      let on = 1;
      for (let pass = 0; pass < (loop ? 2 : 1); pass++) {
        for (let i = 0; i < F; i++) {
          const a = cornerOf(i, s);
          const ip = loop ? (i + F - 1) % F : Math.max(0, i - 1), inx = loop ? i + 1 : Math.min(F - 1, i + 1);
          const pa = cornerOf(ip, s).p[a.idx]!, pb = cornerOf(inx, s).p[a.idx]!;
          // across the loop seam the previous frame's world position is one cycle behind
          const cyc = loop && i === 0 ? sub([root[F]![0], 0, root[F]![1]], [root[0]![0], 0, root[0]![1]]) : [0, 0, 0];
          const v = Math.hypot(pb[0] - (pa[0] - cyc[0]!), pb[2] - (pa[2] - cyc[2]!)) / (((inx - ip + F) % F || 2) * dt);
          if (on && (a.y > CONTACT_OFF_H || v > CONTACT_OFF_V)) on = 0;
          else if (!on && a.y < CONTACT_ON_H && v < CONTACT_ON_V) on = 1;
          contact[2 * i + s] = on;
          if (process.env.BAKE_DEBUG === name && pass === (loop ? 1 : 0)) console.error(name, s, i, a.y.toFixed(3), v.toFixed(2), on, a.idx);
        }
      }
      // clean-up: fill short gaps (a source stance foot that slides for a few frames at the other foot's heel strike),
      // then drop short blips
      const runs = (val: number, maxLen: number): void => {
        const at = (i: number): number => contact[2 * (loop ? ((i % F) + F) % F : i) + s]!;
        const starts: [number, number][] = [];
        for (let i = 0; i < F; i++) {
          if (at(i) !== val || ((loop || i > 0) && at(i - 1) === val)) continue;
          let n = 0;
          while (n < F && (loop || i + n < F) && at(i + n) === val) n++;
          // interior runs only (a one-shot's first / last run stays)
          if (n <= maxLen && n < F && (loop || (i > 0 && i + n < F))) starts.push([i, n]);
        }
        for (const [i, n] of starts) for (let q = 0; q < n; q++) contact[2 * (loop ? (i + q) % F : i + q) + s] = 1 - val;
      };
      runs(0, GAP_FILL);
      runs(1, BLIP_DROP);
    }
    // ---- loop rotation: frame 0 = left touchdown ----
    let shift = 0, events: ClipData['events'] | undefined;
    const isGait = loop && contact.some((c, i) => i % 2 === 0 && c === 0);
    if (isGait) {
      for (let i = 0; i < F; i++) if (contact[2 * i] === 1 && contact[2 * ((i + F - 1) % F)] === 0) { shift = i; break; }
    }
    const rot = (i: number): number => (i + shift) % F;
    // ---- root velocity, yaw rate per stored frame (central differences on the samples) ----
    const rootAt = (i: number): V => {
      // sample index possibly outside [0, N] for loops: shift by whole cycles
      if (!loop) { const c = Math.max(0, Math.min(N - 1, i)); return root[c]!; }
      const cyc = Math.floor(i / N), r = i - cyc * N;
      const dx = root[N]![0] - root[0]![0], dz = root[N]![1] - root[0]![1], dy = wrap(root[N]![2] - root[0]![2]);
      return [root[r]![0] + cyc * dx, root[r]![1] + cyc * dz, root[r]![2] + cyc * dy];
    };
    const vel: V[] = [], yawR: number[] = [];
    for (let i = 0; i < F; i++) {
      const a = rootAt(i - 1), b = rootAt(i + 1), c = rootAt(i);
      const h = loop || (i > 0 && i < F - 1) ? 2 * dt : dt;
      const vx = (b[0] - a[0]) / h, vz = (b[1] - a[1]) / h;
      const v = qrot(qyaw(-c[2]), [vx, 0, vz]);
      vel.push(v); yawR.push(wrap(b[2] - a[2]) / h);
    }
    // ---- foot lock (world), slip before / after ----
    const slipOf = (soles: V[][]): { mean: number; max: number } => {
      let sum = 0, n = 0, mx = 0;
      for (let s = 0; s < 2; s++) {
        for (let i = 0; i < F; i++) {
          if (!contact[2 * i + s] || !contact[2 * ((i + 1) % F) + s]) continue;
          if (!loop && i === F - 1) continue;
          const save = sole[i]![s]!, save2 = sole[(i + 1) % F]![s]!;
          sole[i]![s] = soles[i]![s]!; sole[(i + 1) % F]![s] = soles[(i + 1) % F]![s]!;
          const a = cornerOf(i, s), b = cornerOf((i + 1) % F, s);
          sole[i]![s] = save; sole[(i + 1) % F]![s] = save2;
          const cyc = loop && i === F - 1 ? sub([root[F]![0], 0, root[F]![1]], [root[0]![0], 0, root[0]![1]]) : [0, 0, 0];
          const pa = a.p[a.idx]!, pb = b.p[a.idx]!;
          const v = Math.hypot(pb[0] + cyc[0]! - pa[0], pb[2] + cyc[2]! - pa[2]) / dt;
          sum += v; n++; if (v > mx) mx = v;
        }
      }
      return { mean: n ? sum / n : 0, max: mx };
    };
    const slipBefore = slipOf(sole);
    const locked: V[][] = sole.map((x) => x.map((y) => [...y] as V));
    for (let s = 0; s < 2; s++) {
      // start in swing (or anywhere for an all-contact clip) and run two cycles for loops so the seam is continuous
      let start = 0;
      for (let i = 0; i < F; i++) if (!contact[2 * i + s]) { start = i; break; }
      let ox = 0, oz = 0, edge = 9, ax = 0, az = 0;
      const n = loop ? 2 * F : F;
      for (let q = 0; q < n; q++) {
        const i = loop ? (start + q) % F : q;
        const cyc = loop ? Math.floor((start + q) / F) : 0;
        const cx = cyc * (root[F]?.[0] ?? 0) - cyc * root[0]![0], cz = cyc * (root[F]?.[1] ?? 0) - cyc * root[0]![1];
        if (contact[2 * i + s]) {
          const H = qyaw(root[i]![2]), q4 = qmul(H, footR[i]![s]!);
          const toe = qrot(q4, [0, 0, fhz]);
          const e = toe[1] < -0.003 ? 1 : toe[1] > 0.003 ? -1 : 0;
          const sw = qrot(H, sole[i]![s]!);
          const px = root[i]![0] + cx + sw[0] + ox + e * toe[0], pz = root[i]![1] + cz + sw[2] + oz + e * toe[2];
          if (e === edge) { ox += ax - px; oz += az - pz; } else { edge = e; ax = px; az = pz; }
        } else {
          edge = 9;
          const f = Math.exp(-dt / 0.08);
          ox *= f; oz *= f;
        }
        if (!loop || q >= F) {
          const H = qyaw(root[i]![2]);
          const back = qrot(qinv(H), [ox, 0, oz]);
          locked[i]![s] = [sole[i]![s]![0] + back[0], sole[i]![s]![1], sole[i]![s]![2] + back[2]];
        }
      }
    }
    // ---- ground: a planted foot rests on its lowest sole corner (the source's toe break and sole thickness put ragdom's
    //      rigid foot box up to a few cm into or above the ground), a swinging foot never goes below it ----
    for (let s = 0; s < 2; s++) {
      const corr = new Float64Array(F);
      for (let i = 0; i < F; i++) {
        let low = Infinity;
        for (let c = 0; c < 4; c++) low = Math.min(low, qrot(footR[i]![s]!, [(c & 1 ? -1 : 1) * fhx, 0, (c & 2 ? -1 : 1) * fhz])[1]);
        const h = locked[i]![s]![1] + low;
        corr[i] = contact[2 * i + s] ? -h : Math.max(0, -h);
      }
      for (let i = 0; i < F; i++) {
        // short moving average (5 frames), circular for loops; the stance value is kept exact
        let sum = 0, n = 0;
        for (let q = -2; q <= 2; q++) { const m = loop ? (i + q + F) % F : Math.max(0, Math.min(F - 1, i + q)); sum += corr[m]!; n++; }
        locked[i]![s]![1] += contact[2 * i + s] && contact[2 * ((i + 1) % F) + s] && contact[2 * ((i + F - 1) % F) + s] ? corr[i]! : sum / n;
      }
    }
    // ---- joint deltas, legs by IK, clamp ----
    const poseAll = new Float32Array(F * 4 * J);
    const pose = new Float32Array(4 * J);
    const clamp = new Map<string, number[]>();
    const rec = (n: string, rad: number): void => { if (!clamp.has(n)) clamp.set(n, []); clamp.get(n)!.push((rad * 180) / Math.PI); };
    const partOfJoint = (j: number): string => rig.partNames[rig.jointChild[j]!]!;
    const pelvisPos = new Float32Array(3 * F), pelvisRot = new Float32Array(4 * F);
    const kneeDir = new Float64Array(3);
    // per shoulder joint: the ragdom rest upper-arm and forearm directions and the elbow hinge axis (rest world, read from
    // the rig, so a change of the rig's arm geometry or shoulder width is followed)
    const armOf = new Map<number, { forearm: string; u0: V; e0: V; axis: V }>();
    for (const s of ['l', 'r'] as const) {
      const sh = jAnchor(`shoulder_${s}`), el = jAnchor(`elbow_${s}`), wr = jAnchor(`wrist_${s}`);
      const ej = rig.def.parts[rig.jointChild[rig.jointIndex(`elbow_${s}`)]!]!.joint!;
      if (ej.type !== 'hinge') continue;
      const al = Math.hypot(...ej.axis);
      armOf.set(rig.jointIndex(`shoulder_${s}`), { forearm: `forearm_${s}`, u0: sub(el, sh), e0: sub(wr, el), axis: [ej.axis[0] / al, ej.axis[1] / al, ej.axis[2] / al] });
    }
    for (let f = 0; f < F; f++) {
      const i = rot(f);
      const d = delta[i]!;
      for (let j = 0; j < J; j++) {
        pose[4 * j] = 0; pose[4 * j + 1] = 0; pose[4 * j + 2] = 0; pose[4 * j + 3] = 1;
        if (legJ.has(j)) continue;
        const c = partOfJoint(j), p = rig.partNames[rig.partParent[rig.jointChild[j]!]!]!;
        let dc = d.get(c);
        const dp = d.get(p);
        if (!dc || !dp) continue;
        const arm = armOf.get(j);
        if (arm) {
          // shoulder: twist the upper arm about its own axis so that the elbow hinge axis is normal to the plane of the
          // source upper arm and forearm; the hinge then reproduces the source forearm direction exactly (without this the
          // hinge projection below drops the forearm's swing out of the hinge plane: up to 45 deg in the jog, the hands
          // 10-20 cm off). Weighted out for a nearly straight arm, where that plane is undefined.
          const df = d.get(arm.forearm);
          if (df) {
            const au = qrot(dc, arm.u0), fd = qrot(df, arm.e0);
            const ul = Math.hypot(...au), a: V = [au[0] / ul, au[1] / ul, au[2] / ul];
            const n: V = [a[1] * fd[2] - a[2] * fd[1], a[2] * fd[0] - a[0] * fd[2], a[0] * fd[1] - a[1] * fd[0]];
            const sinT = Math.hypot(...n) / Math.hypot(...fd);
            const h = qrot(dc, arm.axis), hd = h[0] * a[0] + h[1] * a[1] + h[2] * a[2];
            const hp: V = [h[0] - hd * a[0], h[1] - hd * a[1], h[2] - hd * a[2]];
            const wgt = Math.min(1, Math.max(0, (sinT - 0.09) / (0.34 - 0.09)));
            if (wgt > 0) {
              const cx = hp[1] * n[2] - hp[2] * n[1], cy = hp[2] * n[0] - hp[0] * n[2], cz = hp[0] * n[1] - hp[1] * n[0];
              const phi = Math.atan2(cx * a[0] + cy * a[1] + cz * a[2], hp[0] * n[0] + hp[1] * n[1] + hp[2] * n[2]);
              const hw = 0.5 * wgt * phi, sh = Math.sin(hw);
              dc = qnorm(qmul([a[0] * sh, a[1] * sh, a[2] * sh, Math.cos(hw)], dc));
              d.set(c, dc);
              rec(`${rig.jointNames[j]!} twist added`, Math.abs(wgt * phi));
            }
          }
        }
        let q = qnorm(qmul(qinv(dp), dc));
        const jd = rig.def.parts[rig.jointChild[j]!]!.joint!;
        if (jd.type === 'hinge') {
          // a hinge takes only the rotation about its axis; the rest (forearm pronation / supination in the source) goes to
          // the next joint down (the wrist's twist), through the updated parent rotation below
          const a = jd.axis, al = Math.hypot(a[0], a[1], a[2]);
          const pr = (q[0]! * a[0] + q[1]! * a[1] + q[2]! * a[2]) / al;
          const qa = qnorm([(pr * a[0]) / al, (pr * a[1]) / al, (pr * a[2]) / al, q[3]!]);
          rec(`${rig.jointNames[j]!} off-axis`, (qangle(qmul(qinv(qa), q)) * Math.PI) / 180);
          q = qa;
        }
        for (let c4 = 0; c4 < 4; c4++) pose[4 * j + c4] = q[c4]!;
        rec(rig.jointNames[j]!, clampJointToLimits(rig, pose, j));
        // the clamped rotation is what the body does: children are retargeted relative to it (keeps their world rotation)
        d.set(c, qnorm(qmul(dp, [pose[4 * j]!, pose[4 * j + 1]!, pose[4 * j + 2]!, pose[4 * j + 3]!])));
      }
      const pq = d.get('pelvis')!;
      const pp = pel[i]!;
      for (const [s, ik] of [[0, ikL], [1, ikR]] as const) {
        const fq = footR[i]![s]!;
        const kd = qrot(fq, [0, 0, 1]);
        kneeDir[0] = kd[0]; kneeDir[1] = kd[1]; kneeDir[2] = kd[2];
        const r = ik.solve(pp, 0, pq, 0, locked[i]![s]!, 0, fq, 0, kneeDir, 0, pose, true, 0.999);
        const sfx = s === 0 ? 'l' : 'r';
        rec(`hip_${sfx}`, r.hipCorrection); rec(`knee_${sfx}`, r.kneeCorrection); rec(`ankle_${sfx}`, r.ankleCorrection);
        rec(`reach_${sfx}(mm)`, (r.shortfall * 1000 * Math.PI) / 180);
      }
      poseAll.set(pose, f * 4 * J);
      for (let c = 0; c < 3; c++) pelvisPos[3 * f + c] = pp[c]!;
      for (let c = 0; c < 4; c++) pelvisRot[4 * f + c] = pq[c]!;
    }
    const rootVel = new Float32Array(3 * F), yawRate = new Float32Array(F), cont = new Uint8Array(2 * F);
    let sp = 0;
    for (let f = 0; f < F; f++) {
      const i = rot(f);
      for (let c = 0; c < 3; c++) rootVel[3 * f + c] = vel[i]![c]!;
      yawRate[f] = yawR[i]!;
      cont[2 * f] = contact[2 * i]!; cont[2 * f + 1] = contact[2 * i + 1]!;
      sp += Math.hypot(vel[i]![0], vel[i]![2]);
    }
    if (isGait) {
      const ph = (s: number, want: number): number => { for (let f = 0; f < F; f++) if (cont[2 * f + s] === want && cont[2 * ((f + F - 1) % F) + s] !== want) return f / F; return Number.NaN; };
      events = { lOff: ph(0, 0), rOn: ph(1, 1), rOff: ph(1, 0) };
    }
    const joints = rig.jointNames.slice();
    const clip: ClipData = {
      name, fps, frames: F, loop, joints, pose: poseAll, pelvisPos, pelvisRot, rootVel, yawRate, contact: cont,
      speed: sp / F, ...(events ? { events } : {}),
    };
    clips.push(clip);
    // ---- measured from the stored clip (FK of the final pose): slip after the lock, stance sole height ----
    const fr = createClipFrame(rig), smp = new ClipSampler(rig, clip), st = new Float64Array(7 * rig.partCount);
    const after: V[][] = [];
    let stanceH = 0;
    for (let f = 0; f < F; f++) {
      smp.samplePhase(f / F, fr);
      forwardKinematics(rig, fr.pose, fr.pelvisPos, fr.pelvisRot, st, 7);
      const ss: V[] = [];
      for (const fi of [rig.footL, rig.footR]) {
        const q = [st[7 * fi + 3]!, st[7 * fi + 4]!, st[7 * fi + 5]!, st[7 * fi + 6]!];
        const o = qrot(q, [0, -fhy, 0]);
        ss.push([st[7 * fi]! + o[0], st[7 * fi + 1]! + o[1], st[7 * fi + 2]! + o[2]]);
      }
      after.push(ss);
    }
    // compare in the unrotated indexing used by slipOf / cornerOf
    const afterU: V[][] = new Array(F);
    const footSave = footR.map((x) => x.slice());
    for (let f = 0; f < F; f++) afterU[rot(f)] = after[f]!;
    // the stored foot rotation is what the IK reached: use it for the corners
    for (let f = 0; f < F; f++) {
      smp.samplePhase(f / F, fr);
      forwardKinematics(rig, fr.pose, fr.pelvisPos, fr.pelvisRot, st, 7);
      const i = rot(f);
      footR[i] = [rig.footL, rig.footR].map((fi) => [st[7 * fi + 3]!, st[7 * fi + 4]!, st[7 * fi + 5]!, st[7 * fi + 6]!] as Q);
      for (let s = 0; s < 2; s++) if (cont[2 * f + s]) { const c = (() => { const save = sole[i]![s]!; sole[i]![s] = after[f]![s]!; const r = cornerOf(i, s); sole[i]![s] = save; return r; })(); stanceH = Math.max(stanceH, Math.abs(c.y)); }
    }
    const slipAfter = slipOf(afterU);
    footSave.forEach((x, i) => { footR[i] = x; });
    const cl: Record<string, { max: number; mean: number; fracOver1: number }> = {};
    for (const [n, a] of clamp) {
      const mx = Math.max(...a);
      if (mx < 0.05) continue;
      cl[n] = { max: +mx.toFixed(2), mean: +(a.reduce((x, y) => x + y, 0) / a.length).toFixed(2), fracOver1: +(a.filter((x) => x > 1).length / a.length).toFixed(3) };
    }
    // cross-check: in-place file, stance ball speed (the foot moves back under a fixed root)
    let ipSpeed = Number.NaN;
    if (inplace && isGait) {
      let sum = 0, n = 0;
      for (let f = 0; f < F; f++) {
        const i = rot(f);
        if (!cont[2 * f] || !cont[2 * ((f + 1) % F)]) continue;
        const t0 = i * dt, t1 = Math.min(dur, t0 + dt);
        const a = inplace.pose(name, t0).P[inplace.bone('ball_l')]!, b = inplace.pose(name, t1).P[inplace.bone('ball_l')]!;
        sum += Math.hypot(b[0] - a[0], b[2] - a[2]) / (t1 - t0); n++;
      }
      ipSpeed = n ? (k * sum) / n : Number.NaN;
    }
    const srcRoot = Math.hypot(root[N - 1]![0] - root[0]![0], root[N - 1]![1] - root[0]![1]) / ((N - 1) * dt) / k;
    const duty = [0, 1].map((s) => +(Array.from({ length: F }, (_, f) => cont[2 * f + s]!).reduce((a, b) => a + b, 0) / F).toFixed(3)) as [number, number];
    report.clips[name] = {
      frames: F, duration: +dur.toFixed(4), speed: +clip.speed.toFixed(3), srcRootSpeed: +srcRoot.toFixed(3), inplaceStanceSpeed: +ipSpeed.toFixed(3),
      duty, ...(events ? { events } : {}), clampDeg: cl,
      slipBefore: { mean: +slipBefore.mean.toFixed(4), max: +slipBefore.max.toFixed(3) },
      slipAfter: { mean: +slipAfter.mean.toFixed(4), max: +slipAfter.max.toFixed(3) },
      stanceHeightMax: +stanceH.toFixed(4),
    };
  }
  const pack = encodeClipPack('Quaternius, Universal Animation Library (Standard), CC0 1.0; baked by scripts/anim-bake.ts', clips);
  return { pack, report };
}

export function packModule(pack: ClipPackData): string {
  const lines = [
    '// GENERATED by scripts/anim-bake.ts from Quaternius "Universal Animation Library" (Standard tier, CC0 1.0). Do not edit;',
    '// re-run the bake (see clips/NOTICE.md and docs/CLIPS-NOTES.md).',
    "import type { ClipPackData } from '../clip.js';",
    '',
    'export const UAL1: ClipPackData = {',
    `  version: ${pack.version},`,
    `  source: ${JSON.stringify(pack.source)},`,
    `  joints: ${JSON.stringify(pack.joints)},`,
    '  clips: [',
    ...pack.clips.map((c) => `    { name: ${JSON.stringify(c.name)}, fps: ${c.fps}, frames: ${c.frames}, loop: ${c.loop}, speed: ${c.speed},${c.events ? ` events: ${JSON.stringify(c.events).replace(/"(\w+)":/g, '$1: ')},` : ''}\n      data: '${c.data}' },`),
    '  ],',
    '};',
    '',
  ];
  return lines.join('\n');
}

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
export const PACK_FILE = resolve(root, 'src/behaviours/library/locomotion/animated/clips/ual1.ts');

if (process.argv[1] && resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  const args = process.argv.slice(2);
  const rm = args.find((a, i) => !a.startsWith('--') && (i === 0 || !args[i - 1]!.startsWith('--')));
  if (!rm) { console.error('usage: tsx scripts/anim-bake.ts <UAL1_Standard_RM.glb> [--inplace <UAL1_Standard.glb>] [--out <file.ts>] [--check]'); process.exit(2); }
  const opt = (n: string): string | undefined => { const i = args.indexOf(n); return i >= 0 ? args[i + 1] : undefined; };
  const ip = opt('--inplace') ?? rm.replace(/_RM\.glb$/i, '.glb');
  const out = resolve(opt('--out') ?? PACK_FILE);
  const { pack, report } = bakeUal1(rm, ip !== rm ? ip : undefined);
  const text = packModule(pack);
  console.log(JSON.stringify(report, null, 1));
  // round trip
  const dec = decodeClipPack(pack);
  console.log(`clips: ${[...dec.keys()].join(', ')}; module ${(text.length / 1024).toFixed(1)} kB`);
  if (args.includes('--check')) {
    const old = existsSync(out) ? readFileSync(out, 'utf8') : '';
    if (old !== text) { console.error(`DIFFERENT from ${out}`); process.exit(1); }
    console.log(`identical to ${out}`);
  } else {
    writeFileSync(out, text);
    console.log(`wrote ${out}`);
  }
}
