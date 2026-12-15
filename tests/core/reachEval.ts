/**
 * Analytic evaluation of the reachability spec (tests/core/reachSpec.ts) against a
 * rig's limit model (src/rig/limits.ts, the model the Jolt constraints enforce).
 */
import { DEG } from '../../src/core/math.js';
import { createLimitFrames, limitViolationDelta, type JointLimitFrame } from '../../src/rig/limits.js';
import type { RigInfo } from '../../src/rig/types.js';
import { anatDelta, CHAIN_BOUNDS, inRestFrame, isHingeClass, isMidline, MUST_NOT_REACH, MUST_REACH, sideName, type AnatClass, type ReachCase } from './reachSpec.js';

export interface CaseResult {
  readonly name: string;
  readonly side: number;
  /** Max over the case's joints of the limit violation (deg). */
  readonly violation: number;
  readonly worst: string;
}

export function evalCase(rig: RigInfo, frames: readonly JointLimitFrame[], c: ReachCase, side: number): CaseResult {
  let v = 0;
  let worst = '';
  for (const j of c.joints) {
    const name = sideName(j.joint, side, isMidline(j.cls));
    const ji = rig.jointIndex(name);
    if (ji < 0) throw new Error(`reach spec: no joint ${name}`);
    const x = limitViolationDelta(frames[ji]!, inRestFrame(rig, ji, j.cls, j.delta(side))) / DEG;
    if (x > v) {
      v = x;
      worst = name;
    }
  }
  return { name: c.name, side, violation: v, worst };
}

const sidesOf = (c: ReachCase): number[] => (c.joints.every((j) => isMidline(j.cls)) ? [1] : [1, -1]);

export function evalMustReach(rig: RigInfo): CaseResult[] {
  const frames = createLimitFrames(rig);
  return MUST_REACH.flatMap((c) => sidesOf(c).map((s) => evalCase(rig, frames, c, s)));
}
export function evalMustNotReach(rig: RigInfo): (CaseResult & { margin: number })[] {
  const frames = createLimitFrames(rig);
  return MUST_NOT_REACH.flatMap((c) => sidesOf(c).map((s) => ({ ...evalCase(rig, frames, c, s), margin: c.margin })));
}

/** Largest angle (deg) reachable along one anatomical DOF from rest (others 0), scanning outward. */
export function pureReach(rig: RigInfo, frames: readonly JointLimitFrame[], base: string, cls: AnatClass, side: number, dof: number, sign: number, extra?: readonly number[]): number {
  const ji = rig.jointIndex(sideName(base, side, isMidline(cls)));
  const f = frames[ji]!;
  const a = [0, 0, 0];
  let last = 0;
  for (let x = 0; x <= 200; x += 0.25) {
    a[0] = extra?.[0] ?? 0; a[1] = extra?.[1] ?? 0; a[2] = extra?.[2] ?? 0;
    a[dof] = sign * x;
    if (limitViolationDelta(f, inRestFrame(rig, ji, cls, anatDelta(cls, side, a))) > 1e-7) return last;
    last = x;
  }
  return last;
}

export function evalChainBounds(rig: RigInfo): { name: string; reach: number; bound: number; margin: number }[] {
  const frames = createLimitFrames(rig);
  return CHAIN_BOUNDS.map((b) => ({
    name: b.name,
    reach: b.joints.reduce((s, j) => s + pureReach(rig, frames, j, b.cls, 1, b.dof, b.sign), 0),
    bound: b.bound,
    margin: b.margin,
  }));
}

/** Pure anatomical ranges per joint class (left side), "−a..+b" in deg. */
export function reachTable(rig: RigInfo): { joint: string; dof: string; range: [number, number] }[] {
  const frames = createLimitFrames(rig);
  const rows: { joint: string; dof: string; range: [number, number] }[] = [];
  const dofs: Record<AnatClass, string[]> = {
    hip: ['flexion', 'abduction', 'rotation'], knee: ['flexion'], ankle: ['dorsiflexion', 'inversion', 'rotation'],
    shoulder: ['flexion', 'abduction', 'rotation'], elbow: ['flexion'], wrist: ['flexion', 'radialDeviation', 'pronation'],
    clavicle: ['elevation', 'protraction', 'rotation'], spine: ['flexion', 'lateralBend', 'rotation'],
  };
  const joints: [string, AnatClass][] = [['hip', 'hip'], ['knee', 'knee'], ['ankle', 'ankle'], ['shoulder', 'shoulder'], ['elbow', 'elbow'], ['wrist', 'wrist'], ['clavicle', 'clavicle'], ['lumbar', 'spine'], ['thoracic', 'spine'], ['neck', 'spine'], ['head', 'spine']];
  for (const [j, cls] of joints) {
    const n = isHingeClass(cls) ? 1 : 3;
    for (let d = 0; d < n; d++) {
      rows.push({ joint: j, dof: dofs[cls][d]!, range: [-pureReach(rig, frames, j, cls, 1, d, -1), pureReach(rig, frames, j, cls, 1, d, 1)] });
    }
  }
  return rows;
}
