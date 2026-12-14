/**
 * Per-step probe for the phase 3 (falls) suite: the contact loads, head kinematics and elbow angles the judge needs and the
 * standard recording does not carry. Reads the sensor frame only (partForce, partImpactSpeed, partContact, states) plus
 * `diagnostics().maxPenetration`. Call it AFTER `world.step()` (runner `onAfterStep`), like the phase 2 probe.
 *
 * Tracks (character 0):
 *  - headSpeed     : head COM speed (m/s)
 *  - headImpact    : sensor contact approach speed of the head this step (m/s; 0 without contact)
 *  - headForce     : normal contact force on the head (N)
 *  - trunkForce    : max over spine_lower / spine_upper (N); trunkImpact: their max approach speed (m/s)
 *  - handForce     : max over hands and forearms (N)
 *  - kneeForce     : max over shins and thighs (N)  (knee / thigh landings)
 *  - pelvisForce   : pelvis (N)
 *  - elbowL/R      : elbow flexion (deg) from the upper-arm / forearm orientations (both rest-aligned, so the relative angle)
 *  - restTime      : the sensor's continuous near-rest time (s)
 *  - penetration   : deepest penetration of any part into the world (m)
 */
import type { ScenarioContext } from '../../types.js';

const STRIDE = 13;
const DEG = 180 / Math.PI;

interface Idx { head: number; spL: number; spU: number; spX: number; spY: number; pel: number; hands: number[]; knees: number[]; uaL: number; faL: number; uaR: number; faR: number }
const cache = new WeakMap<object, Idx>();

function indices(ctx: ScenarioContext): Idx {
  const rig = ctx.character.rig;
  let v = cache.get(rig);
  if (!v) {
    const p = (n: string): number => rig.partNames.indexOf(n);
    v = {
      head: rig.head, spL: p('spine_lower'), spU: p('spine_upper'), spX: p('spine_lumbar'), spY: p('spine_thoracic'), pel: rig.pelvis,
      hands: [p('hand_l'), p('hand_r'), p('forearm_l'), p('forearm_r')].filter((i) => i >= 0),
      knees: [p('shin_l'), p('shin_r'), p('thigh_l'), p('thigh_r')].filter((i) => i >= 0),
      uaL: p('upperarm_l'), faL: p('forearm_l'), uaR: p('upperarm_r'), faR: p('forearm_r'),
    };
    cache.set(rig, v);
  }
  return v;
}

/** Relative rotation angle (deg) between two parts' world orientations (rest orientations equal). */
export function relAngleDeg(st: ArrayLike<number>, a: number, b: number): number {
  if (a < 0 || b < 0) return Number.NaN;
  const oa = a * STRIDE + 3, ob = b * STRIDE + 3;
  const dot = st[oa]! * st[ob]! + st[oa + 1]! * st[ob + 1]! + st[oa + 2]! * st[ob + 2]! + st[oa + 3]! * st[ob + 3]!;
  const c = Math.min(1, Math.abs(dot));
  return 2 * Math.acos(c) * DEG;
}

export function phase3Probe(ctx: ScenarioContext): void {
  const s = ctx.character.sensors;
  const I = indices(ctx);
  const st = s.states;
  const f = s.partForce;
  const F = (i: number): number => (f && i >= 0 ? f[i]! : 0);
  const h = I.head * STRIDE;
  ctx.track('headSpeed', Math.hypot(st[h + 7]!, st[h + 8]!, st[h + 9]!));
  ctx.track('headImpact', s.partImpactSpeed[I.head]!);
  ctx.track('headForce', s.partContact[I.head] === 1 ? Math.max(F(I.head), 1e-3) : 0);
  if (I.spX < 0) {
    ctx.track('trunkForce', Math.max(s.partContact[I.spL] === 1 ? Math.max(F(I.spL), 1e-3) : 0, s.partContact[I.spU] === 1 ? Math.max(F(I.spU), 1e-3) : 0));
    ctx.track('trunkImpact', Math.max(s.partImpactSpeed[I.spL]!, s.partImpactSpeed[I.spU]!));
  } else {
    // spine4 variant: the four trunk bodies
    const tf = (i: number): number => (s.partContact[i] === 1 ? Math.max(F(i), 1e-3) : 0);
    ctx.track('trunkForce', Math.max(tf(I.spL), tf(I.spU), tf(I.spX), tf(I.spY)));
    ctx.track('trunkImpact', Math.max(s.partImpactSpeed[I.spL]!, s.partImpactSpeed[I.spU]!, s.partImpactSpeed[I.spX]!, s.partImpactSpeed[I.spY]!));
  }
  const hL = Math.max(F(I.hands[0]!), F(I.hands[2]!)), hR = Math.max(F(I.hands[1]!), F(I.hands[3]!));
  let knee = 0;
  for (const i of I.knees) knee = Math.max(knee, F(i));
  ctx.track('handForce', Math.max(hL, hR));
  ctx.track('handForceL', hL);
  ctx.track('handForceR', hR);
  ctx.track('kneeForce', knee);
  ctx.track('pelvisForce', F(I.pel));
  ctx.track('elbowL', relAngleDeg(st, I.uaL, I.faL));
  ctx.track('elbowR', relAngleDeg(st, I.uaR, I.faR));
  ctx.track('restTime', s.restTime);
  ctx.track('penetration', ctx.character.diagnostics().maxPenetration);
}
