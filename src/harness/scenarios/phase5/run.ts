/**
 * Phase 5 (get-up) runs. Each run is a real fall followed by the animated get-up (getup/animatedGetUp.ts), no staged
 * poses: the character stands under bodyBalanceB (or walks under the host's AnimatedLocomotion: family 'anim'), falls (a
 * push, a collapse, a knockout, on flat ground or a slope), bodyFall brings it to rest, and an AnimatedGetUp armed by the
 * fall's atRest plays the matching clip. After the hand-over the body must hold HOLD s and survive a light push
 * (LIGHT_PUSH N·s from behind, PUSH_AFTER s after the hand-over): on bodyBalanceB without balanceLost, or in the host's
 * animation without a take-over.
 *
 * Kinds:
 *   getUp      judged on standing up and holding (see above)
 *   refuse     the character must stay down (unconscious all along, dying, bleeding, a disabled leg): never starts
 *   interrupt  a shove (INTERRUPT_PUSH N·s) at a moment of the first get-up: judged on getUpInterrupted (or the early
 *              hand-over to the balancer once standing), no explosion (part speeds) and the fall behaviour taking over; the
 *              run goes on (a second get-up may follow and is reported)
 *   blocked    walls / a low ceiling put around the body when it comes to rest: 'blocked/side' must still stand (another
 *              clip or the mirror image), 'blocked/ceiling' must report getUpBlocked and stay down
 * Measured per run: pose class and clip of the first start, time from rest to start and from start to the hand-over, deepest
 * part SURFACE below the ground (physics and kinematic phases, sampled every step), the player's own figures (blend-in
 * first-step jump and peak part speed, penetration of the targets, planted hand / foot slip), the hand-over continuity (part
 * velocity change over the switch to dynamic), peak joint limit violation, peak part speed after an interrupting shove, an
 * FNV-1a hash of the final body states (determinism).
 */
import { bodyBalanceB } from '../../../behaviours/library/balance2/index.js';
import { startFall } from '../../../behaviours/library/falls/index.js';
import { AnimatedGetUp, type GetUpCondition } from '../../../behaviours/library/getup/animatedGetUp.js';
import { partClearance } from '../../../behaviours/library/getup/geom.js';
import { AnimatedLocomotion } from '../../../behaviours/library/locomotion/animated/animatedLocomotion.js';
import { STATE_STRIDE, type Vec3 } from '../../../core/types.js';
import { applyTrunkImpulse } from '../../../rig/variants.js';
import { createWorld } from '../../../world/index.js';
import { flatTerrain, slopeGround, type Terrain } from '../terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../terrainSpawn.js';
import type { Character, World } from '../../../world/types.js';

export const PHASE5_SEEDS = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10] as const;
export const DURATION = 45;
export const PUSH_TIME = 1;
export const PUSH_IMPULSE = 150;
export const HOLD = 3;
export const PUSH_AFTER = 1.5;
export const LIGHT_PUSH = 30;
export const INTERRUPT_PUSH = 150;
export const WAKE_TIME = 10;
const DEG = Math.PI / 180;

export type Phase5Kind = 'getUp' | 'refuse' | 'interrupt' | 'blocked';

export interface Phase5Scenario {
  readonly name: string;
  readonly family: string;
  readonly kind: Phase5Kind;
  readonly description: string;
  /** Push direction in the character's frame (deg, 0 = forward, 90 = toward its left); undefined = no push. */
  readonly pushDir?: number;
  /** Start bodyFall directly at PUSH_TIME (collapse, knockout). */
  readonly direct?: boolean;
  readonly slope?: number;
  readonly heading?: number;
  /** Unconscious from PUSH_TIME until this time (Infinity = never wakes). */
  readonly wakeAt?: number;
  /** The character's condition for the get-up (after the fall). */
  readonly condition?: GetUpCondition;
  /** Interrupt: shove this many s after getUpStart, or 'standing' = 0.2 s after the clip's standTime. */
  readonly shoveAt?: number | 'standing';
  /** Blocked: what is put around the body at rest. */
  readonly obstacle?: 'side' | 'ceiling';
  /** The character walks under the host's AnimatedLocomotion (the get-up ends in its animation). */
  readonly anim?: boolean;
  /** Expected refusal reason (refuse kind). */
  readonly reason?: string;
  /** Clips forced for the get-up (AnimatedGetUp forceClips: played when they fit the way the body lies). */
  readonly clips?: readonly string[];
}

const DIRS = [0, 45, 90, 135, 180, 225, 270, 315] as const;

export const PHASE5_SCENARIOS: readonly Phase5Scenario[] = [
  ...DIRS.map((d): Phase5Scenario => ({ name: `push150/${d}`, family: 'push150', kind: 'getUp', pushDir: d, description: `150 N·s at the upper spine from ${d} deg, flat ground.` })),
  { name: 'collapse/standing', family: 'collapse', kind: 'getUp', direct: true, description: 'Collapse from quiet standing (bodyFall started directly).' },
  { name: 'slope/down-forward', family: 'slope', kind: 'getUp', slope: 15, heading: Math.PI, pushDir: 0, description: '15 deg slope facing downhill, 150 N·s forward.' },
  { name: 'slope/up-backward', family: 'slope', kind: 'getUp', slope: 15, heading: 0, pushDir: 180, description: '15 deg slope facing uphill, 150 N·s backward.' },
  { name: 'knockout/wake', family: 'knockout', kind: 'getUp', direct: true, wakeAt: WAKE_TIME, description: `Knocked out standing (consciousness 0), wakes at ${WAKE_TIME} s.` },
  { name: 'injured/legL', family: 'injured', kind: 'getUp', pushDir: 0, condition: { capLegL: 0.45 }, description: 'Push forward, left leg at capability 0.45: rises on the right leg, the balancer favours it.' },
  { name: 'injured/armR', family: 'injured', kind: 'getUp', pushDir: 180, condition: { capArmR: 0.3 }, description: 'Push backward, right arm at capability 0.3: guarded, the left arm carries.' },
  { name: 'refuse/unconscious', family: 'refuse', kind: 'refuse', direct: true, wakeAt: Number.POSITIVE_INFINITY, reason: 'unconscious', description: 'Knocked out standing, never wakes: must stay down.' },
  { name: 'refuse/legDisabled', family: 'refuse', kind: 'refuse', pushDir: 0, condition: { capLegL: 0.3 }, reason: 'legDisabled', description: 'Push forward with the left leg at capability 0.3: must stay down.' },
  { name: 'refuse/dying', family: 'refuse', kind: 'refuse', pushDir: 0, condition: { dying: true }, reason: 'dying', description: 'Push forward, dying: must stay down.' },
  { name: 'refuse/bleeding', family: 'refuse', kind: 'refuse', pushDir: 180, condition: { bleeding: true }, reason: 'bleeding', description: 'Push backward, bleeding out: must stay down.' },
  { name: 'interrupt/early', family: 'interrupt', kind: 'interrupt', pushDir: 0, shoveAt: 0.4, description: `Push forward; a ${INTERRUPT_PUSH} N·s shove 0.4 s into the first get-up (blend-in).` },
  { name: 'interrupt/mid', family: 'interrupt', kind: 'interrupt', pushDir: 0, shoveAt: 2, description: `Push forward; a ${INTERRUPT_PUSH} N·s shove 2 s into the first get-up (kneeling).` },
  { name: 'interrupt/late', family: 'interrupt', kind: 'interrupt', pushDir: 180, shoveAt: 'standing', description: `Push backward; a ${INTERRUPT_PUSH} N·s shove 0.2 s after the clip stands (to the balancer).` },
  { name: 'blocked/side', family: 'blocked', kind: 'blocked', pushDir: 180, obstacle: 'side', description: 'Push backward; at rest a wall 8 cm beyond the body on the side the best clip rolls to: the sweep must refuse it and pick another (the mirror image).' },
  { name: 'blocked/ceiling', family: 'blocked', kind: 'blocked', pushDir: 180, obstacle: 'ceiling', description: 'Push backward; a slab 0.75 m above the ground over the resting body: getUpBlocked, stays down.' },
  { name: 'anim/push150/0', family: 'anim', kind: 'getUp', pushDir: 0, anim: true, description: 'Walking under AnimatedLocomotion, 150 N·s forward: take-over, fall, get-up into the animated idle.' },
  { name: 'anim/push150/180', family: 'anim', kind: 'getUp', pushDir: 180, anim: true, description: 'Walking under AnimatedLocomotion, 150 N·s backward.' },
  // the varied clips, forced (each plays when the rest pose is its start class; the table shows which played)
  { name: 'forced/supineSit', family: 'forced', kind: 'getUp', pushDir: 180, clips: ['supineSit'], description: 'Push backward; supineSit forced: sit up, feet in, rock over the feet, stand.' },
  { name: 'forced/supineKnee', family: 'forced', kind: 'getUp', pushDir: 180, clips: ['supineKnee'], description: 'Push backward; supineKnee forced: sit up on one hand, knees drop aside, up over the knee.' },
  { name: 'forced/sideSit/45', family: 'forced', kind: 'getUp', pushDir: 45, clips: ['sideSit'], description: 'Push from 45 deg (often a side rest); sideSit forced: push up on the lower arm to a side sit, up over the knee.' },
  { name: 'forced/sideSit/315', family: 'forced', kind: 'getUp', pushDir: 315, clips: ['sideSit'], description: 'Push from 315 deg (often a side rest); sideSit forced.' },
  { name: 'forced/proneQuick', family: 'forced', kind: 'getUp', pushDir: 0, clips: ['proneQuick'], description: 'Push forward; proneQuick forced: press, pop the feet under, stand.' },
  { name: 'forced/proneSideSit', family: 'forced', kind: 'getUp', pushDir: 0, clips: ['proneSideSit'], description: 'Push forward; proneSideSit forced: press, swing round to a side sit, up over the knee.' },
];

export interface Phase5Analysis {
  readonly fell: boolean;
  readonly startPose: string;
  readonly clip: string;
  /** Rank of the clip played first among the candidates (0 = the best match; > 0 = the better ones were blocked). */
  readonly rank: number;
  readonly attempts: number;
  readonly handovers: number;
  readonly interrupted: number;
  readonly refused: string;
  readonly blocked: number;
  /** Seconds from the fall's atRest to the first getUpStart, and from it to the hand-over (NaN without). */
  readonly restToStart: number;
  readonly timeToStand: number;
  /** Hand-over, then HOLD s stable (light push included). */
  readonly stood: boolean;
  /** Deepest part surface below the ground (m), whole run (physics and kinematic), and during the clip only. */
  readonly penetration: number;
  readonly clipPenetration: number;
  /** Player: blend-in first-step jump (m), peak part speed during the blend and the clip (m/s), guard lift (m). */
  readonly blendJump: number;
  readonly blendSpeed: number;
  readonly playSpeed: number;
  readonly guardLift: number;
  /** Player: largest per-step slip of a planted hand / foot (m). */
  readonly slipHand: number;
  readonly slipFoot: number;
  /** Hand-over: largest part velocity change over the switch (m/s), and the take-over's own pelvis speed (m/s). */
  readonly handoverDv: number;
  readonly limitViolationDeg: number;
  /** Largest joint-limit violation during the fall before the first get-up (information only). */
  readonly fallLimitDeg: number;
  /** Interrupt: peak part speed in the 1 s after the shove (m/s); bodyFall running after it; stood again later. */
  readonly shoveSpeed: number;
  readonly fallRestarted: boolean;
  readonly stoodAgain: boolean;
  readonly hash: string;
  readonly events: readonly string[];
}

function fnv(h: number, x: number): number {
  const b = new Float32Array([x]);
  const u = new Uint8Array(b.buffer);
  for (let i = 0; i < 4; i++) { h ^= u[i]!; h = Math.imul(h, 16777619) >>> 0; }
  return h;
}

function dirVector(degrees: number, heading: number): Vec3 {
  const a = degrees * DEG + heading;
  return [Math.sin(a), 0, Math.cos(a)];
}

/** Run one scenario/seed; returns the analysis. */
export async function runPhase5(s: Phase5Scenario, seed: number): Promise<Phase5Analysis> {
  const world: World = await createWorld({ seed });
  try {
    return runIn(world, s);
  } finally {
    world.dispose();
  }
}

/** Ground plane normal of a terrain at (x, z) (finite differences). */
function normalAt(t: Terrain, x: number, z: number, out: Float64Array): void {
  const e = 0.05, hx = (t.heightAt(x + e, z) - t.heightAt(x - e, z)) / (2 * e), hz = (t.heightAt(x, z + e) - t.heightAt(x, z - e)) / (2 * e);
  const n = Math.hypot(hx, 1, hz);
  out[0] = -hx / n; out[1] = 1 / n; out[2] = -hz / n;
}

function addObstacle(world: World, c: Character, kind: 'side' | 'ceiling', terrain: Terrain, gu: AnimatedGetUp): void {
  const st = c.sensors.states, ps = STATE_STRIDE * c.rig.pelvis;
  const px = st[ps]!, pz = st[ps + 2]!;
  const gy = terrain.heightAt(px, pz);
  if (kind === 'ceiling') {
    world.addStatic({ name: 'ceiling', shape: { kind: 'box', halfExtents: [1.6, 0.05, 1.6] }, position: [px, gy + 0.8, pz] });
    return;
  }
  // pelvis left axis, horizontal; the wall goes on the side the best-ranked clip rolls to (an unmirrored clip rolls over the
  // body's left, its mirror image over the right)
  const qx = st[ps + 3]!, qy = st[ps + 4]!, qz = st[ps + 5]!, qw = st[ps + 6]!;
  let lx = 1 - 2 * (qy * qy + qz * qz), lz = 2 * (qx * qz - qw * qy);
  const n = Math.hypot(lx, lz) || 1; lx /= n; lz /= n;
  const best = gu.selector.rank(st, c.sensors.partForce, gy, gu.library, { disabledLeg: -1, disabledArm: -1 })[0];
  if (best?.source.mirrored) { lx = -lx; lz = -lz; }
  const yaw = Math.atan2(lx, lz); // wall's local +Z along the left axis → its long side along the body
  // its inner face 0.12 m beyond the body's furthest part on that side (it must not touch the resting body)
  let ext = 0;
  for (let p = 0; p < c.rig.partCount; p++) {
    const o = STATE_STRIDE * p;
    ext = Math.max(ext, (st[o]! - px) * lx + (st[o + 2]! - pz) * lz + 0.08);
  }
  const d = ext + 0.08 + 0.1;
  world.addStatic({
    name: 'wall', shape: { kind: 'box', halfExtents: [1.5, 0.5, 0.1] }, position: [px + d * lx, gy + 0.5, pz + d * lz],
    rotation: [0, Math.sin(0.5 * yaw), 0, Math.cos(0.5 * yaw)],
  });
}

function runIn(world: World, s: Phase5Scenario): Phase5Analysis {
  const terrain: Terrain = s.slope ? slopeGround(world, s.slope) : flatTerrain(world);
  const heading = s.heading ?? 0;
  const c = spawnOnTerrain(world, terrain, { heading });
  c.behaviours.start(bodyBalanceB);
  holdSpawnPose(c);
  const rig = c.rig, P = rig.partCount;
  const unconscious = (t: number): boolean => s.wakeAt !== undefined && t >= PUSH_TIME && t < s.wakeAt;
  let simT = 0;
  const anim = s.anim ? new AnimatedLocomotion(world, c) : null;
  const gu = new AnimatedGetUp(world, c, {
    anim: anim ?? undefined,
    condition: () => ({ ...(s.condition ?? {}), consciousness: unconscious(simT) ? 0 : 1 }),
    forceClips: s.clips,
  });
  const N = Math.round(DURATION * 60);
  let quietT = 0;
  let fell = false, startPose = '', clip = '', refused = '', restT = Number.NaN, startT = Number.NaN, handoverT = Number.NaN;
  let stood = false, lost = false, pen = 0, clipPen = 0, lim = 0, fallLim = 0, handoverDv = 0, shoveT = Number.NaN, shoveSpeed = 0;
  let fallRestarted = false, stoodAgain = false, obstaclePlaced = false, secondHandover = Number.NaN;
  let rank = -1, blendJump = 0, blendSpeed = 0, playSpeed = 0, guardLift = 0, slipHand = 0, slipFoot = 0;
  const prevV = new Float64Array(3 * P);
  let dvSteps = 0;
  const nrm = new Float64Array(3);
  const events: string[] = [];
  const log = (t: string): void => { if (events.length < 60) events.push(`${simT.toFixed(2)} ${t}`); };
  for (let i = 0; i < N; i++) {
    simT = i / 60;
    if (i === Math.round(PUSH_TIME * 60)) {
      if (s.direct) {
        fell = true;
        startFall(c, { start: 'direct', ...(s.wakeAt !== undefined ? { consciousness: 0 } : {}) });
      } else if (s.pushDir !== undefined) {
        const d = dirVector(s.pushDir, heading);
        applyTrunkImpulse(c, 'spine_upper', [d[0] * PUSH_IMPULSE, 0, d[2] * PUSH_IMPULSE]);
      }
    }
    if (anim && i === 2) { anim.enable(); anim.setVelocity(Math.sin(heading), Math.cos(heading)); }
    if (s.wakeAt !== undefined && Number.isFinite(s.wakeAt) && i === Math.round(s.wakeAt * 60)) {
      for (const l of c.behaviours.layers) if (l.behaviour === 'bodyFall' && l.status === 'running') l.setParams?.({ consciousness: 1 } as never);
    }
    // the interrupting shove
    if (s.kind === 'interrupt' && Number.isFinite(startT) && Number.isNaN(shoveT)) {
      const at = s.shoveAt === 'standing'
        ? (gu.state === 'playing' && gu.player.standing && gu.player.t >= gu.player.placement.source.standTime + 0.2)
        : simT >= startT + (s.shoveAt ?? 1);
      if (at) {
        shoveT = simT;
        const d = dirVector(0, heading);
        applyTrunkImpulse(c, 'spine_upper', [-d[0] * INTERRUPT_PUSH, 0, -d[2] * INTERRUPT_PUSH]);
        log('shove');
      }
    }
    if (Number.isFinite(handoverT) && Math.abs(simT - (handoverT + PUSH_AFTER)) < 0.5 / 60 && s.kind === 'getUp') {
      const d = dirVector(180, heading);
      applyTrunkImpulse(c, 'spine_upper', [d[0] * LIGHT_PUSH, 0, d[2] * LIGHT_PUSH]);
    }
    world.step();
    if (anim) anim.update();
    const ev = c.behaviours.events;
    for (let k = 0; k < ev.length; k++) {
      const e = ev[k]!;
      // blocked/side places its wall 8 cm beyond the resting body's furthest part on the best clip's side: with the relaxed rest
      // an arm or leg lying out to that side puts the wall beyond the clip's roll (nothing to refuse), so this scenario rests in
      // the template pose it was built on
      if (e.type === 'balanceLost' && !fell && !anim) { fell = true; startFall(c, s.obstacle === 'side' ? { restPose: 'template' } : {}); }
      if (e.type === 'balanceLost' && Number.isFinite(handoverT) && simT < handoverT + HOLD) lost = true;
      // the get-up arms at 'lowered' (trunk down) or atRest, whichever comes first: obstacles go in then
      if ((e.type === 'atRest' || e.type === 'lowered') && e.behaviour === 'bodyFall') {
        log(e.type);
        if (Number.isNaN(restT)) restT = simT;
      }
    }
    // obstacles go in once the lowered body has been quiet for 0.2 s: the pose the get-up will match, before its settle (0.55 s) ends
    if (s.obstacle && !obstaclePlaced && Number.isFinite(restT)) {
      quietT = c.sensors.maxPartSpeed < 0.2 ? quietT + 1 / 60 : 0;
      if (quietT >= 0.2) { addObstacle(world, c, s.obstacle, terrain, gu); obstaclePlaced = true; }
    }
    if (anim) for (const e of anim.events) {
      if (e.type === 'takeover') { if (!fell) { fell = true; anim.setVelocity(0, 0); } log(`takeover:${e.reason}`); }
      if (e.type === 'fallen') { log('fallen'); if (Number.isFinite(handoverT) && simT < handoverT + HOLD) lost = true; }
    }
    gu.update();
    for (const e of gu.events) {
      log(`${e.type}${e.type === 'getUpStart' ? `:${e.pose}/${e.clip}` : e.type === 'getUpRefused' ? `:${e.reason}` : e.type === 'getUpInterrupted' ? `:${e.reason}/${e.stage}` : e.type === 'getUpBlocked' ? `:${e.clip}/${e.part}` : ''}`);
      if (e.type === 'getUpStart' && Number.isNaN(startT)) { startT = simT; startPose = String(e.pose); clip = String(e.clip); rank = Number(e.rank); }
      if (e.type === 'getUpRefused') refused = String(e.reason);
      if (e.type === 'getUpHandover') {
        if (Number.isNaN(handoverT) && s.kind !== 'interrupt') { handoverT = simT; dvSteps = 1; }
        else if (s.kind === 'interrupt' && Number.isFinite(shoveT) && simT > shoveT + 0.05) secondHandover = simT;
        else if (s.kind === 'interrupt' && Number.isNaN(handoverT)) { handoverT = simT; dvSteps = 1; }
      }
    }
    const st = c.sensors.states;
    // hand-over continuity: velocity change over the first dynamic step against the last kinematic one
    if (dvSteps > 0) {
      for (let p = 0; p < P; p++) {
        const o = STATE_STRIDE * p;
        const dv = Math.hypot(st[o + 7]! - prevV[3 * p]!, st[o + 8]! - prevV[3 * p + 1]!, st[o + 9]! - prevV[3 * p + 2]!);
        if (dv > handoverDv) handoverDv = dv;
      }
      dvSteps = dvSteps >= 2 ? 0 : dvSteps + 1;
    }
    for (let p = 0; p < P; p++) { const o = STATE_STRIDE * p; prevV[3 * p] = st[o + 7]!; prevV[3 * p + 1] = st[o + 8]!; prevV[3 * p + 2] = st[o + 9]!; }
    // penetration (part surfaces) every step
    {
      const ps = STATE_STRIDE * rig.pelvis;
      normalAt(terrain, st[ps]!, st[ps + 2]!, nrm);
      let low = 0;
      for (let p = 0; p < P; p++) {
        const o = STATE_STRIDE * p, x = st[o]!, z = st[o + 2]!;
        const cl = partClearance(rig, st, STATE_STRIDE, p, x, terrain.heightAt(x, z), z, nrm[0]!, nrm[1]!, nrm[2]!);
        if (cl < low) low = cl;
      }
      if (-low > pen) pen = -low;
      if (gu.state === 'playing' && gu.player.elapsed > gu.player.params.blendTime && -low > clipPen) clipPen = -low;
    }
    if (Number.isFinite(shoveT) && simT <= shoveT + 1) {
      for (let p = 0; p < P; p++) {
        const o = STATE_STRIDE * p, v = Math.hypot(st[o + 7]!, st[o + 8]!, st[o + 9]!);
        if (v > shoveSpeed) shoveSpeed = v;
      }
    }
    if (Number.isFinite(shoveT) && simT > shoveT && c.behaviours.layers.some((l) => l.behaviour === 'bodyFall' && l.status === 'running')) fallRestarted = true;
    if (i % 6 === 0) {
      // joint limits from the first get-up on (the fall and the rest before it are the fall behaviour's and the
      // ragdoll's, judged in phase 3; their largest violation is kept apart as fallLimitDeg)
      const dg = c.diagnostics();
      if (Number.isFinite(startT)) { if (dg.maxLimitViolationDeg > lim) lim = dg.maxLimitViolationDeg; }
      else if (dg.maxLimitViolationDeg > fallLim) fallLim = dg.maxLimitViolationDeg;
    }
    if (gu.state === 'playing' || (Number.isFinite(startT) && blendJump === 0)) {
      const ps = gu.player.stats;
      blendJump = Math.max(blendJump, ps.firstStepJump); blendSpeed = Math.max(blendSpeed, ps.blendMaxSpeed); playSpeed = Math.max(playSpeed, ps.playMaxSpeed);
      guardLift = Math.max(guardLift, ps.blendGuardLift, ps.playGuardLift); slipHand = Math.max(slipHand, ps.slipHand); slipFoot = Math.max(slipFoot, ps.slipFoot);
    }
    if (s.kind !== 'interrupt' && Number.isFinite(handoverT) && simT >= handoverT + HOLD + 0.1) {
      stood = !lost && (!anim || anim.mode !== 'fallen');
      break;
    }
    if (s.kind === 'interrupt' && Number.isFinite(secondHandover) && simT >= secondHandover + HOLD) { stoodAgain = !lost; break; }
    if (s.kind === 'interrupt' && s.shoveAt === 'standing' && Number.isFinite(shoveT) && simT > shoveT + HOLD) break;
    if ((s.kind === 'refuse' || s.obstacle === 'ceiling') && Number.isFinite(restT) && simT > restT + 8) break;
  }
  // final: the late shove's outcome (balancer held = stood again)
  if (s.kind === 'interrupt' && s.shoveAt === 'standing' && Number.isFinite(shoveT)) stoodAgain = !c.behaviours.layers.some((l) => l.behaviour === 'bodyFall' && l.status === 'running');
  let h = 2166136261;
  const st = c.sensors.states;
  for (let k = 0; k < st.length; k++) h = fnv(h, st[k]!);
  gu.dispose();
  anim?.dispose();
  return {
    fell, startPose, clip, rank, attempts: gu.counts.started, handovers: gu.counts.handovers, interrupted: gu.counts.interrupted, refused,
    blocked: gu.counts.blocked, restToStart: Number.isFinite(startT) && Number.isFinite(restT) ? startT - restT : Number.NaN,
    timeToStand: Number.isFinite(handoverT) && Number.isFinite(startT) ? handoverT - startT : Number.NaN, stood,
    penetration: pen, clipPenetration: clipPen, blendJump, blendSpeed, playSpeed, guardLift, slipHand, slipFoot, handoverDv,
    limitViolationDeg: lim, fallLimitDeg: fallLim, shoveSpeed, fallRestarted, stoodAgain, hash: h.toString(16), events,
  };
}
