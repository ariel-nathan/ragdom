/**
 * Phase 2 scenario families (tag `phase2`). Each scenario starts the selected balance behaviour (see balanceImpl.ts: A = bodyBalance, B = bodyBalanceB) with default
 * params on character 0, applies scripted pushes and is judged by `analyseRun` against the
 * numbers in `targets.ts`. See `judge.ts` for the definitions of "recovered", "step" and "fell cleanly".
 */
import { FIXED_DT } from '../../../core/types.js';
import { applyTrunkImpulse } from '../../../rig/variants.js';
import type { Vec3 } from '../../../core/types.js';
import { balanceDef, currentBalanceImpl } from './balanceImpl.js';
import type { Character, World } from '../../../world/types.js';
import { expectAtLeast, expectAtMost, expectTrue, sanityChecks } from '../../checks.js';
import { bodyIndex, lowestBodyHeight, maxOf, meanOf, windowRange } from '../../metrics.js';
import type { Check, Recording, Scenario, ScenarioContext } from '../../types.js';
import { at, between, markRigRoles, metaAt0, spawnStanding, stepOfTime, stepScript, type StepAction } from '../kit.js';
import { boxGround, flatTerrain, ledgeGround, roughGround, slopeGround, type Terrain } from '../terrain.js';
import { analyseRun, lowestAboveSurface, peakPartSpeed, type RunAnalysis } from './judge.js';
import { holdSpawnPose, spawnOnTerrain } from '../terrainSpawn.js';
import { phase2Probe } from './probe.js';
import type { AfterStepScenario } from '../../runner.js';
import { applyTune, envTune } from './tuning.js';
import {
  BEHAVIOUR_COST_MS, CARDINAL_DIRECTIONS, DIRECTIONS, DOUBLE_PUSH, HIT_IMPULSES, HIT_PARTS, MOTION, PUSH_BANDS, PUSH_TIME, QUIET, RANDOM, SANITY, SHOVE,
  SENSOR_LAG, STANCE, STEP_MS, STRENGTH, TERRAIN, type PushBand,
} from './targets.js';

// ---- building blocks -----------------------------------------------------------------

const cache = new WeakMap<Recording, RunAnalysis>();
/** Terrain builder per scenario name: `analyse` resolves the analytic ground height of a recording from it. */
const TERRAIN_OF = new Map<string, (world: World) => Terrain>();
/** `analyseRun` memoised per recording (the CLI worker analyses the same recording it judges). */
export function analyse(rec: Recording): RunAnalysis {
  let a = cache.get(rec);
  if (!a) {
    const terrain = TERRAIN_OF.get(rec.scenario);
    a = analyseRun(rec, terrain ? terrain(STUB_WORLD).heightAt : undefined);
    cache.set(rec, a);
  }
  return a;
}

/** World push direction for an angle in the character's frame (0 = forward, 90 = toward its left). */
export function directionVector(degrees: number, heading = 0): Vec3 {
  const a = (degrees * Math.PI) / 180 + heading;
  return [Math.sin(a), 0, Math.cos(a)];
}

/** Start the balance behaviour with default (or given) params; feature-detects nothing: it must exist. */
export function startBalance(character: Character, params?: Readonly<Record<string, number | boolean | string>>): void {
  const def = balanceDef();
  // Params the active implementation does not have (e.g. `strength` on one of them) are dropped rather than throwing.
  const known = params ? Object.fromEntries(Object.entries(params).filter(([k]) => k in (def.params as Record<string, unknown>))) : undefined;
  character.behaviours.start(def, known);
}


interface PushSpec {
  readonly t: number;
  readonly part: string;
  readonly impulse: Vec3;
  /** Sustained force: apply `impulse` (N·s per step) every step for this long (s). The marker records the total. */
  readonly sustain?: number;
}

function pushAction(p: PushSpec): StepAction {
  const mag = Math.hypot(p.impulse[0], p.impulse[1], p.impulse[2]);
  if (!p.sustain) {
    return at(p.t, (ctx) => {
      applyTrunkImpulse(ctx.character, p.part, p.impulse);
      ctx.mark('push', { part: p.part, magnitude: mag, x: p.impulse[0], z: p.impulse[2] });
    });
  }
  const t1 = p.t + p.sustain;
  const first = stepOfTime(p.t);
  return between(p.t, t1, (ctx) => {
    applyTrunkImpulse(ctx.character, p.part, p.impulse);
    if (ctx.step === first) ctx.mark('push', { part: p.part, magnitude: mag * Math.round(p.sustain! / FIXED_DT), x: p.impulse[0], z: p.impulse[2], sustained: true });
  });
}

type Meta = Readonly<Record<string, number | string | boolean>>;

interface Spec {
  readonly name: string;
  readonly description: string;
  readonly tags: readonly string[];
  readonly duration: number;
  readonly meta: Meta;
  readonly pushes: readonly PushSpec[];
  readonly terrain?: (world: World) => Terrain;
  /** Spawn level at the highest ground under the feet (a drop onto the lower foot) instead of each foot on its own ground. */
  readonly dropSpawn?: boolean;
  readonly heading?: number;
  readonly balanceParams?: Readonly<Record<string, number | boolean | string>>;
  /** Largest single impulse (N·s) and its part, for the impulse-aware speed bound (0 = none). */
  readonly impulse?: number;
  readonly part?: string;
  readonly judge: (rec: Recording, a: RunAnalysis) => readonly Check[];
}

/** Undoes the PHASE2_TUNE overrides applied by the current run's `setup` (see tuning.ts). */
let restoreTune: (() => void) | undefined;

function make(spec: Spec): AfterStepScenario {
  if (spec.terrain) TERRAIN_OF.set(spec.name, spec.terrain);
  const tFirst = spec.pushes.length ? Math.min(...spec.pushes.map((p) => p.t)) : 0;
  const tLast = spec.pushes.length ? Math.max(...spec.pushes.map((p) => p.t + (p.sustain ?? 0))) : 0;
  // every push (start, end, part, impulse) for the judge's impulse-aware speed bounds; J / part stay as the strongest one for older readers
  const pushList = JSON.stringify(spec.pushes.map((p) => ({ t: p.t, end: p.t + (p.sustain ?? 0), part: p.part, J: Math.hypot(p.impulse[0], p.impulse[1], p.impulse[2]) * (p.sustain ? Math.round(p.sustain / FIXED_DT) : 1) })));
  const meta: Meta = { ...spec.meta, pushes: pushList, sensorLagStd: SENSOR_LAG, sensorLagExtra: SENSOR_LAG, tFirst, tLast, J: spec.impulse ?? 0, part: spec.part ?? '', heading: spec.heading ?? 0 };
  return {
    name: spec.name,
    description: spec.description,
    tags: ['phase2', ...spec.tags],
    duration: spec.duration,
    setup(world) {
      restoreTune?.(); // a previous run in this worker that never reached evaluate
      restoreTune = applyTune(envTune());
      const terrain = (spec.terrain ?? flatTerrain)(world);
      // each foot on its own local ground, pelvis level (terrainSpawn.ts); `dropSpawn` keeps the level spawn: the low foot floats and lands
      const c = spec.dropSpawn ? spawnStanding(world, { position: terrain.spawnAt(0, 0), heading: spec.heading ?? 0 }) : spawnOnTerrain(world, terrain, { heading: spec.heading ?? 0 });
      startBalance(c, spec.balanceParams);
      holdSpawnPose(c); // above the balance layer: the folded leg is held while the controller settles in
    },
    onStep: stepScript((ctx) => metaAt0({ ...meta, balance: currentBalanceImpl() })(ctx), at(0, markRigRoles), ...spec.pushes.map(pushAction)),
    // after the step: the probe reads the same sensor frame as the recorder's standard tracks (see runner.ts)
    onAfterStep: phase2Probe,
    evaluate(rec) {
      restoreTune?.();
      restoreTune = undefined;
      const a = analyse(rec);
      const heightAt = (spec.terrain ?? flatTerrain)(STUB_WORLD).heightAt;
      return [...phase2Sanity(rec, heightAt), ...spec.judge(rec, a), ...feetChecks(a), ...timingChecks(rec, a)];
    },
  };
}

/** Only `addStatic` is used by the terrain builders; evaluating a builder against it yields the analytic `heightAt` without a world. */
const STUB_WORLD = { addStatic: () => 0 } as unknown as World;

/**
 * Phase 2 sanity: the shared checks, except that (1) the part-speed limit is impulse-aware for the struck part in a short window only
 * (see `peakPartSpeed`), (2) the floor check is penetration below the LOCAL terrain surface, and (3) the wall-clock step time is
 * information (see `timingChecks`).
 */
export function phase2Sanity(rec: Recording, heightAt: (x: number, z: number) => number): Check[] {
  const base = sanityChecks(rec, { maxJointSeparation: SANITY.maxJointSeparation, maxLimitViolationDeg: SANITY.maxLimitViolationDeg, maxPartSpeed: SANITY.maxPartSpeed, floorY: -Infinity, meanStepMs: Infinity });
  const drop = new Set(['sanity: max part speed', 'sanity: lowest body origin above floor', 'sanity: mean step time']);
  const low = lowestAboveSurface(rec, heightAt);
  return [
    ...base.filter((c) => !drop.has(c.name)),
    expectAtMost('sanity: max part speed (struck part impulse-aware in the push window)', peakPartSpeed(rec, SANITY.maxPartSpeed), SANITY.maxPartSpeed, 'm/s'),
    expectAtLeast('sanity: lowest body origin above local surface', Number.isFinite(low) ? low : lowestBodyHeight(rec), SANITY.floorY, 'm'),
  ];
}

/** `phase2:report --perf` (env PHASE2_PERF=1) turns the timing budgets into checks; otherwise timing is information only. */
export const perfMode = (): boolean => process.env.PHASE2_PERF === '1';

/** The wall-clock budgets: checks only in perf mode (they flip with machine load); the report shows them either way. */
export function timingChecks(rec: Recording, a: RunAnalysis): Check[] {
  if (!perfMode()) return [];
  return [expectAtMost('timing: mean step time', meanOf(rec, 'stepMs'), STEP_MS, 'ms'), expectAtMost('timing: behaviours cost per step (mean)', a.behavioursMsMean, BEHAVIOUR_COST_MS.fail, 'ms')];
}

// ---- reusable judgements -------------------------------------------------------------

const mm = (x: number): string => `${(x * 1000).toFixed(0)} mm`;

/** Feet overlap (every run, stepping or not): see MOTION.feetOverlap. The overlap from balanceLost on is information only (RunAnalysis.motion.feetOverlapFall). */
export function feetChecks(a: RunAnalysis): Check[] {
  return Number.isFinite(a.motion.feetOverlap) ? [expectAtMost('feet overlap (max plan-view sole overlap before balanceLost)', a.motion.feetOverlap, MOTION.feetOverlap, 'm')] : [];
}

/** Motion-quality checks for runs that stepped. Only checks with data are emitted. */
export function motionChecks(a: RunAnalysis): Check[] {
  if (a.stepsEvents === 0 && a.stepsContacts === 0 && a.shuffles === 0) return [];
  const out: Check[] = [];
  const m = a.motion;
  if (a.motion.stanceCount > 0) out.push(expectAtMost('loaded-support slide per stance (p95)', m.supportSlideP95, MOTION.supportSlideP95, 'm'));
  if (Number.isFinite(m.dragP95)) out.push(expectAtMost('foot drag while lightly loaded (p95 per step)', m.dragP95, MOTION.dragP95, 'm'));
  if (Number.isFinite(m.stepLengthMin)) {
    out.push(
      expectAtLeast('shortest step length', m.stepLengthMin, MOTION.stepLength.min, 'm'),
      expectAtMost('longest step length', m.stepLengthMax, MOTION.stepLength.max, 'm'),
      expectAtLeast('shortest swing duration', m.swingMin, MOTION.swingDuration.min, 's'),
      expectAtMost('longest swing duration', m.swingMax, MOTION.swingDuration.max, 's'),
    );
  }
  if (Number.isFinite(m.legGapMin)) out.push(expectAtLeast('leg-leg clearance (min surface gap)', m.legGapMin, MOTION.legGapMin, 'm'));
  out.push(
    expectAtMost('step events without foot motion', a.phantomSteps, MOTION.phantomSteps, 'steps'),
    expectAtMost('foot lift-offs without step event', a.unreportedSteps, MOTION.unreportedSteps, 'steps'),
  );
  // Only present when the controller emitted any stepRetarget: a run without them is judged exactly as before.
  if (a.retargets.events > 0) {
    const r = a.retargets;
    const bad = r.tooLate + r.second + r.noOpenStep;
    out.push(expectAtMost(`step retargets valid (${r.valid} valid, ${r.tooLate} too late, ${r.second} second for a step, ${r.noOpenStep} without an open step)`, bad, 0, 'retargets'));
  }
  if (a.landingErrors.length > 0) out.push(expectAtMost('landing error vs step target (max)', Math.max(...a.landingErrors), MOTION.landingError, 'm'));
  return out;
}

/** Final-stance checks (only meaningful when recovered). */
export function stanceChecks(a: RunAnalysis): Check[] {
  if (!a.stance.valid) return [];
  return [
    expectTrue('final stance: feet not crossed (left foot on the left)', !a.stance.crossed),
    expectAtLeast('final stance width', a.stance.width, STANCE.widthMin, 'm'),
    expectAtMost('final stance width (max)', a.stance.width, STANCE.widthMax, 'm'),
    expectAtMost('final stance fore-aft foot offset', a.stance.foreAft, STANCE.foreAftMax, 'm'),
  ];
}

/** The outcome check; its name carries the one-line description so failures read meaningfully. */
function outcomeCheck(a: RunAnalysis, fallAllowed: boolean): Check {
  const ok = a.outcome === 'recovered' || (fallAllowed && a.outcome === 'fell-clean');
  return { name: `outcome [${a.summary}] (need ${fallAllowed ? 'recovered or fell cleanly' : 'recovered'})`, pass: ok, value: ok ? 1 : 0, limit: 1, unit: '', op: '==' };
}

/** Judge a disturbance run: outcome, recovery time, steps, stance, motion quality. */
export function recoveryChecks(a: RunAnalysis, o: { readonly within: number; readonly steps: readonly [number, number]; readonly fallAllowed: boolean; readonly noBalanceLost?: boolean; readonly motion?: boolean }): Check[] {
  const out: Check[] = [outcomeCheck(a, o.fallAllowed)];
  if (Number.isFinite(a.balanceLostAt)) out.push(expectTrue('balanceLost followed by a fall (not a pretext for lift-offs)', !a.balanceLostWithoutFall));
  if (a.outcome === 'fell-unclean' || a.outcome === 'unsettled') return out; // the outcome line says what happened
  if (a.outcome === 'recovered') {
    out.push(
      expectAtMost('recovery time after the last push', a.recoveryTime, o.within, 's'),
      // min: steps counted from the raw foot contact (air time >= 0.1 s, clearance >= 2 cm); max also counts shuffles and events
      expectAtLeast('steps taken (min)', a.stepsContacts, o.steps[0], 'steps'),
      expectAtMost('steps taken (max)', Math.max(a.stepsEvents, a.stepsContacts + a.shuffles), o.steps[1], 'steps'),
      ...stanceChecks(a),
      ...(o.motion === false ? [] : motionChecks(a)),
    );
    if (o.noBalanceLost !== false) out.push(expectTrue('no balanceLost although recovered', !Number.isFinite(a.balanceLostAt)));
  } else if (a.outcome === 'fell-clean') {
    out.push(...motionChecks(a).filter((c) => !/clearance|slide|drag/.test(c.name)));
  }
  return out;
}

/** Whole-run quiet-standing checks (after `settle`). */
export function quietChecks(rec: Recording, a: RunAnalysis, q: { readonly settle: number; readonly footSlide: number; readonly comDrift: number; readonly pelvisHeightStd?: number; readonly peakPartSpeed: number; readonly meanAssistFraction?: number }): Check[] {
  const [i0, i1] = windowRange(rec, { t0: q.settle });
  let notUpright = 0;
  for (let i = i0; i < i1; i++) if (rec.posture[i] !== 'upright') notUpright++;
  const slide = (foot: string): number => {
    const idx = bodyIndex(rec, foot);
    const stride = 7;
    const base = (i: number, k: number): number => rec.poses[(i * rec.bodies.length + idx) * stride + k]!;
    let worst = 0;
    for (let i = i0; i < i1; i++) worst = Math.max(worst, Math.hypot(base(i, 0) - base(i0, 0), base(i, 2) - base(i0, 2)));
    return worst;
  };
  const com = centreOfMassXZ(rec);
  let drift = 0;
  for (let i = i0; i < i1; i++) drift = Math.max(drift, Math.hypot(com[i * 2]! - com[i0 * 2]!, com[i * 2 + 1]! - com[i0 * 2 + 1]!));
  const pel = bodyIndex(rec, 'pelvis');
  let mean = 0;
  for (let i = i0; i < i1; i++) mean += rec.poses[(i * rec.bodies.length + pel) * 7 + 1]!;
  mean /= Math.max(1, i1 - i0);
  let varSum = 0;
  for (let i = i0; i < i1; i++) varSum += (rec.poses[(i * rec.bodies.length + pel) * 7 + 1]! - mean) ** 2;
  const std = Math.sqrt(varSum / Math.max(1, i1 - i0));
  const out: Check[] = [
    expectAtMost('time not upright after settling', notUpright * rec.dt, 0, 's'),
    expectAtMost('steps taken (events)', a.stepsEvents, 0, 'steps'),
    expectAtMost('foot lift-offs and shuffles (contacts)', a.stepsContacts + a.shuffles, 0, 'steps'),
    expectAtMost('left foot slide', slide('foot_l'), q.footSlide, 'm'),
    expectAtMost('right foot slide', slide('foot_r'), q.footSlide, 'm'),
    expectAtMost('COM horizontal drift', drift, q.comDrift, 'm'),
    expectAtMost('peak part speed after settling', maxOf(rec, 'maxPartSpeed', { t0: q.settle }), q.peakPartSpeed, 'm/s'),
    expectTrue('no balanceLost', !Number.isFinite(a.balanceLostAt)),
  ];
  if (q.pelvisHeightStd !== undefined) out.push(expectAtMost('pelvis height std', std, q.pelvisHeightStd, 'm'));
  if (q.meanAssistFraction !== undefined) out.push(expectAtMost('mean assist force / body weight', a.assist.forceMeanFraction, q.meanAssistFraction, ''));
  return out;
}

/** Horizontal COM per sample (x, z interleaved) of character 0 from the recorded poses and masses. */
export function centreOfMassXZ(rec: Recording): Float64Array {
  const idx: number[] = [];
  let M = 0;
  rec.bodies.forEach((b, i) => {
    if (b.role === 'character' && b.character === 0) {
      idx.push(i);
      M += b.mass;
    }
  });
  const out = new Float64Array(rec.steps * 2);
  for (let i = 0; i < rec.steps; i++) {
    let x = 0;
    let z = 0;
    for (const b of idx) {
      const o = (i * rec.bodies.length + b) * 7;
      const m = rec.bodies[b]!.mass;
      x += m * rec.poses[o]!;
      z += m * rec.poses[o + 2]!;
    }
    out[i * 2] = x / M;
    out[i * 2 + 1] = z / M;
  }
  return out;
}

const pad = (n: number): string => String(Math.round(n)).padStart(3, '0');

// ---- families ------------------------------------------------------------------------

function durationFor(tLast: number, within: number): number {
  return tLast + within + 1.5;
}

export function standQuiet(): Scenario {
  return make({
    name: 'stand-quiet-30s',
    description: 'Quiet standing with bodyBalance for 30 s: upright, no steps, feet still, COM still, tiny assist force.',
    tags: ['quiet'],
    duration: QUIET.duration,
    meta: { p2kind: 'quiet' },
    pushes: [],
    judge: (rec, a) => quietChecks(rec, a, QUIET),
  });
}

/** Chest push of `J` N·s from `dir` degrees at `PUSH_TIME`. */
export function pushScenario(dir: number, J: number): Scenario {
  const band: PushBand = PUSH_BANDS.find((b) => b.impulses.includes(J))!;
  const v = directionVector(dir);
  return make({
    name: `push-${pad(dir)}-${J}`,
    description: `${J} N·s on the chest from direction ${dir} deg at t = ${PUSH_TIME} s: ${band.fallAllowed ? 'recover or fall cleanly' : `recover within ${band.recoverWithin} s with ${band.steps[0]}-${band.steps[1]} steps`}.`,
    tags: ['push'],
    duration: durationFor(PUSH_TIME, band.recoverWithin),
    meta: { p2kind: 'push', dir, J, part: 'spine_upper' },
    impulse: J,
    part: 'spine_upper',
    pushes: [{ t: PUSH_TIME, part: 'spine_upper', impulse: [v[0] * J, 0, v[2] * J] }],
    judge: (_rec, a) => recoveryChecks(a, { within: band.recoverWithin, steps: band.steps, fallAllowed: band.fallAllowed }),
  });
}

/** Pushes on another part (head, pelvis, upper arm, thigh, shin). 30 N·s is judged like the chest at 30, 60 N·s like the chest at 60. */
export function hitScenario(part: string, dir: number, J: number): Scenario {
  const band = J <= 45 ? PUSH_BANDS[1]! : PUSH_BANDS[2]!;
  const v = directionVector(dir);
  return make({
    name: `hit-${part}-${pad(dir)}-${J}`,
    description: `${J} N·s on ${part} from ${dir} deg at t = ${PUSH_TIME} s: recover within ${band.recoverWithin} s with ${band.steps[0]}-${band.steps[1]} steps.`,
    tags: ['hit'],
    duration: durationFor(PUSH_TIME, band.recoverWithin),
    meta: { p2kind: 'hit', dir, J, part },
    impulse: J,
    part,
    pushes: [{ t: PUSH_TIME, part, impulse: [v[0] * J, 0, v[2] * J] }],
    judge: (_rec, a) => recoveryChecks(a, { within: band.recoverWithin, steps: band.steps, fallAllowed: false }),
  });
}

export function shoveScenario(dir: number): Scenario {
  const v = directionVector(dir);
  const per = SHOVE.force * FIXED_DT;
  return make({
    name: `shove-${pad(dir)}`,
    description: `${SHOVE.force} N on the chest for ${SHOVE.duration} s from ${dir} deg: recovered within ${SHOVE.recoverWithin} s of the shove ending.`,
    tags: ['shove'],
    duration: durationFor(PUSH_TIME + SHOVE.duration, SHOVE.recoverWithin),
    meta: { p2kind: 'shove', dir, force: SHOVE.force, J: SHOVE.force * SHOVE.duration, part: 'spine_upper' },
    impulse: per,
    part: 'spine_upper',
    pushes: [{ t: PUSH_TIME, part: 'spine_upper', impulse: [v[0] * per, 0, v[2] * per], sustain: SHOVE.duration }],
    judge: (_rec, a) => recoveryChecks(a, { within: SHOVE.recoverWithin, steps: [0, SHOVE.maxSteps], fallAllowed: false }),
  });
}

export function doublePushScenario(dir: number, opposite: boolean): Scenario {
  const v1 = directionVector(dir);
  const v2 = directionVector(opposite ? dir + 180 : dir);
  const t2 = PUSH_TIME + DOUBLE_PUSH.gap;
  return make({
    name: `double-push-${pad(dir)}-${opposite ? 'opposite' : 'same'}`,
    description: `${DOUBLE_PUSH.first} N·s from ${dir} deg, then ${DOUBLE_PUSH.second} N·s ${DOUBLE_PUSH.gap} s later ${opposite ? 'from the opposite direction' : 'from the same direction'}: recovered.`,
    tags: ['double'],
    duration: durationFor(t2, DOUBLE_PUSH.recoverWithin),
    meta: { p2kind: 'double', dir, opposite, J: DOUBLE_PUSH.first, part: 'spine_upper' },
    impulse: Math.max(DOUBLE_PUSH.first, DOUBLE_PUSH.second),
    part: 'spine_upper',
    pushes: [
      { t: PUSH_TIME, part: 'spine_upper', impulse: [v1[0] * DOUBLE_PUSH.first, 0, v1[2] * DOUBLE_PUSH.first] },
      { t: t2, part: 'spine_upper', impulse: [v2[0] * DOUBLE_PUSH.second, 0, v2[2] * DOUBLE_PUSH.second] },
    ],
    judge: (_rec, a) => recoveryChecks(a, { within: DOUBLE_PUSH.recoverWithin, steps: [0, DOUBLE_PUSH.maxSteps], fallAllowed: false }),
  });
}

// ---- terrain ---------------------------------------------------------------------------

const FACINGS = [
  { name: 'up', heading: 0 },
  { name: 'down', heading: Math.PI },
  { name: 'across', heading: Math.PI / 2 },
] as const;

export function slopeQuiet(facing: (typeof FACINGS)[number]): Scenario {
  return make({
    name: `slope-quiet-${facing.name}`,
    description: `Quiet standing for ${TERRAIN.quiet.duration} s on a ${TERRAIN.slopeDegrees} deg slope, facing ${facing.name}hill.`,
    tags: ['terrain', 'slope'],
    duration: TERRAIN.quiet.duration,
    heading: facing.heading,
    terrain: (w) => slopeGround(w, TERRAIN.slopeDegrees),
    meta: { p2kind: 'terrain-quiet', terrain: `slope${TERRAIN.slopeDegrees}`, facing: facing.name },
    pushes: [],
    judge: (rec, a) => quietChecks(rec, a, TERRAIN.quiet),
  });
}

export function slopePush(facing: (typeof FACINGS)[number], dir: number): Scenario {
  const t = TERRAIN.quiet.settle;
  const J = TERRAIN.push.impulse;
  const v = directionVector(dir, facing.heading);
  return make({
    name: `slope-push-${facing.name}-${pad(dir)}`,
    description: `${J} N·s on the chest from ${dir} deg (character frame) on a ${TERRAIN.slopeDegrees} deg slope, facing ${facing.name}hill.`,
    tags: ['terrain', 'slope', 'push'],
    duration: durationFor(t, TERRAIN.push.recoverWithin),
    heading: facing.heading,
    terrain: (w) => slopeGround(w, TERRAIN.slopeDegrees),
    meta: { p2kind: 'terrain-push', terrain: `slope${TERRAIN.slopeDegrees}`, facing: facing.name, dir, J, part: 'spine_upper' },
    impulse: J,
    part: 'spine_upper',
    pushes: [{ t, part: 'spine_upper', impulse: [v[0] * J, 0, v[2] * J] }],
    judge: (_rec, a) => recoveryChecks(a, { within: TERRAIN.push.recoverWithin, steps: [0, TERRAIN.push.maxSteps], fallAllowed: false }),
  });
}

export function boxQuiet(): Scenario {
  return make({
    name: 'box-quiet',
    description: `Quiet standing for ${TERRAIN.quiet.duration} s with the left foot on a ${TERRAIN.boxHeight * 100} cm box and the right on the ground.`,
    tags: ['terrain', 'box'],
    duration: TERRAIN.quiet.duration,
    terrain: (w) => boxGround(w, { height: TERRAIN.boxHeight, x: [0.02, 0.6], z: [-0.6, 0.6] }),
    meta: { p2kind: 'terrain-quiet', terrain: 'box' },
    pushes: [],
    judge: (rec, a) => quietChecks(rec, a, TERRAIN.quiet),
  });
}

/** The old behaviour on purpose: spawned level at the box height, the right foot floats 10 cm and the character drops onto it (games do this too). */
export function dropBox(): Scenario {
  return make({
    name: 'drop-box',
    description: `Drop onto uneven footing: spawned level on a ${TERRAIN.boxHeight * 100} cm box edge, so the low foot starts ${TERRAIN.boxHeight * 100} cm in the air and lands; recovered within ${TERRAIN.drop.recoverWithin} s, up to ${TERRAIN.drop.maxSteps} steps, step quality not judged.`,
    tags: ['terrain', 'box', 'drop'],
    duration: TERRAIN.drop.recoverWithin + 1,
    terrain: (w) => boxGround(w, { height: TERRAIN.boxHeight, x: [0.02, 0.6], z: [-0.6, 0.6] }),
    dropSpawn: true,
    meta: { p2kind: 'drop', terrain: 'box', dropSpawn: true },
    pushes: [],
    judge: (_rec, a) => recoveryChecks(a, { within: TERRAIN.drop.recoverWithin, steps: [0, TERRAIN.drop.maxSteps], fallAllowed: false, motion: false }),
  });
}

export function ledgeScenario(): Scenario {
  const L = TERRAIN.ledge;
  const v = directionVector(0);
  return make({
    name: 'ledge',
    description: `${L.impulse} N·s forward toward a ${L.drop * 100} cm drop ${L.distance} m ahead: recovered (either level) or fell cleanly.`,
    tags: ['terrain', 'ledge', 'push'],
    duration: durationFor(PUSH_TIME, L.recoverWithin),
    terrain: (w) => ledgeGround(w, L.distance, L.drop),
    meta: { p2kind: 'ledge', terrain: 'ledge', dir: 0, J: L.impulse, part: 'spine_upper' },
    impulse: L.impulse,
    part: 'spine_upper',
    pushes: [{ t: PUSH_TIME, part: 'spine_upper', impulse: [v[0] * L.impulse, 0, v[2] * L.impulse] }],
    judge: (_rec, a) => recoveryChecks(a, { within: L.recoverWithin, steps: [0, 99], fallAllowed: true }),
  });
}

const roughTerrain = (w: World): Terrain => roughGround(w, { amplitude: TERRAIN.rough.amplitude, wavelength: TERRAIN.rough.wavelength });

export function roughQuiet(): Scenario {
  return make({
    name: 'rough-quiet',
    description: `Quiet standing for ${TERRAIN.quiet.duration} s on a bumpy height field (+-${TERRAIN.rough.amplitude * 100} cm).`,
    tags: ['terrain', 'rough'],
    duration: TERRAIN.quiet.duration,
    terrain: roughTerrain,
    meta: { p2kind: 'terrain-quiet', terrain: 'rough' },
    pushes: [],
    judge: (rec, a) => quietChecks(rec, a, TERRAIN.quiet),
  });
}

export function roughPush(dir: number): Scenario {
  const t = TERRAIN.quiet.settle;
  const J = TERRAIN.rough.push;
  const v = directionVector(dir);
  return make({
    name: `rough-push-${pad(dir)}`,
    description: `${J} N·s on the chest from ${dir} deg on a bumpy height field.`,
    tags: ['terrain', 'rough', 'push'],
    duration: durationFor(t, TERRAIN.rough.recoverWithin),
    terrain: roughTerrain,
    meta: { p2kind: 'terrain-push', terrain: 'rough', dir, J, part: 'spine_upper' },
    impulse: J,
    part: 'spine_upper',
    pushes: [{ t, part: 'spine_upper', impulse: [v[0] * J, 0, v[2] * J] }],
    judge: (_rec, a) => recoveryChecks(a, { within: TERRAIN.rough.recoverWithin, steps: [0, TERRAIN.rough.maxSteps], fallAllowed: false }),
  });
}

// ---- weakness envelope ---------------------------------------------------------------------

/** Pushes at reduced `strength`; the pass criterion is only "no explosion" (the envelope is read from the outcomes). */
export function strengthScenario(strength: number, dir: number, J: number): Scenario {
  const v = directionVector(dir);
  return make({
    name: `strength${String(strength).replace('.', '')}-${pad(dir)}-${J}`,
    description: `The balance behaviour at strength ${strength}, ${J} N·s on the chest from ${dir} deg: reported as an envelope; only numerical sanity must hold.`,
    tags: ['strength'],
    duration: durationFor(PUSH_TIME, 4.5),
    balanceParams: { strength },
    meta: { p2kind: 'strength', strength, dir, J, part: 'spine_upper' },
    impulse: J,
    part: 'spine_upper',
    pushes: [{ t: PUSH_TIME, part: 'spine_upper', impulse: [v[0] * J, 0, v[2] * J] }],
    judge: () => [],
  });
}

// ---- random pushes -----------------------------------------------------------------------------

function mulberry(seed: number): () => number {
  let s = seed >>> 0;
  return () => {
    s = (s + 0x6d2b79f5) >>> 0;
    let t = s;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

const RANDOM_PARTS: readonly (readonly string[])[] = [
  ['spine_upper', 'spine_lower', 'pelvis'],
  ['head'],
  ['upperarm_l', 'upperarm_r', 'forearm_l', 'forearm_r', 'hand_l', 'hand_r'],
  ['thigh_l', 'thigh_r', 'shin_l', 'shin_r', 'foot_l', 'foot_r'],
];

/** Parameters of random push `index` (deterministic: a pure function of the index). */
export function randomPushParams(index: number): { pushes: { t: number; part: string; dir: number; J: number }[] } {
  const r = mulberry(index * 7919 + 13);
  const group = RANDOM_PARTS[Math.floor(r() * RANDOM_PARTS.length)]!;
  const part = group[Math.floor(r() * group.length)]!;
  const dir = Math.floor(r() * 360);
  const J = Math.round(RANDOM.impulseMin + r() * (RANDOM.impulseMax - RANDOM.impulseMin));
  const t = Math.round((RANDOM.timeMin + r() * (RANDOM.timeMax - RANDOM.timeMin)) * 20) / 20;
  const pushes = [{ t, part, dir, J }];
  if (r() < RANDOM.secondPushChance) {
    const g2 = RANDOM_PARTS[Math.floor(r() * RANDOM_PARTS.length)]!;
    pushes.push({
      t: Math.round((t + RANDOM.secondDelayMin + r() * (RANDOM.secondDelayMax - RANDOM.secondDelayMin)) * 60) / 60,
      part: g2[Math.floor(r() * g2.length)]!,
      dir: Math.floor(r() * 360),
      J: Math.round(RANDOM.impulseMin + r() * (RANDOM.impulseMax - RANDOM.impulseMin)),
    });
  }
  return { pushes };
}

export function randomScenario(index: number): Scenario {
  const { pushes } = randomPushParams(index);
  const first = pushes[0]!;
  const last = pushes[pushes.length - 1]!;
  const strongest = pushes.reduce((a, b) => (b.J > a.J ? b : a));
  return make({
    name: `random-${String(index).padStart(3, '0')}`,
    description: `Random push ${index}: ${pushes.map((p) => `${p.J} N·s on ${p.part} from ${p.dir} deg at ${p.t.toFixed(2)} s`).join(', then ')}.`,
    tags: ['random'],
    duration: last.t + RANDOM.settleWithin,
    meta: { p2kind: 'random', index, pushCount: pushes.length, dir: first.dir, J: strongest.J, part: strongest.part },
    impulse: strongest.J,
    part: strongest.part,
    pushes: pushes.map((p) => {
      const v = directionVector(p.dir);
      return { t: p.t, part: p.part, impulse: [v[0] * p.J, 0, v[2] * p.J] as Vec3 };
    }),
    judge: (_rec, a) => recoveryChecks(a, { within: RANDOM.settleWithin, steps: [0, 99], fallAllowed: true, noBalanceLost: false }),
  });
}

// ---- the registry ------------------------------------------------------------------------------------

export function buildPhase2Scenarios(): Scenario[] {
  const out: Scenario[] = [standQuiet()];
  for (const dir of DIRECTIONS) for (const band of PUSH_BANDS) for (const J of band.impulses) out.push(pushScenario(dir, J));
  for (const part of HIT_PARTS) for (const dir of CARDINAL_DIRECTIONS) for (const J of HIT_IMPULSES) out.push(hitScenario(part, dir, J));
  for (const dir of CARDINAL_DIRECTIONS) out.push(shoveScenario(dir));
  for (const dir of CARDINAL_DIRECTIONS) for (const opposite of [false, true]) out.push(doublePushScenario(dir, opposite));
  for (const f of FACINGS) out.push(slopeQuiet(f));
  for (const f of FACINGS) for (const dir of CARDINAL_DIRECTIONS) out.push(slopePush(f, dir));
  out.push(boxQuiet(), dropBox(), ledgeScenario(), roughQuiet());
  for (const dir of CARDINAL_DIRECTIONS) out.push(roughPush(dir));
  for (const dir of STRENGTH.directions) for (const J of STRENGTH.impulses) out.push(strengthScenario(STRENGTH.weak, dir, J));
  for (let i = 0; i < RANDOM.count; i++) out.push(randomScenario(i));
  return out;
}

