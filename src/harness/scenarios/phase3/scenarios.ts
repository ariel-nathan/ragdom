/**
 * Phase 3 scenario families (tag `phase3`): falls. Every scenario exists once per MODE, so one report holds the protective fall
 * and its baselines side by side:
 *   protective : `bodyFall` (src/behaviours/library/falls) takes over at `balanceLost` (or is started directly: thrown, collapse)
 *   limp       : at the same moment all tone goes to zero (library `limp`, instant) - the "ragdoll" baseline
 *   rigid      : at the same moment the last commanded pose is frozen at nominal tone 1 - the "stiff plank" baseline
 *   today      : nothing is added; bodyBalanceB's own give-up (frozen pose, tone ramp to 0.2 over 0.5 s, then the stack's
 *                rest pose at tone 1 once the balance layer is removed) - what the module does before phase 3
 * The hand-over is taken from the behaviour event stream: `onStep` runs before `world.step()`, so the take-over happens on the
 * step after the one whose update emitted `balanceLost` (one frame, 17 ms, after the event).
 */
import { FIXED_DT, type Vec3 } from '../../../core/types.js';
import { applyTrunkImpulse, legacyBodiesOf } from '../../../rig/variants.js';
import type { RigInfo } from '../../../rig/types.js';
import { bodyBalanceB } from '../../../behaviours/library/balance2/index.js';
import { limp } from '../../../behaviours/library/limp.js';
import { startFall, type FallParams } from '../../../behaviours/library/falls/index.js';
import type { BehaviourDef } from '../../../behaviours/types.js';
import type { Character, World } from '../../../world/types.js';
import type { Check, Recording, ScenarioContext } from '../../types.js';
import type { AfterStepScenario } from '../../runner.js';
import { at, markRigRoles, metaAt0, stepScript, type StepAction } from '../kit.js';
import { flatTerrain, ledgeGround, slopeGround, stairsGround, type Terrain } from '../terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../terrainSpawn.js';
import { phase3Probe } from './probe.js';
import { InjuryDirector } from '../../../behaviours/library/injury/index.js';
import { LIMB_LEG_L, LIMB_LEG_R } from '../../../behaviours/library/injury/zones.js';
import { partPointToWorld } from '../../../behaviours/bodyFrame.js';
import { measureJoint } from '../../../behaviours/library/falls/fall.js';
import { analyseFall, fallChecks, koChecks, woundChecks } from './judge.js';
import { DURATION, FALL_MODES, PUSH_DIRECTIONS, PUSH_IMPULSES, PUSH_TIME, type FallMode } from './targets.js';

/** World direction for an angle in the character's frame (0 = forward, 90 = toward its left). */
export function dirVector(degrees: number, heading = 0): Vec3 {
  const a = (degrees * Math.PI) / 180 + heading;
  return [Math.sin(a), 0, Math.cos(a)];
}

/** Stairs going up toward +Z with a landing on top (z >= 2.1 at 0.75 m): stand on the landing facing -Z to fall down them. */
export function stairsWithLanding(world: World): Terrain {
  const s = stairsGround(world, { count: 5, rise: 0.15, run: 0.3, z0: 0.6, width: 3 });
  world.addStatic({ name: 'landing', shape: { kind: 'box', halfExtents: [1.5, 0.375, 1.5] }, position: [0, 0.375, 2.1 + 1.5], friction: 0.9 });
  return { name: 'stairsLanding', heightAt: (x, z) => (z >= 2.1 && z <= 5.1 ? 0.75 : s.heightAt(x, z)), spawnAt: (x, z) => [x, (z >= 2.1 && z <= 5.1 ? 0.75 : s.heightAt(x, z)) + 0.002, z] };
}

/** Freeze a given pose at a fixed tone on every joint (the rigid baseline). */
function freezeDef(pose: Float32Array, tone: number): BehaviourDef {
  return {
    id: 'harness.rigid',
    doc: 'Phase 3 baseline: the last commanded pose frozen at a fixed tone.',
    params: {},
    create: () => ({
      update(ctx) {
        const o = ctx.out;
        o.pose.set(pose);
        o.poseWeight.fill(1);
        o.tone.fill(tone);
        o.toneWeight.fill(1);
        o.dampingRatio.fill(1);
        return 'running';
      },
    }),
  };
}

/** Fall params from the P3_FALL environment variable (JSON), for tuning sweeps under Node; {} elsewhere. */
function tuningOverrides(): object {
  const env = (globalThis as { process?: { env?: Record<string, string | undefined> } }).process?.env?.P3_FALL;
  return env ? JSON.parse(env) as object : {};
}

/** Take over in `mode` now (the balance layer, if any, is stopped first). Exported for the sandbox and tests. */
export function takeOver(c: Character, mode: FallMode, direct: boolean, fall: Partial<FallParams> = {}): void {
  if (mode === 'today') return;
  if (mode === 'protective') {
    // P3_FALL='{"yieldTone":1}' overrides fall params for tuning sweeps (workers inherit the environment)
    startFall(c, { ...(direct ? { start: 'direct' as const } : {}), ...fall, ...tuningOverrides() });
    return;
  }
  const pose = new Float32Array(c.control.pose);
  for (const l of c.behaviours.layers) if (/balance/i.test(l.behaviour)) l.stop(0);
  if (mode === 'limp') c.behaviours.start(limp, {}, { fadeIn: 0, priority: 100 });
  else c.behaviours.start(freezeDef(pose, 1), {}, { fadeIn: 0, priority: 100 });
}

interface PushSpec { readonly part: string; readonly impulse: Vec3 }

interface Spec {
  readonly family: string;
  readonly variant: string;
  readonly description: string;
  readonly terrain?: (w: World) => Terrain;
  readonly spawn?: { readonly x?: number; readonly z?: number; readonly heading?: number };
  readonly pushes: readonly PushSpec[];
  /** Start the fall layer at PUSH_TIME instead of waiting for balanceLost (thrown, collapse). */
  readonly direct?: boolean;
  /** Extra bodyFall params in protective mode (e.g. start: 'descend'). */
  readonly fall?: Partial<FallParams>;
  /** Sink first: bodyBalanceB's `sink` is set to 1 at SINK_START (the applied value follows at <= 0.5/s) and the fall layer
   * is started directly at this time (s) instead of PUSH_TIME. */
  readonly sinkThen?: number;
  /** Run length (s), default DURATION. */
  readonly duration?: number;
  /** Wounded leg: a bullet through this leg part during stance (InjuryDirector), then the fall at balanceLost with that leg's
   * injuredLeg flag and the director's consciousness and strength. */
  readonly wound?: WoundSpec;
  /** Wounded leg, director path: the InjuryDirector owns the fall (collapse 'falls', as in the viewer); the scenario only
   * marks fallStart when the director's bodyFall layer appears. Protective mode only. Without it the scenario owns the
   * fall (director collapse 'none', startFall at balanceLost with the director's caps). */
  readonly directorFall?: boolean;
  /** Knockout: consciousness drops to 0 (startFall(c, { consciousness: 0 }), the injury director's live update) at this point
   * of the fall, + delay (s): 'start' (with the fall start), a time (s) after the fall start, a descent stage (the layer's
   * descentStage event: 'crouch', 'hands', 'seated') or 'rest' (its atRest event). Judged by the knockout checks only.
   * Protective mode only. */
  readonly ko?: { readonly at: 'start' | 'crouch' | 'hands' | 'seated' | 'rest' | number; readonly delay?: number };
}

interface WoundSpec {
  readonly part: 'shin_l' | 'shin_r' | 'thigh_l' | 'thigh_r';
  /** Entry point in the part's rest frame relative to its centre (m): the director picks the zone from it (shin y > 0.14 = knee). */
  readonly local: Vec3;
  readonly impulse: number;
  /** Host damage 0..1 (InjuryDirector severity); default from the impulse. */
  readonly damage?: number;
  /** Extra shots, same point, at these times (s). */
  readonly again?: readonly number[];
}

/** Run length (s) of the voluntary-descent scenarios (the staged routes take ~10 s to reach rest). */
const DESCENT_DURATION = 14;

/** Time (s) of the wounded-leg shot (both feet in stance, quiet standing). */
export const WOUND_TIME = 1;

/** Scale of every scripted push impulse (harness noise probe, e.g. 0.99 / 1.01; default 1 = the suite as specified). Process-wide. */
const pushScale = { value: 1 };
export function setPhase3PushScale(s: number): void {
  if (!(s > 0) || !Number.isFinite(s)) throw new Error(`phase 3 push scale must be > 0, got ${s}`);
  pushScale.value = s;
}
const directors = new WeakMap<World, InjuryDirector>();
const WV = new Float64Array(3), WQ = new Float64Array(4);

/** Wounded-leg tracks: the injured knee's flexion (deg), its estimated active drive toward extension (N·m: spring term of
 * the final control frame, k·tone·toneScale·(measured - target) in flexion, positive = straightening), and the largest
 * relative angular speed over the leg, spine and neck joints (rad/s, snap detector; the arms are left out: their protective
 * swing is fast on purpose) with that joint's index. */
function woundProbe(ctx: ScenarioContext, side: 'l' | 'r'): void {
  const c = ctx.character, rig = c.rig, st = c.sensors.states, cf = c.control;
  const j = rig.jointIndex(side === 'l' ? 'knee_l' : 'knee_r');
  measureJoint(rig, st, j, WQ, 0);
  const meas = 2 * Math.atan2(Math.hypot(WQ[0]!, WQ[1]!, WQ[2]!), Math.abs(WQ[3]!));
  const o = 4 * j;
  const targ = 2 * Math.atan2(Math.hypot(cf.pose[o]!, cf.pose[o + 1]!, cf.pose[o + 2]!), Math.abs(cf.pose[o + 3]!));
  const k = rig.jointStiffness[j]! * cf.tone[j]! * cf.toneScale[j]! * (cf.poseWeight[j]! > 0 ? 1 : 0);
  // c.sensors.states still holds the states this step's frame was computed from (sensors update at the start of a step)
  ctx.track('injKnee', meas * 180 / Math.PI);
  ctx.track('injKneeDrive', k * (meas - targ));
  let ms = 0, mj = -1;
  for (let q = 0; q < rig.jointCount; q++) {
    // legs, spine, neck: the arms move fast on purpose (the protective reach / brace)
    const reg = rig.jointRegion[q];
    if (reg === 'arm_l' || reg === 'arm_r') continue;
    const ch = rig.jointChild[q]!, pa = rig.partParent[ch]!, a = ch * 13 + 10, b = pa * 13 + 10;
    const v = Math.hypot(st[a]! - st[b]!, st[a + 1]! - st[b + 1]!, st[a + 2]! - st[b + 2]!);
    if (v > ms) { ms = v; mj = q; }
  }
  ctx.track('jointRelSpeed', ms);
  ctx.track('jointRelSpeedJoint', mj);
}

/** Knockout tracks: the largest commanded tone (tone x toneScale of the final control frame, any joint), the assist count,
 * the largest part angular speed (rad/s) and the chest height (m). */
const chestCache = new WeakMap<object, readonly number[]>();
function chestBodies(rig: RigInfo): readonly number[] {
  let v = chestCache.get(rig);
  if (!v) { v = legacyBodiesOf(rig.def, 'spine_upper').map((n) => rig.partIndex(n)); chestCache.set(rig, v); }
  return v;
}
function koProbe(ctx: ScenarioContext): void {
  const c = ctx.character, cf = c.control, st = c.sensors.states, P = c.rig.partCount;
  let mt = 0, mw = 0;
  for (let j = 0; j < c.rig.jointCount; j++) mt = Math.max(mt, cf.tone[j]! * cf.toneScale[j]!);
  for (let p = 0; p < P; p++) { const o = p * 13 + 10; mw = Math.max(mw, Math.hypot(st[o]!, st[o + 1]!, st[o + 2]!)); }
  ctx.track('koTone', mt);
  ctx.track('koAssists', cf.assists.count);
  ctx.track('koAngSpeed', mw);
  // the two-segment chest body (spine_upper); on the split spine the mass-weighted centre of its two halves (the same point at rest)
  const ch = chestBodies(c.rig);
  if (ch.length === 1) ctx.track('koChestY', st[ch[0]! * 13 + 1]!);
  else {
    let m = 0, y = 0;
    for (const i of ch) { m += c.rig.partMass[i]!; y += c.rig.partMass[i]! * st[i * 13 + 1]!; }
    ctx.track('koChestY', y / m);
  }
}

/** Time (s) at which the sink-first scenarios set the balance's sink to 1. */
const SINK_START = 0.5;

const TERRAIN_OF = new Map<string, (w: World) => Terrain>();
const STUB_WORLD = { addStatic: () => 0 } as unknown as World;

function make(spec: Spec, mode: FallMode): AfterStepScenario {
  const name = `p3-${spec.family}-${spec.variant}@${mode}`;
  const terrainFn = spec.terrain ?? flatTerrain;
  TERRAIN_OF.set(name, terrainFn);
  const meta = { p3family: spec.family, p3variant: spec.variant, mode, direct: !!spec.direct, pushTime: PUSH_TIME, J: spec.pushes.reduce((a, p) => a + Math.hypot(...p.impulse), 0) };
  const state = new WeakMap<World, { taken: boolean }>();
  const handover: StepAction = (ctx: ScenarioContext) => {
    let s = state.get(ctx.world);
    if (!s) { s = { taken: false }; state.set(ctx.world, s); }
    if (s.taken) return;
    if (spec.sinkThen !== undefined && ctx.step === Math.round(SINK_START / FIXED_DT)) {
      for (const l of ctx.character.behaviours.layers) if (l.behaviour === 'bodyBalanceB') l.setParams?.({ sink: 1 } as never);
    }
    const t0 = Math.round((spec.sinkThen ?? PUSH_TIME) / FIXED_DT);
    if (spec.direct && ctx.step === t0) {
      s.taken = true;
      ctx.mark('fallStart', { cause: spec.fall?.start === 'descend' ? 'descend' : 'direct' });
      takeOver(ctx.character, mode, true, spec.fall);
      return;
    }
    if (spec.directorFall) {
      if (ctx.character.behaviours.layers.some((l) => l.behaviour === 'bodyFall' && l.status === 'running')) {
        s.taken = true;
        ctx.mark('fallStart', { cause: 'balanceLost', by: 'director' });
      }
      return;
    }
    if (ctx.character.behaviours.events.some((e) => e.type === 'balanceLost')) {
      s.taken = true;
      ctx.mark('fallStart', { cause: 'balanceLost' });
      const d = directors.get(ctx.world);
      if (spec.wound && d) {
        const left = spec.wound.part.endsWith('_l');
        takeOver(ctx.character, mode, false, {
          consciousness: d.consciousness, strength: d.strength,
          ...(left ? { injuredLegL: true } : { injuredLegR: true }),
          capLegL: d.state.limb[LIMB_LEG_L]!, capLegR: d.state.limb[LIMB_LEG_R]!,
        });
      } else takeOver(ctx.character, mode, false);
    }
  };
  const shot: StepAction[] = spec.wound ? [WOUND_TIME, ...(spec.wound.again ?? [])].map((tw) => at(tw, (ctx) => {
    const w = spec.wound!, c = ctx.character, part = c.rig.partIndex(w.part);
    WV[0] = w.local[0]; WV[1] = w.local[1]; WV[2] = w.local[2];
    const p = new Float64Array(3);
    partPointToWorld(c.rig, c.sensors.states, part, WV, p);
    const wd = directors.get(ctx.world)!.applyHit({ part: w.part, point: [p[0]!, p[1]!, p[2]!], direction: [0, 0, -1], impulse: w.impulse, kind: 'bullet', ...(w.damage !== undefined ? { damage: w.damage } : {}) });
    ctx.mark('wound', { part: w.part, zone: wd.zone, side: wd.side, impulse: w.impulse });
  })) : [];
  const koState = new WeakMap<World, { s0: number; trig: number; done: boolean }>();
  const knockout: StepAction = (ctx: ScenarioContext) => {
    const ko = spec.ko;
    if (!ko) return;
    let k = koState.get(ctx.world);
    if (!k) { k = { s0: -1, trig: -1, done: false }; koState.set(ctx.world, k); }
    if (k.done) return;
    const c = ctx.character;
    if (k.s0 < 0) {
      if (!c.behaviours.layers.some((l) => l.behaviour === 'bodyFall' && l.status === 'running')) return;
      k.s0 = ctx.step;
    }
    if (k.trig < 0) {
      const at = ko.at;
      // events of the last stack update (this step's onStep runs before the next update)
      const hit = at === 'start' ? true : typeof at === 'number' ? (ctx.step - k.s0) * FIXED_DT >= at
        : at === 'rest' ? c.behaviours.events.some((e) => e.type === 'atRest')
          : c.behaviours.events.some((e) => e.type === 'descentStage' && (e.data as { stage?: string } | undefined)?.stage === at);
      if (!hit) return;
      k.trig = ctx.step;
    }
    if ((ctx.step - k.trig) * FIXED_DT + 1e-9 < (ko.delay ?? 0)) return;
    k.done = true;
    startFall(c, { consciousness: 0 });
    ctx.mark('knockout', { at: String(ko.at), delay: ko.delay ?? 0 });
  };
  const pushes = spec.pushes.map((p) => at(PUSH_TIME, (ctx) => {
    const s = pushScale.value;
    applyTrunkImpulse(ctx.character, p.part, s === 1 ? p.impulse : [p.impulse[0] * s, p.impulse[1] * s, p.impulse[2] * s]);
    ctx.mark('push', { part: p.part, magnitude: Math.hypot(...p.impulse), x: p.impulse[0], y: p.impulse[1], z: p.impulse[2] });
  }));
  return {
    name,
    description: `${spec.description} [${mode}]`,
    tags: ['phase3', `p3-${spec.family}`, `mode-${mode}`],
    duration: spec.duration ?? DURATION,
    setup(world) {
      const terrain = terrainFn(world);
      const c = spawnOnTerrain(world, terrain, spec.spawn ?? {});
      c.behaviours.start(bodyBalanceB);
      holdSpawnPose(c);
      // the scenario owns the fall unless directorFall (then the director starts it, like the viewer)
      if (spec.wound) directors.set(world, new InjuryDirector(c, { collapse: spec.directorFall ? 'falls' : 'none' }));
    },
    // pushes first, then the hand-over check (a direct start happens on the push step, after the impulse)
    onStep: stepScript(metaAt0(meta), at(0, markRigRoles), ...shot, ...pushes, handover, knockout),
    onAfterStep: spec.wound ? (ctx) => {
      directors.get(ctx.world)?.update(FIXED_DT);
      phase3Probe(ctx);
      woundProbe(ctx, spec.wound!.part.endsWith('_l') ? 'l' : 'r');
    } : spec.ko ? (ctx) => { phase3Probe(ctx); koProbe(ctx); } : phase3Probe,
    evaluate(rec: Recording): readonly Check[] {
      if (spec.ko) return koChecks(rec);
      const heightAt = terrainFn(STUB_WORLD).heightAt;
      const checks = fallChecks(rec, analyseFall(rec, heightAt));
      return spec.wound ? [...checks, ...woundChecks(rec)] : checks;
    },
  };
}

/** Terrain height function of a phase 3 recording (analytic), for the judge outside `evaluate`. */
export function phase3HeightAt(scenario: string): (x: number, z: number) => number {
  const f = TERRAIN_OF.get(scenario);
  return f ? f(STUB_WORLD).heightAt : () => 0;
}

const pad = (n: number): string => String(Math.round(n)).padStart(3, '0');

export function fallSpecs(): Spec[] {
  const out: Spec[] = [];
  for (const J of PUSH_IMPULSES) {
    for (const d of PUSH_DIRECTIONS) {
      const v = dirVector(d);
      out.push({ family: `push${J}`, variant: pad(d), description: `${J} N·s on the chest from ${d} deg (character frame) at ${PUSH_TIME} s; balance B decides when it is lost.`, pushes: [{ part: 'spine_upper', impulse: [v[0] * J, 0, v[2] * J] }] });
    }
  }
  // trips: the feet are swept, the trunk keeps going
  out.push({ family: 'trip', variant: 'forward', description: 'Trip: both feet swept backward (30 N·s each) while the chest gets 60 N·s forward.', pushes: [
    { part: 'foot_l', impulse: [0, 0, -30] }, { part: 'foot_r', impulse: [0, 0, -30] }, { part: 'spine_upper', impulse: [0, 0, 60] }] });
  out.push({ family: 'trip', variant: 'slip', direct: true, description: 'Slip (footing lost, fall started directly): both legs shoot forward (shin 20 N·s + foot 8 N·s each) with 50 N·s backward on the chest.', pushes: [
    { part: 'shin_l', impulse: [0, 0, 20] }, { part: 'shin_r', impulse: [0, 0, 20] }, { part: 'foot_l', impulse: [0, 0, 8] }, { part: 'foot_r', impulse: [0, 0, 8] },
    { part: 'spine_upper', impulse: [0, 0, -50] }] });
  out.push({ family: 'trip', variant: 'sweep', description: 'Side sweep: both feet swept toward the left (30 N·s each), 40 N·s toward the right on the chest.', pushes: [
    { part: 'foot_l', impulse: [30, 0, 0] }, { part: 'foot_r', impulse: [30, 0, 0] }, { part: 'spine_upper', impulse: [-40, 0, 0] }] });
  // terrain
  const SLOPE = 15;
  out.push({ family: 'slope', variant: 'down-forward', description: `${SLOPE} deg slope, facing downhill, 150 N·s forward.`, terrain: (w) => slopeGround(w, SLOPE), spawn: { heading: Math.PI },
    pushes: [{ part: 'spine_upper', impulse: scale(dirVector(0, Math.PI), 150) }] });
  out.push({ family: 'slope', variant: 'up-backward', description: `${SLOPE} deg slope, facing uphill, 150 N·s backward (falls downhill on the back).`, terrain: (w) => slopeGround(w, SLOPE), spawn: { heading: 0 },
    pushes: [{ part: 'spine_upper', impulse: scale(dirVector(180), 150) }] });
  out.push({ family: 'slope', variant: 'across-side', description: `${SLOPE} deg slope, facing across, 150 N·s toward the downhill side.`, terrain: (w) => slopeGround(w, SLOPE), spawn: { heading: Math.PI / 2 },
    pushes: [{ part: 'spine_upper', impulse: scale(dirVector(90, Math.PI / 2), 150) }] });
  out.push({ family: 'stairs', variant: 'up-forward', description: 'Stairs (5 x 15 cm) start 0.6 m ahead; 150 N·s forward: falls onto the steps.', terrain: (w) => stairsGround(w, { count: 5, rise: 0.15, run: 0.3, z0: 0.6, width: 3 }),
    pushes: [{ part: 'spine_upper', impulse: [0, 0, 150] }] });
  out.push({ family: 'stairs', variant: 'down-forward', description: 'On the top landing, the stairs going down 0.6 m ahead; 120 N·s forward: falls down the steps.', terrain: stairsWithLanding, spawn: { z: 2.7, heading: Math.PI },
    pushes: [{ part: 'spine_upper', impulse: scale(dirVector(0, Math.PI), 120) }] });
  out.push({ family: 'ledge', variant: 'forward', description: 'A 0.5 m drop 0.4 m ahead; 150 N·s forward.', terrain: (w) => ledgeGround(w, 0.4, 0.5), pushes: [{ part: 'spine_upper', impulse: [0, 0, 150] }] });
  out.push({ family: 'ledge', variant: 'backward', description: 'A 0.5 m drop 0.4 m behind; 150 N·s backward.', terrain: (w) => ledgeGround(w, 0.4, 0.5), spawn: { heading: Math.PI },
    pushes: [{ part: 'spine_upper', impulse: scale(dirVector(180, Math.PI), 150) }] });
  // thrown: a blast lifts and throws the body; the fall layer starts at once
  out.push({ family: 'thrown', variant: 'backward', description: 'Thrown backward: 120 N·s back + 60 up on the chest, 80 back + 60 up on the pelvis; fall layer started directly.', direct: true,
    pushes: [{ part: 'spine_upper', impulse: [0, 60, -120] }, { part: 'pelvis', impulse: [0, 60, -80] }] });
  out.push({ family: 'thrown', variant: 'side', description: 'Thrown toward the right: 120 N·s + 60 up on the chest, 80 + 60 up on the pelvis; fall layer started directly.', direct: true,
    pushes: [{ part: 'spine_upper', impulse: [-120, 60, 0] }, { part: 'pelvis', impulse: [-80, 60, 0] }] });
  out.push({ family: 'thrown', variant: 'forward', description: 'Thrown forward: 120 N·s + 40 up on the back of the chest, 80 on the pelvis; fall layer started directly.', direct: true,
    pushes: [{ part: 'spine_upper', impulse: [0, 40, 120] }, { part: 'pelvis', impulse: [0, 40, 80] }] });
  // collapse: legs give way from quiet standing (no push); the fall layer starts directly
  out.push({ family: 'collapse', variant: 'standing', description: 'Collapse from quiet standing (no push): the fall layer starts directly.', direct: true, pushes: [] });
  // voluntary descent (injury director: sinking -> downed). DESCENT_DURATION: long enough for the staged routes (wait,
  // crouch, hands / sit, hold, lie down, rest) to end inside the run, so the judge sees the end: strength 1 and a weak 0.4, from quiet standing
  out.push({ family: 'collapse', variant: 'descend', description: 'Voluntary slow descent from standing (startDescent, strength 1).', direct: true, pushes: [], duration: DESCENT_DURATION, fall: { start: 'descend' } });
  // the judged descent: balance sinks to its half squat (sink 1 at 0.5 s, ~2 s ramp), then startDescent takes it down
  out.push({ family: 'descend', variant: 'sink', description: 'bodyBalanceB sink 1 (from 0.5 s), then startDescent at 3.5 s (strength 1).', direct: true, pushes: [], sinkThen: 3.5, duration: DESCENT_DURATION + 3.5, fall: { start: 'descend' } });
  out.push({ family: 'descend', variant: 'sink-weak', description: 'bodyBalanceB sink 1 (from 0.5 s), then startDescent at 3.5 s (strength 0.5).', direct: true, pushes: [], sinkThen: 3.5, duration: DESCENT_DURATION + 3.5, fall: { start: 'descend', strength: 0.5 } });
  out.push({ family: 'collapse', variant: 'descend-weak', description: 'Voluntary slow descent from standing, strength 0.4.', direct: true, pushes: [], duration: DESCENT_DURATION, fall: { start: 'descend', strength: 0.4 } });
  for (const side of ['l', 'r'] as const) {
    const L = side === 'l' ? 'left' : 'right';
    out.push({ family: 'wounded', variant: `shin-${side}`, description: `Bullet (12 N·s, front) through the ${L} shin at ${WOUND_TIME} s in stance; the leg buckles, fall at balanceLost with injuredLeg${side.toUpperCase()}.`, pushes: [], wound: { part: `shin_${side}`, local: [0, -0.05, 0.06], impulse: 12, damage: 1 } });
    out.push({ family: 'wounded', variant: `knee-${side}`, description: `Bullet (12 N·s, front) into the ${L} knee (top of the shin) at ${WOUND_TIME} s; fall at balanceLost with injuredLeg${side.toUpperCase()}.`, pushes: [], wound: { part: `shin_${side}`, local: [0, 0.17, 0.06], impulse: 12 } });
    out.push({ family: 'wounded', variant: `thigh-${side}`, description: `Three bullets (12 N·s, front) through the ${L} thigh at ${WOUND_TIME}, 1.5 and 2 s (one does not bring it down); fall at balanceLost with injuredLeg${side.toUpperCase()}.`, pushes: [], wound: { part: `thigh_${side}`, local: [0, 0, 0.08], impulse: 12, damage: 1, again: [1.5, 2] } });
  }
  // knockouts: consciousness to 0 standing, falling, lying, and at each point of the staged side-sit descent (the injury
  // director's live update). Durations: the knockout point + about 7 s (KO.restWithin and the quiet window inside the run)
  const sit = { start: 'descend' as const, descendPreset: 'auto' as const };
  const kos: { variant: string; description: string; base: Partial<Spec>; ko: NonNullable<Spec['ko']>; duration: number }[] = [
    { variant: 'standing', description: 'Knocked out in quiet standing (fall started directly at consciousness 0).', base: { direct: true }, ko: { at: 'start' }, duration: 8 },
    { variant: 'falling', description: 'Pushed forward (150 N·s), knocked out 0.3 s after balanceLost, mid-fall.', base: { pushes: [{ part: 'spine_upper', impulse: [0, 0, 150] }] }, ko: { at: 0.3 }, duration: 9 },
    { variant: 'lying', description: 'Pushed backward (150 N·s), knocked out 0.5 s after the fall is at rest.', base: { pushes: [{ part: 'spine_upper', impulse: [0, 0, -150] }] }, ko: { at: 'rest', delay: 0.5 }, duration: 11 },
    { variant: 'descent-open', description: 'Voluntary descent at the defaults, knocked out 1 s in.', base: { direct: true, fall: { start: 'descend' } }, ko: { at: 1 }, duration: 9 },
    { variant: 'descent-wait', description: 'Staged side-sit descent after the balance sink, knocked out 0.2 s after the call (still in its wait: the balance holds the body).', base: { direct: true, sinkThen: 3.5, fall: sit }, ko: { at: 0.2 }, duration: 3.5 + 8 },
    { variant: 'descent-crouch', description: 'Staged side-sit descent, knocked out 1 s into the crouch.', base: { direct: true, sinkThen: 3.5, fall: sit }, ko: { at: 'crouch', delay: 1 }, duration: 3.5 + 10 },
    { variant: 'descent-hands', description: 'Staged side-sit descent, knocked out 0.3 s after the hands stage began.', base: { direct: true, sinkThen: 3.5, fall: sit }, ko: { at: 'hands', delay: 0.3 }, duration: 3.5 + 12 },
    { variant: 'descent-seated', description: 'Staged side-sit descent, knocked out 0.5 s after sitting down (propped on the planted arm).', base: { direct: true, sinkThen: 3.5, fall: sit }, ko: { at: 'seated', delay: 0.5 }, duration: 3.5 + 14 },
    { variant: 'descent-propped', description: 'Staged side-sit descent, knocked out 2 s after sitting down (leaning on the planted arm or lowering).', base: { direct: true, sinkThen: 3.5, fall: sit }, ko: { at: 'seated', delay: 2 }, duration: 3.5 + 16 },
    { variant: 'descent-lying', description: 'Staged side-sit descent, knocked out 0.5 s after it is at rest lying down.', base: { direct: true, sinkThen: 3.5, fall: sit }, ko: { at: 'rest', delay: 0.5 }, duration: 3.5 + 20 },
  ];
  for (const k of kos) out.push({ pushes: [], ...k.base, family: 'ko', variant: k.variant, description: `${k.description} Knockout checks only.`, ko: k.ko, duration: k.duration });
  // the same wounds with the director owning the fall (the viewer's path): what the user sees
  for (const w of out.filter((o) => o.family === 'wounded')) {
    out.push({ ...w, family: 'woundedDir', description: `${w.description} Director path: the InjuryDirector starts the fall itself (collapse 'falls').`, directorFall: true });
  }
  return out;
}

function scale(v: Vec3, k: number): Vec3 {
  return [v[0] * k, v[1] * k, v[2] * k];
}

export function buildPhase3Scenarios(modes: readonly FallMode[] = FALL_MODES): AfterStepScenario[] {
  const out: AfterStepScenario[] = [];
  for (const spec of fallSpecs()) for (const m of modes) if ((!spec.directorFall && !spec.ko) || m === 'protective') out.push(make(spec, m));
  return out;
}


