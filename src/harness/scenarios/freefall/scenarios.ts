/**
 * Free-fall suite (tag `freefall`): long drops, walk-offs and spinning launches. Every scenario exists once per mode
 * (protective / limp / rigid / today, as in phase 3: `takeOver`).
 *
 * Set-up: the character stands with bodyBalanceB on a thin platform (a kinematic prop) whose top is `h` m above the ground.
 * At RELEASE_TIME the platform drops away (a trapdoor: the body is unsupported from that step on) and, for the walk-off and
 * launch families, every part is given the release velocity (a rigid-body velocity: v + ω × (r − com)). That is the
 * scenario's doing, not the behaviour's. The host then does what every host does: on `balanceLost` (bodyBalanceB gives up
 * 0.25 s after both feet left the ground: reason feetOffGround) it hands over (protective: startFall). A protective host
 * hands over again on a later balanceLost (after an air landing handed the body back to the balancer).
 *
 * Walk-offs are launches: the walking controller is not used. The body leaves a ledge `h` m high with its horizontal
 * walking velocity (1.4 or 3 m/s along its heading) and no rotation (a real walk-off adds some forward pitch from the
 * push-off of the trailing foot; not modelled).
 */
import { FIXED_DT, type Vec3 } from '../../../core/types.js';
import type { Character, World } from '../../../world/types.js';
import type { BodyId } from '../../../backend/types.js';
import { bodyBalanceB } from '../../../behaviours/library/balance2/index.js';
import type { Check, Recording, ScenarioContext } from '../../types.js';
import type { AfterStepScenario } from '../../runner.js';
import { at, markRigRoles, metaAt0, spawnStanding, stepScript, type StepAction } from '../kit.js';
import { flatTerrain, slopeGround, type Terrain } from '../terrain.js';
import { takeOver } from '../phase3/scenarios.js';
import { recoverFromAir } from '../../../behaviours/library/falls/index.js';
import type { FallMode } from '../phase3/targets.js';
import { freefallProbe } from './probe.js';
import { analyseFreefall, freefallChecks } from './judge.js';
import { DROP_HEIGHTS, FF_DURATION, FF_MODES, FF_SLOPE, RELEASE_TIME, type FfMode } from './targets.js';

export interface FfSpec {
  readonly family: string;
  readonly variant: string;
  readonly description: string;
  /** Sole-to-ground height at the release (m). */
  readonly h: number;
  readonly slope?: number;
  /** Heading (rad, 0 = +Z). */
  readonly heading?: number;
  /** Release velocity in the character frame (x = its left, y up, z forward), m/s. */
  readonly vel?: Vec3;
  /** Release angular velocity in the character frame (x = its left: + pitches forward; y up: + turns left; z forward: + rolls
   * toward its right), rad/s. */
  readonly spin?: Vec3;
}

const TERRAIN_OF = new Map<string, (w: World) => Terrain>();
const STUB_WORLD = { addStatic: () => 0 } as unknown as World;
const platforms = new WeakMap<World, { body: BodyId; parked: Vec3 | null }>();
const QI: [number, number, number, number] = [0, 0, 0, 1];

const cm = (h: number): string => String(Math.round(h * 100)).padStart(3, '0');

export function freefallSpecs(): FfSpec[] {
  const out: FfSpec[] = [];
  for (const h of DROP_HEIGHTS) {
    out.push({ family: 'drop', variant: `h${cm(h)}`, h, description: `Upright drop from ${h} m (trapdoor), flat ground.` });
  }
  for (const h of DROP_HEIGHTS) {
    out.push({ family: 'dropSlope', variant: `h${cm(h)}`, h, slope: FF_SLOPE, heading: Math.PI, description: `Upright drop from ${h} m (trapdoor) onto a ${FF_SLOPE} deg slope, facing downhill.` });
  }
  for (const h of [1, 3]) {
    for (const v of [1.4, 3]) {
      out.push({ family: 'walkoff', variant: `v${cm(v)}-h${cm(h)}`, h, vel: [0, 0, v], description: `Walk-off (launch, no walking controller): leaves a ${h} m ledge at ${v} m/s forward, no rotation.` });
    }
  }
  // spinning launches: 2 m up, thrown upward at 2 m/s with a spin about one axis
  const L = 2, up = 2;
  out.push({ family: 'spin', variant: 'pitch-fwd', h: L, vel: [0, up, 0.5], spin: [4, 0, 0], description: `Launch from ${L} m: ${up} m/s up, pitching forward at 4 rad/s.` });
  out.push({ family: 'spin', variant: 'pitch-back', h: L, vel: [0, up, -0.5], spin: [-4, 0, 0], description: `Launch from ${L} m: ${up} m/s up, pitching backward at 4 rad/s.` });
  out.push({ family: 'spin', variant: 'roll', h: L, vel: [-0.5, up, 0], spin: [0, 0, 4], description: `Launch from ${L} m: ${up} m/s up, rolling toward its right at 4 rad/s.` });
  out.push({ family: 'spin', variant: 'yaw', h: L, vel: [0, up, 0], spin: [0, 6, 0], description: `Launch from ${L} m: ${up} m/s up, turning about the vertical at 6 rad/s.` });
  return out;
}

/** World vector of a character-frame vector (x left, y up, z forward) at `heading`. */
function toWorld(v: Vec3, heading: number): Vec3 {
  const c = Math.cos(heading), s = Math.sin(heading);
  // the character's forward is (sin h, 0, cos h), its left (cos h, 0, -sin h)
  return [v[0] * c + v[2] * s, v[1], -v[0] * s + v[2] * c];
}

/** Keep a released platform parked 20 m under the ground (call every step after the release: a kinematic body keeps its
 *  velocity until moved again). */
export function parkPlatform(world: World): void {
  const p = platforms.get(world);
  if (p && p.parked) world.moveProp(p.body, p.parked, QI);
}

/** Release: the platform (a kinematic prop: bodies must not be removed while recording) drops 20 m in one step, straight
 *  down, away from the soles (it never pushes them); for launches set every part's velocity to v + ω × (r − com) and its
 *  angular velocity to ω. */
export function release(world: World, c: Character, spec: Pick<FfSpec, 'vel' | 'spin' | 'heading'>): void {
  const p = platforms.get(world);
  if (p && !p.parked) {
    p.parked = [0, -20, 0];
    world.moveProp(p.body, p.parked, QI);
  }
  if (!spec.vel && !spec.spin) return;
  const hd = spec.heading ?? 0;
  const v = toWorld(spec.vel ?? [0, 0, 0], hd), w = toWorld(spec.spin ?? [0, 0, 0], hd);
  const st = c.sensors.states, com = c.sensors.com;
  for (let i = 0; i < c.rig.partCount; i++) {
    const o = i * 13, rx = st[o]! - com[0]!, ry = st[o + 1]! - com[1]!, rz = st[o + 2]! - com[2]!;
    const lin: Vec3 = [v[0] + w[1] * rz - w[2] * ry, v[1] + w[2] * rx - w[0] * rz, v[2] + w[0] * ry - w[1] * rx];
    world.backend.setBodyVelocity(c.bodies[i]!, lin, w);
    world.backend.wake(c.bodies[i]!);
  }
}

/** Set up the platform scene: ground (flat or slope), a 0.8 x 0.8 x 0.1 m kinematic platform `h` above it, the character
 *  standing on it. */
export function setupPlatform(world: World, spec: Pick<FfSpec, 'h' | 'slope' | 'heading'>): { terrain: Terrain; character: Character } {
  const terrain = spec.slope ? slopeGround(world, spec.slope) : flatTerrain(world);
  const g = terrain.heightAt(0, 0);
  const top = g + spec.h;
  platforms.set(world, { body: world.addProp({ name: 'platform', shape: { kind: 'box', halfExtents: [0.4, 0.05, 0.4] }, position: [0, top - 0.05, 0], friction: 0.9, mass: 100, kinematic: true }), parked: null });
  const character = spawnStanding(world, { position: [0, top + 0.002, 0], heading: spec.heading ?? 0 });
  return { terrain, character };
}

function make(spec: FfSpec, mode: FfMode): AfterStepScenario {
  const name = `ff-${spec.family}-${spec.variant}@${mode}`;
  const terrainFn = (w: World): Terrain => (spec.slope ? slopeGround(w, spec.slope) : flatTerrain(w));
  TERRAIN_OF.set(name, terrainFn);
  const meta = { fffamily: spec.family, ffvariant: spec.variant, mode, h: spec.h, spin: spec.spin ? 1 : 0, speed: spec.vel ? Math.hypot(spec.vel[0], spec.vel[2]) : 0 };
  const state = new WeakMap<World, { taken: number }>();
  const handover: StepAction = (ctx: ScenarioContext) => {
    let s = state.get(ctx.world);
    if (!s) { s = { taken: 0 }; state.set(ctx.world, s); }
    const c = ctx.character;
    // a small landing that stood back up: back to balance (protective, airRecover)
    if (mode === 'protective' && recoverFromAir(c)) ctx.mark('airRecovered', {});
    if (s.taken > 0 && mode !== 'protective') return;
    if (c.behaviours.layers.some((l) => l.behaviour === 'bodyFall' && l.status === 'running')) return;
    if (!c.behaviours.events.some((e) => e.type === 'balanceLost')) return;
    if (s.taken === 0) ctx.mark('fallStart', { cause: 'balanceLost' });
    else ctx.mark('fallAgain', { n: s.taken });
    s.taken++;
    takeOver(c, mode as FallMode, false, { airRecover: true });
  };
  return {
    name,
    description: `${spec.description} [${mode}]`,
    tags: ['freefall', `ff-${spec.family}`, `mode-${mode}`],
    duration: FF_DURATION,
    setup(world) {
      const { character } = setupPlatform(world, spec);
      character.behaviours.start(bodyBalanceB);
    },
    onStep: stepScript(metaAt0(meta), at(0, markRigRoles), at(RELEASE_TIME, (ctx) => {
      release(ctx.world, ctx.character, spec);
      ctx.mark('release', { h: spec.h });
    }), (ctx) => { if (ctx.step > Math.round(RELEASE_TIME / FIXED_DT)) parkPlatform(ctx.world); }, handover),
    onAfterStep: (ctx) => freefallProbe(ctx, Math.round(RELEASE_TIME / FIXED_DT)),
    evaluate(rec: Recording): readonly Check[] {
      return freefallChecks(rec, analyseFreefall(rec, terrainFn(STUB_WORLD).heightAt), spec);
    },
  };
}

/** Terrain height function of a free-fall recording (analytic), for the judge outside `evaluate`. */
export function freefallHeightAt(scenario: string): (x: number, z: number) => number {
  const f = TERRAIN_OF.get(scenario);
  return f ? f(STUB_WORLD).heightAt : () => 0;
}

export function freefallSpecOf(scenario: string): FfSpec | undefined {
  const m = /^ff-([^-]+)-(.+)@(\w+)$/.exec(scenario);
  return m ? freefallSpecs().find((s) => s.family === m[1] && s.variant === m[2]) : undefined;
}

export function buildFreefallScenarios(modes: readonly FfMode[] = FF_MODES): AfterStepScenario[] {
  const out: AfterStepScenario[] = [];
  for (const spec of freefallSpecs()) for (const m of modes) out.push(make(spec, m));
  return out;
}
