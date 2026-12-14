/**
 * Scenario authoring kit: the things nearly every scenario does.
 *
 *   const script = stepScript(
 *     pushAt(1.0, 'chest', [0, 0, 60]),
 *     between(2, 3, (ctx) => ctx.track('probe', ctx.character.sensors.comHeight)),
 *   );
 *   export const scenario: Scenario = { ..., onStep: script, ... };
 *
 * Timed actions are STATELESS functions of `ctx.step`, so a scenario object can be
 * reused for any number of seeds/runs.
 */
import { FIXED_DT } from '../../core/types.js';
import type { Vec3 } from '../../core/types.js';
import { applyTrunkImpulse } from '../../rig/variants.js';
import type { BodyId } from '../../backend/types.js';
import { relax } from '../../behaviours/index.js';
import type { BehaviourDef } from '../../behaviours/types.js';
import { META_MARK } from '../recorder.js';
import type { Character, SpawnOptions, World } from '../../world/types.js';
import type { Recording, ScenarioContext } from '../types.js';

/** Something to run from `Scenario.onStep`. */
export type StepAction = (ctx: ScenarioContext) => void;

export interface GroundOptions {
  /** Half size in X and Z (m). Default 50. */
  readonly halfSize?: number;
  readonly friction?: number;
  /** Surface height (m). Default 0. */
  readonly height?: number;
}

/** Add a large flat static ground whose top surface is at y = `height` (default 0). */
export function flatGround(world: World, options: GroundOptions = {}): BodyId {
  const half = options.halfSize ?? 50;
  const top = options.height ?? 0;
  const thickness = 0.5;
  return world.addStatic({
    name: 'ground',
    shape: { kind: 'box', halfExtents: [half, thickness, half] },
    position: [0, top - thickness, 0],
    friction: options.friction ?? 0.9,
  });
}

export interface StandingOptions extends Omit<SpawnOptions, 'position'> {
  /** Point between the feet. Default (0, 0, 0). */
  readonly position?: Vec3;
}

/** Spawn a character in its rest pose, standing on `position` (default the origin). */
export function spawnStanding(world: World, options: StandingOptions = {}): Character {
  return world.spawnCharacter({ position: [0, 0, 0], ...options });
}

/** Step index at which simulation time `time` occurs. */
export function stepOfTime(time: number): number {
  return Math.round(time / FIXED_DT);
}

/** Run `fn` once, on the step at `time` (seconds). */
export function at(time: number, fn: StepAction): StepAction {
  const target = stepOfTime(time);
  return (ctx) => {
    if (ctx.step === target) fn(ctx);
  };
}

/** Run `fn` on every step with `t0 <= time < t1`. */
export function between(t0: number, t1: number, fn: StepAction): StepAction {
  const a = stepOfTime(t0);
  const b = stepOfTime(t1);
  return (ctx) => {
    if (ctx.step >= a && ctx.step < b) fn(ctx);
  };
}

/**
 * Apply an impulse (N·s) to a part of character 0 at `time`, and leave a `push`
 * marker (with part, magnitude and direction) on the timeline.
 */
export function pushAt(time: number, part: number | string, impulse: Vec3, worldPoint?: Vec3): StepAction {
  return at(time, (ctx) => {
    if (worldPoint === undefined) applyTrunkImpulse(ctx.character, part, impulse); else ctx.character.applyImpulse(part, impulse, worldPoint);
    ctx.mark('push', {
      part: String(part),
      magnitude: Math.hypot(impulse[0], impulse[1], impulse[2]),
      x: impulse[0],
      y: impulse[1],
      z: impulse[2],
    });
  });
}

/** Combine actions into one `onStep`. */
export function stepScript(...actions: readonly StepAction[]): StepAction {
  return (ctx) => {
    for (const a of actions) a(ctx);
  };
}

/** Set `Recording.meta` entries (scenario parameters etc.) through the unchanged ScenarioContext (reserved `meta` mark). */
export function setMeta(ctx: ScenarioContext, values: Readonly<Record<string, number | string | boolean>>): void {
  ctx.mark(META_MARK, values);
}

/** `StepAction` that records meta at the first step. */
export function metaAt0(values: Readonly<Record<string, number | string | boolean>>): StepAction {
  return at(0, (ctx) => setMeta(ctx, values));
}

const LIMP_PARAMS = { relaxation: 1, upperPeriod: 0, lowerPeriod: 0, persist: true } as const;

/**
 * All muscles off, using the behaviour library's `relax` (relaxation 1, no ramp, persistent,
 * no fade-in). The muscle system switches motors off below an effective tone of 1e-3, leaving
 * only passive joint friction, so a perfectly symmetric limp body can stay balanced on its
 * feet: pair it with a small nudge (see `LIMP_NUDGE`).
 */
export function goLimp(character: Character): void {
  character.behaviours.start(relax, LIMP_PARAMS, { fadeIn: 0 });
}

/** The nudge the spike used to topple a limp body: 2 N·s forward at the chest. */
export const LIMP_NUDGE: Vec3 = [0, 0, 2];

/**
 * Hold the rest pose at a constant muscle tone read from a mutable box, so the tone can be
 * changed at any time without restarting the layer (live sandbox slider, tone sweeps).
 * Uses only the BehaviourDef contract (works on any World).
 */
export function createToneController(initial = 1): { readonly def: BehaviourDef; tone: number } {
  const state = { tone: initial };
  const def: BehaviourDef = {
    id: 'harness.tone',
    doc: 'Scenario helper: rest pose held at a mutable constant tone on every joint.',
    params: {},
    create: (_p, rig) => {
      const rest = new Float32Array(rig.jointCount * 4);
      for (let j = 0; j < rig.jointCount; j++) rest[j * 4 + 3] = 1;
      return {
        update(ctx) {
          const out = ctx.out;
          out.pose.set(rest);
          out.poseWeight.fill(1);
          out.tone.fill(state.tone);
          out.toneWeight.fill(1);
          return 'running';
        },
      };
    },
  };
  return {
    def,
    get tone() {
      return state.tone;
    },
    set tone(v: number) {
      state.tone = v;
    },
  };
}

/** Hold the rest pose at a fixed `tone` (0 = limp, 1 = nominal) on every joint of `character`. */
export function holdTone(character: Character, tone: number): void {
  const c = createToneController(tone);
  character.behaviours.start(c.def, {}, { fadeIn: 0 });
}

/**
 * Per-step extra tracks for every character other than 0 (tracks are for character 0 only
 * in the Recording contract): `c<k>.comHeight`, `.uprightness`, `.maxPartSpeed`,
 * `.maxJointSeparation`, `.maxLimitViolationDeg`. `sanityChecks` checks them automatically.
 */
export const trackOtherCharacters: StepAction = (ctx) => {
  const chars = ctx.world.characters;
  for (let k = 1; k < chars.length; k++) {
    const c = chars[k]!;
    const d = c.diagnostics();
    const s = c.sensors;
    ctx.track(`c${k}.comHeight`, s.comHeight);
    ctx.track(`c${k}.uprightness`, s.uprightness);
    ctx.track(`c${k}.maxPartSpeed`, s.maxPartSpeed);
    ctx.track(`c${k}.maxJointSeparation`, d.hasNaN ? Number.NaN : d.maxJointSeparation);
    ctx.track(`c${k}.maxLimitViolationDeg`, d.maxLimitViolationDeg);
  }
};

/** Names of the rig's role parts, written to a `rig` marker so that `evaluate` (which only sees the recording) can find them. */
export function markRigRoles(ctx: ScenarioContext): void {
  const rig = ctx.character.rig;
  ctx.mark('rig', {
    pelvis: rig.partNames[rig.pelvis] ?? '',
    chest: rig.partNames[rig.chest] ?? '',
    head: rig.partNames[rig.head] ?? '',
    footL: rig.partNames[rig.footL] ?? '',
    footR: rig.partNames[rig.footR] ?? '',
    handL: rig.partNames[rig.handL] ?? '',
    handR: rig.partNames[rig.handR] ?? '',
  });
}

export interface RigRoleNames {
  readonly pelvis: string;
  readonly chest: string;
  readonly head: string;
  readonly footL: string;
  readonly footR: string;
}

/** Role part names from the `rig` marker (see `markRigRoles`); falls back to name patterns for character 0. */
export function rigRolesOf(rec: Recording): RigRoleNames {
  const ev = rec.events.find((e) => e.type === 'rig' && e.data);
  const d = ev?.data;
  if (d && typeof d.footL === 'string' && d.footL !== '') {
    return { pelvis: String(d.pelvis), chest: String(d.chest), head: String(d.head), footL: String(d.footL), footR: String(d.footR) };
  }
  const find = (re: RegExp): string => {
    const b = rec.bodies.find((x) => x.character === 0 && re.test(x.name));
    if (!b) throw new Error(`rigRolesOf: no rig marker in the recording and no character-0 body matching ${re}`);
    return b.name;
  };
  return { pelvis: find(/pelvis|hips/i), chest: find(/chest|torso/i), head: find(/head/i), footL: find(/foot.*_?l$|l.*foot/i), footR: find(/foot.*_?r$|r.*foot/i) };
}


/**
 * Tone-only override layer: writes a constant muscle tone on every joint and NO pose, so a
 * running behaviour (e.g. bodyBalance) keeps controlling the pose while the tone is forced.
 * Start it as the top layer and switch it with `setWeight` (0 = transparent, 1 = tone applies).
 */
export function createToneOverride(initial = 1): { readonly def: BehaviourDef; tone: number } {
  const state = { tone: initial };
  const def: BehaviourDef = {
    id: 'harness.toneOverride',
    doc: 'Sandbox helper: forces a constant muscle tone on every joint, leaving the pose to the layers below.',
    params: {},
    create: () => ({
      update(ctx) {
        ctx.out.poseWeight.fill(0);
        ctx.out.tone.fill(state.tone);
        ctx.out.toneWeight.fill(1);
        return 'running';
      },
    }),
  };
  return {
    def,
    get tone() {
      return state.tone;
    },
    set tone(v: number) {
      state.tone = v;
    },
  };
}
