/**
 * Phase 4 scenarios (tag `phase4`): hit reactions, hand to wound, leg wounds, bleed-out stages, knockout,
 * instant kill, flesh wound. Each run: flat ground, bodyBalanceB with defaults, an InjuryDirector; the hits are
 * scripted; per-step tracks (joint angles measured from the part states, foot loads, hand-to-wound distance,
 * injury state, descent speeds, effective tone) and the director's events (marked `inj:<type>`) are recorded and
 * judged by judge.ts against targets.ts.
 */
import { FIXED_DT, STATE_STRIDE } from '../../../core/types.js';
import type { Vec3 } from '../../../core/types.js';
import { spineSplitOf } from '../../../rig/variants.js';
import { partPointToWorld, worldDirToPartRest } from '../../../behaviours/bodyFrame.js';
import { projectLegacy } from '../../../behaviours/bodySurface.js';
import { handContactPoint } from '../../../behaviours/ik/arm.js';
import { bodyBalanceB } from '../../../behaviours/library/balance2/index.js';
import { bodyBalance } from '../../../behaviours/library/balance/index.js';
import { armsCounterbalance } from '../../../behaviours/library/armsCounterbalance.js';
import { PRIORITY } from '../../../behaviours/index.js';
import { InjuryDirector, type InjuryConfig, type InjuryEvent } from '../../../behaviours/library/injury/index.js';
import { CharacterController } from '../../../behaviours/library/locomotion/index.js';
import type { HitKind } from '../../../behaviours/library/injury/zones.js';
import type { RigInfo } from '../../../rig/types.js';
import type { Character, World } from '../../../world/types.js';
import type { AfterStepScenario } from '../../runner.js';
import type { Recording, ScenarioContext } from '../../types.js';
import { metaAt0, setMeta } from '../kit.js';
import { flatTerrain } from '../terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../terrainSpawn.js';
import { ARTERIAL, BLEED, CLUTCH, LEG_GONE, WALK_BLEED, TWO_HAND, FLESH, FROM, HIT_TIME, HOLD_LONG, HOLD_STEP, INSTANT, KNOCKOUT, REACT, REACT_IMPULSES, REACT_PARTS, TORSO_OFFSET, travelOf, ZONE_CASES, ZONE_IMPULSE, type From } from './targets.js';
import { judge } from './judge.js';

export interface HitSpec {
  readonly t: number;
  readonly part: string;
  readonly from: From;
  readonly impulse: number;
  readonly kind: HitKind;
  readonly damage?: number;
  /** Lateral offset (m) of the entry point from the line of fire through the part centre (toward the character's left of that line). */
  readonly offset?: number;
  /** Aim point in the part's rest axes (m from its centre, projected to the surface) instead of the point facing the hit. */
  readonly local?: readonly [number, number, number];
  /** The zone the judge expects in the payload (default from part and direction). */
  readonly zone?: string;
  /** A shove, not a wound: the impulse goes to the physics only (no InjuryDirector.applyHit). */
  readonly push?: boolean;
}

export type Phase4Kind = 'react' | 'zone' | 'bleed' | 'knockout' | 'instant' | 'flesh' | 'repeat' | 'holdStep' | 'holdLong' | 'clutch' | 'arterial' | 'twoHand' | 'legGone' | 'walkBleed';

export interface Phase4Spec {
  readonly name: string;
  readonly kind: Phase4Kind;
  readonly description: string;
  readonly duration: number;
  readonly hits: readonly HitSpec[];
  readonly config?: Partial<InjuryConfig>;
  readonly label?: string;
  /** 'viewer': the playground's default character (bodyBalance A, armsCounterbalance 'natural') instead of bodyBalanceB alone. */
  readonly setup?: 'viewer' | 'viewerB' | 'walk';
  /** setup 'walk': walking velocity (m/s, +Z) the host commands throughout. */
  readonly walk?: number;
  /** kind 'twoHand': what is expected (see TWO_HAND). */
  readonly expect?: 'both' | 'single' | 'split' | 'gut' | 'busy' | 'fall';
  /** Host hands busy from t (s): [left, right]. */
  readonly busy?: { readonly t: number; readonly left: boolean; readonly right: boolean };
  /** kind 'arterial': whether the hit point should open an artery. */
  readonly expectArterial?: boolean;
  /** An arm wound held by the other hand: judged with HOLD_LONG.armPressureShareMin. */
  readonly armHold?: boolean;
}

/** Tracks recorded every step (after the physics step), in this order. */
export const JOINT_TRACKS = [
  'lumF', 'lumL', 'lumR', 'thoF', 'thoL', 'thoR', 'neckF', 'neckL', 'kneeL', 'kneeR', 'hipFL', 'hipFR', 'ankL', 'ankR', 'shFL', 'shFR', 'shAL', 'shAR',
] as const;

const directors = new WeakMap<World, InjuryDirector>();
const walkers = new WeakMap<World, CharacterController>();
/** The director of a world built by a phase 4 scenario (tests, viewers). */
export function directorOf(world: World): InjuryDirector | undefined { return directors.get(world); }

// ---- measurement helpers --------------------------------------------------------------------------------

const Q = new Float64Array(16);
/** Rotation vector (rad, rest/anatomical axes) of joint j: conj(A_parent)·A_child, A = q·conj(R0). Into out[0..2]. */
export function jointRotVec(rig: RigInfo, st: ArrayLike<number>, j: number, out: Float64Array): void {
  const c = rig.jointChild[j]!, p = rig.partParent[c]!, r0 = rig.partRestRotation;
  const A = (part: number, o: number): void => {
    const s = STATE_STRIDE * part, qx = st[s + 3]!, qy = st[s + 4]!, qz = st[s + 5]!, qw = st[s + 6]!;
    const bx = -r0[4 * part]!, by = -r0[4 * part + 1]!, bz = -r0[4 * part + 2]!, bw = r0[4 * part + 3]!;
    Q[o] = qw * bx + qx * bw + qy * bz - qz * by; Q[o + 1] = qw * by - qx * bz + qy * bw + qz * bx;
    Q[o + 2] = qw * bz + qx * by - qy * bx + qz * bw; Q[o + 3] = qw * bw - qx * bx - qy * by - qz * bz;
  };
  A(p, 0); A(c, 4);
  const ax = -Q[0]!, ay = -Q[1]!, az = -Q[2]!, aw = Q[3]!, bx = Q[4]!, by = Q[5]!, bz = Q[6]!, bw = Q[7]!;
  let x = aw * bx + ax * bw + ay * bz - az * by, y = aw * by - ax * bz + ay * bw + az * bx, z = aw * bz + ax * by - ay * bx + az * bw, w = aw * bw - ax * bx - ay * by - az * bz;
  if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
  const s = Math.sqrt(x * x + y * y + z * z);
  const k = s > 1e-9 ? (2 * Math.atan2(s, w)) / s : 2;
  out[0] = x * k; out[1] = y * k; out[2] = z * k;
}

const DEG = 180 / Math.PI;
const RV = new Float64Array(3);
const RV2 = new Float64Array(3);
/** split spine: add the follower joint's rotation vector to RV, so a track still measures the base's joint (the pair). No-op on a rig without the split. */
function addFollower(rig: RigInfo, st: ArrayLike<number>, name: string): void {
  if (!spineSplitOf(rig.def)) return;
  jointRotVec(rig, st, rig.jointIndex(name), RV2);
  RV[0] = RV[0]! + RV2[0]!; RV[1] = RV[1]! + RV2[1]!; RV[2] = RV[2]! + RV2[2]!;
}
function trackJoints(ctx: ScenarioContext): void {
  const c = ctx.character, rig = c.rig, st = c.sensors.states;
  const j = (n: string): number => rig.jointIndex(n);
  jointRotVec(rig, st, j('lumbar'), RV); addFollower(rig, st, 'lumbar_upper'); ctx.track('lumF', RV[0]! * DEG); ctx.track('lumL', -RV[2]! * DEG); ctx.track('lumR', RV[1]! * DEG);
  jointRotVec(rig, st, j('thoracic'), RV); addFollower(rig, st, 'thoracic_upper'); ctx.track('thoF', RV[0]! * DEG); ctx.track('thoL', -RV[2]! * DEG); ctx.track('thoR', RV[1]! * DEG);
  jointRotVec(rig, st, j('neck'), RV); ctx.track('neckF', RV[0]! * DEG); ctx.track('neckL', -RV[2]! * DEG);
  jointRotVec(rig, st, j('knee_l'), RV); ctx.track('kneeL', RV[0]! * DEG);
  jointRotVec(rig, st, j('knee_r'), RV); ctx.track('kneeR', RV[0]! * DEG);
  jointRotVec(rig, st, j('hip_l'), RV); ctx.track('hipFL', -RV[0]! * DEG);
  jointRotVec(rig, st, j('hip_r'), RV); ctx.track('hipFR', -RV[0]! * DEG);
  jointRotVec(rig, st, j('ankle_l'), RV); ctx.track('ankL', RV[0]! * DEG);
  jointRotVec(rig, st, j('ankle_r'), RV); ctx.track('ankR', RV[0]! * DEG);
  jointRotVec(rig, st, j('shoulder_l'), RV); ctx.track('shFL', -RV[0]! * DEG); ctx.track('shAL', RV[2]! * DEG);
  jointRotVec(rig, st, j('shoulder_r'), RV); ctx.track('shFR', -RV[0]! * DEG); ctx.track('shAR', -RV[2]! * DEG);
}

function partSpeed(st: ArrayLike<number>, p: number): number {
  const s = STATE_STRIDE * p;
  return Math.hypot(st[s + 7]!, st[s + 8]!, st[s + 9]!);
}

/** Flat payload of an injury event for the recording. */
function flat(e: InjuryEvent): Record<string, number | string | boolean> {
  const out: Record<string, number | string | boolean> = {};
  for (const [k, v] of Object.entries(e)) {
    if (k === 'type') continue;
    if (typeof v === 'number' || typeof v === 'string' || typeof v === 'boolean') out[k] = v;
    else if (Array.isArray(v)) v.forEach((x, i) => { if (typeof x === 'number') out[`${k}${i}`] = x; });
    else if (v && typeof v === 'object') for (const [k2, v2] of Object.entries(v)) if (typeof v2 === 'number' || typeof v2 === 'string' || typeof v2 === 'boolean') out[`${k}.${k2}`] = v2;
  }
  return out;
}

/**
 * World entry point of a scripted hit: the surface point facing the hit, shifted `offset` across the line of fire, and
 * the part it lands on. `part` is the base's part name; on the split spine a hit on 'spine_lower' / 'spine_upper' lands
 * where it lands on the two-segment body (bodySurface projectLegacy), on whichever half holds that point.
 */
function entryPoint(c: Character, partName: string, d: Vec3, offset: number, aim?: readonly number[]): { point: Vec3; part: string } {
  const rig = c.rig, st = c.sensors.states, part = rig.partIndex(partName);
  const sp = new Float64Array(3), n = new Float64Array(3), w = new Float64Array(3);
  if (aim) {
    const at = projectLegacy(rig, partName, aim, sp, n);
    partPointToWorld(rig, st, at, sp, w);
    return { point: [w[0]!, w[1]!, w[2]!], part: rig.partNames[at]! };
  }
  // front / back shots: shifted toward the character's left (+X); side shots: toward its front (+Z)
  const side = Math.abs(d[0]) > 0.5;
  const lx = side ? 0 : 1, lz = side ? 1 : 0;
  const wd = new Float64Array([-d[0] + (offset / 0.12) * lx, 0, -d[2] + (offset / 0.12) * lz]);
  const loc = new Float64Array(3);
  worldDirToPartRest(rig, st, part, wd, loc);
  // side shots: aim at the segment middle. projectToSurface is radial from the nearest point of a capsule's axis, so a
  // 1 m direction with a slight tilt of a near-vertical limb lands up to a cap away (upper arm: entry 1.322 vs 1.379 m,
  // zone shoulder instead of upperArm); a short vector keeps the direction with the axis point at the centre.
  if (side) { const l = Math.hypot(loc[0]!, loc[1]!, loc[2]!); if (l > 0) for (let i = 0; i < 3; i++) loc[i] = loc[i]! * 1e-3 / l; }
  const at = projectLegacy(rig, partName, loc, sp, n);
  partPointToWorld(rig, st, at, sp, w);
  return { point: [w[0]!, w[1]!, w[2]!], part: rig.partNames[at]! };
}

// ---- scenario factory -----------------------------------------------------------------------------------

export function makePhase4(spec: Phase4Spec): AfterStepScenario {
  const hitSteps = spec.hits.map((h) => Math.round(h.t / FIXED_DT));
  const HW = new Float64Array(3), HP = new Float64Array(3);
  const meta = {
    p4kind: spec.kind, label: spec.label ?? '', hits: JSON.stringify(spec.hits), config: JSON.stringify(spec.config ?? {}),
  };
  return {
    name: spec.name,
    description: spec.description,
    tags: ['phase4', spec.kind],
    duration: spec.duration,
    setup(world) {
      const terrain = flatTerrain(world);
      const c = spawnOnTerrain(world, terrain, { heading: 0 });
      if (spec.setup === 'viewer' || spec.setup === 'viewerB') {
        if (spec.setup === 'viewer') c.behaviours.start(bodyBalance); else c.behaviours.start(bodyBalanceB);
        c.behaviours.start(armsCounterbalance, { style: 'natural' } as never, { priority: PRIORITY.upperBody });
      } else c.behaviours.start(bodyBalanceB);
      holdSpawnPose(c);
      if (spec.setup === 'walk') {
        // the host walks the character; the director drives the controller's condition (strength, favour)
        const cc = new CharacterController(c);
        walkers.set(world, cc);
        directors.set(world, new InjuryDirector(c, { config: spec.config ?? {}, locomotion: cc }));
      } else directors.set(world, new InjuryDirector(c, { config: spec.config ?? {} }));
    },
    onStep(ctx) {
      if (ctx.step === 0) metaAt0(meta)(ctx);
      const dir = directors.get(ctx.world)!;
      const cc = walkers.get(ctx.world);
      if (cc) cc.setVelocity(0, ctx.step >= Math.round(0.5 / FIXED_DT) ? spec.walk ?? 0 : 0);
      for (let i = 0; i < spec.hits.length; i++) {
        if (ctx.step !== hitSteps[i]) continue;
        const h = spec.hits[i]!, c = ctx.character;
        const d = travelOf(h.from);
        const { point, part } = entryPoint(c, h.part, d, h.offset ?? 0, h.local);
        if (h.push) {
          c.applyImpulse(part, [d[0] * h.impulse, d[1] * h.impulse, d[2] * h.impulse], point);
          ctx.mark('p4push', { index: i, part: h.part, from: h.from, impulse: h.impulse });
          continue;
        }
        const w = dir.applyHit({ part, point, direction: d, impulse: h.impulse, kind: h.kind, ...(h.damage !== undefined ? { damage: h.damage } : {}) });
        ctx.mark('p4hit', { index: i, part: h.part, from: h.from, impulse: h.impulse, kind: h.kind, zone: w.zone, side: w.side, x: point[0], y: point[1], z: point[2], dx: d[0], dz: d[2] });
        if (i === 0) setMeta(ctx, { hitStep: ctx.step, zone: w.zone, side: w.side });
        // the hit's own events are drained by the next update: mark them then
      }
    },
    onAfterStep(ctx) {
      const dir = directors.get(ctx.world)!;
      const cc = walkers.get(ctx.world);
      if (cc) {
        cc.update();
        ctx.track('locoSpeed', cc.state.speed);
        ctx.track('locoMoving', cc.state.mode === 'moving' || cc.state.mode === 'stopping' || cc.state.mode === 'turning' ? 1 : 0);
        ctx.track('balRun', ctx.character.behaviours.layers.some((l) => l.behaviour === 'bodyBalanceB' && l.status === 'running') ? 1 : 0);
      }
      dir.update(FIXED_DT);
      for (const e of dir.events) ctx.mark(`inj:${e.type}`, flat(e));
      const c = ctx.character, rig = c.rig, st = c.sensors.states;
      trackJoints(ctx);
      ctx.track('loadL', c.sensors.footL.load); ctx.track('loadR', c.sensors.footR.load);
      ctx.track('contactL', c.sensors.footL.contact ? 1 : 0); ctx.track('contactR', c.sensors.footR.contact ? 1 : 0);
      if (spec.busy && ctx.step === Math.round(spec.busy.t / FIXED_DT)) dir.setHandsBusy(spec.busy.left, spec.busy.right);
      const held = dir.heldWound;
      const w = held >= 0 ? dir.wounds.find((x) => x.id === held) : undefined;
      if (w && dir.heldHand !== '') {
        dir.woundWorldPoint(w, HW);
        const side = dir.heldHand === 'right' ? 'right' : dir.heldHand === 'left' ? 'left' : null;
        if (side) {
          handContactPoint(rig, side, st, 0, HP);
          ctx.track('handWound', Math.hypot(HP[0]! - HW[0]!, HP[1]! - HW[1]!, HP[2]! - HW[2]!));
        } else if (dir.heldHand === 'both' && !dir.heldStacked) {
          // two hands side by side (armReach 'both': 7 cm each side of the wound): their midpoint covers it
          handContactPoint(rig, 'left', st, 0, HP);
          const lx = HP[0]!, ly = HP[1]!, lz = HP[2]!;
          handContactPoint(rig, 'right', st, 0, HP);
          ctx.track('handWound', Math.hypot(0.5 * (lx + HP[0]!) - HW[0]!, 0.5 * (ly + HP[1]!) - HW[1]!, 0.5 * (lz + HP[2]!) - HW[2]!));
        } else {
          // 'auto', or two hands stacked (the bottom one is on the wound): the nearer hand
          handContactPoint(rig, 'left', st, 0, HP);
          const a = Math.hypot(HP[0]! - HW[0]!, HP[1]! - HW[1]!, HP[2]! - HW[2]!);
          handContactPoint(rig, 'right', st, 0, HP);
          ctx.track('handWound', Math.min(a, Math.hypot(HP[0]! - HW[0]!, HP[1]! - HW[1]!, HP[2]! - HW[2]!)));
        }
      } else ctx.track('handWound', Number.NaN);
      ctx.track('pressure', w && w.pressure ? 1 : 0);
      ctx.track('pressHands', w ? w.pressureHands : 0);
      const w2 = dir.secondWound >= 0 ? dir.wounds.find((x) => x.id === dir.secondWound) : undefined;
      ctx.track('pressure2', w2 && w2.pressure ? 1 : 0);
      const m = dir.model;
      ctx.track('stage', m.stage); ctx.track('consc', m.consciousness); ctx.track('loss', m.bloodLoss); ctx.track('strength', m.strength);
      ctx.track('pelvisY', st[STATE_STRIDE * rig.pelvis + 1]!); ctx.track('headY', st[STATE_STRIDE * rig.head + 1]!);
      ctx.track('pelvisSpd', partSpeed(st, rig.pelvis)); ctx.track('headSpd', partSpeed(st, rig.head));
      ctx.track('comX', c.sensors.com[0]!); ctx.track('comZ', c.sensors.com[2]!);
      const sp = STATE_STRIDE * rig.partIndex(spec.hits[0]!.part);
      ctx.track('struckX', st[sp]!); ctx.track('struckZ', st[sp + 2]!);
      let tone = 0;
      const cf = c.control;
      for (let j = 0; j < rig.jointCount; j++) { const t = cf.tone[j]! * cf.toneScale[j]!; if (t > tone) tone = t; }
      ctx.track('maxTone', tone);
      let ms = 0;
      for (let p = 0; p < rig.partCount; p++) { const v = partSpeed(st, p); if (v > ms) ms = v; }
      ctx.track('bodySpeed', ms);
    },
    evaluate(rec: Recording) {
      return judge(rec, spec);
    },
  };
}

// ---- the suite ------------------------------------------------------------------------------------------

export function buildPhase4Specs(): Phase4Spec[] {
  const out: Phase4Spec[] = [];
  for (const p of REACT_PARTS) for (const from of FROM) for (const J of REACT_IMPULSES) {
    const torso = p.part.startsWith('spine');
    out.push({
      name: `p4-react-${p.label}-${from}-${J}`, kind: 'react', label: p.label,
      description: `${J} N·s ${p.kind} on ${p.part} from the ${from}${torso ? ` (${TORSO_OFFSET * 100} cm off centre)` : ''} at ${HIT_TIME} s: reaction direction and signature, hand to wound, leg load, events.`,
      duration: HIT_TIME + (p.label === 'thigh' ? REACT.thighAfter : REACT.after),
      hits: [{ t: HIT_TIME, part: p.part, from, impulse: J, kind: p.kind, ...(torso ? { offset: TORSO_OFFSET } : {}) }],
    });
  }
  for (const z of ZONE_CASES) for (const from of z.from) {
    out.push({
      name: `p4-zone-${z.label}-${from}`, kind: 'zone', label: z.label,
      description: `${z.impulse ?? ZONE_IMPULSE} N·s bullet on the ${z.label} (${z.part}) from the ${from}: the location's own reaction signature, hand to wound, events.`,
      duration: HIT_TIME + REACT.after,
      hits: [{ t: HIT_TIME, part: z.part, from, impulse: z.impulse ?? ZONE_IMPULSE, kind: 'bullet', zone: z.label, ...(z.local ? { local: z.local } : {}), ...(z.offset ? { offset: z.offset } : {}) }],
    });
  }
  out.push({
    name: 'p4-hold-while-stepping', kind: 'holdStep', label: 'abdomen',
    description: `${HOLD_STEP.woundImpulse} N·s abdomen wound, then a ${HOLD_STEP.push} N·s shove on the pelvis from the side (no wound) that makes the body step: pressure kept on.`,
    duration: HIT_TIME + HOLD_STEP.after,
    hits: [
      { t: HIT_TIME, part: 'spine_lower', from: 'front', impulse: HOLD_STEP.woundImpulse, kind: 'bullet', offset: TORSO_OFFSET },
      { t: HOLD_STEP.pushAt, part: 'pelvis', from: 'left', impulse: HOLD_STEP.push, kind: 'blunt', push: true },
    ],
  });
  for (const viewer of [false, true]) for (const [label, part] of [['thigh', 'thigh_l'], ['chest', 'spine_upper']] as const) {
    const torso = part.startsWith('spine');
    out.push({
      name: `p4-hold-long-${label}${viewer ? '-viewer' : ''}`, kind: 'holdLong', label,
      description: `${HOLD_LONG.impulse} N·s bullet on the ${label} from the front, then ${HOLD_LONG.after} s: the hand stays on the wound (or goes back) until the body goes down` +
        (viewer ? ' (the playground character: bodyBalance A, natural arms, timeScale 10).' : ' (timeScale 1: stays standing and conscious).'),
      duration: HIT_TIME + HOLD_LONG.after,
      hits: [{ t: HIT_TIME, part, from: 'front', impulse: HOLD_LONG.impulse, kind: 'bullet', ...(torso ? { offset: TORSO_OFFSET } : {}) }],
      ...(viewer ? { setup: 'viewer' as const, config: { timeScale: 10 } } : {}),
    });
  }
  // arm wounds (user: "move one hand over the wound on the opposite arm and hold it"): the other hand covers it
  for (const viewer of [false, true]) for (const part of ['upperarm_l', 'upperarm_r', 'forearm_l', 'forearm_r', 'hand_l', 'hand_r'] as const) {
    out.push({
      name: `p4-hold-arm-${part}${viewer ? '-viewer' : ''}`, kind: 'holdLong', label: part.split('_')[0]!, armHold: true,
      description: `${HOLD_LONG.armImpulse} N·s bullet on ${part} from the front, then ${HOLD_LONG.armAfter} s: the other hand covers the wound and stays` +
        (viewer ? ' (bodyBalanceB, natural arms, timeScale 10).' : '.'),
      duration: HIT_TIME + HOLD_LONG.armAfter,
      hits: [{ t: HIT_TIME, part, from: 'front', impulse: HOLD_LONG.armImpulse, kind: 'bullet', zone: part.startsWith('upper') ? 'upperArm' : part.startsWith('fore') ? 'forearm' : 'hand' }],
      ...(viewer ? { setup: 'viewerB' as const, config: { timeScale: 10 } } : {}),
    });
  }
  // two-hand holds
  {
    const T = TWO_HAND, torso = { offset: TORSO_OFFSET };
    const add = (name: string, expect: NonNullable<Phase4Spec['expect']>, description: string, hits: HitSpec[], extra: Partial<Phase4Spec> = {}): void => {
      out.push({ name: `p4-two-${name}`, kind: 'twoHand', label: name, expect, description, duration: HIT_TIME + T.after, hits, ...extra });
    };
    add('chest-heavy', 'both', `${T.heavy} N·s bullet on the chest (heavy bleed, midline): both hands, stacked; pressure held.`,
      [{ t: HIT_TIME, part: 'spine_upper', from: 'front', impulse: T.heavy, kind: 'bullet', ...torso }]);
    add('thigh-heavy', 'single', `${T.heavy} N·s bullet on the outer thigh (heavy, standing): one hand only (a second costs balance).`,
      [{ t: HIT_TIME, part: 'thigh_l', from: 'front', impulse: T.heavy, kind: 'bullet', local: [0.07, 0.06, 0] }]);
    add('split', 'split', `${T.light} N·s bullets on the abdomen and the chest: one hand on each.`,
      [{ t: HIT_TIME, part: 'spine_lower', from: 'front', impulse: T.light, kind: 'bullet', ...torso },
       { t: HIT_TIME + 0.4, part: 'spine_upper', from: 'front', impulse: T.light, kind: 'bullet', offset: -TORSO_OFFSET }]);
    add('gut-blunt', 'gut', `${T.gut} N·s blunt blow to the abdomen (no bleed): doubled over, both forearms across the belly, then it eases.`,
      [{ t: HIT_TIME, part: 'spine_lower', from: 'front', impulse: T.gut, kind: 'blunt', ...torso }]);
    add('chest-busy', 'busy', `${T.heavy} N·s chest bullet, both hands on it; at ${T.busyAt} s the left hand is needed (host handsBusy): the right keeps pressing.`,
      [{ t: HIT_TIME, part: 'spine_upper', from: 'front', impulse: T.heavy, kind: 'bullet', ...torso }], { busy: { t: T.busyAt, left: true, right: false } });
    add('chest-fall', 'fall', `${T.heavy} N·s chest bullet, then a ${T.shove} N·s shove that takes the balance: the hands leave the wound at balanceLost.`,
      [{ t: HIT_TIME, part: 'spine_upper', from: 'front', impulse: T.heavy, kind: 'bullet', ...torso },
       { t: T.shoveAt, part: 'pelvis', from: 'back', impulse: T.shove, kind: 'blunt', push: true }]);
  }
  // arterial or not, decided by where on the part the bullet lands
  for (const k of ARTERIAL.cases) {
    out.push({
      name: `p4-arterial-${k.label}`, kind: 'arterial', label: k.part.startsWith('neck') ? 'neck' : 'thigh', expectArterial: k.arterial,
      description: `${ARTERIAL.impulse} N·s bullet on ${k.part} at (${k.local.join(', ')}): ${k.arterial ? 'opens the artery (arterial class, non-clotting, urgent clamp)' : 'misses the artery'}` +
        (k.part === 'neck' ? `; timeScale ${ARTERIAL.timeScale}.` : '.'),
      duration: HIT_TIME + ARTERIAL.after,
      hits: [{ t: HIT_TIME, part: k.part, from: k.from, impulse: ARTERIAL.impulse, kind: 'bullet', local: [...k.local] as [number, number, number] }],
      ...(k.part === 'neck' ? { config: { timeScale: ARTERIAL.timeScale } } : {}),
    });
  }
  // blunt blows that do not bleed (user: "for blunt wound, after some time, removes the hand from wound")
  for (const [label, part, J] of [['thigh', 'thigh_r', 40], ['chest', 'spine_upper', 30]] as const) {
    out.push({
      name: `p4-clutch-blunt-${label}`, kind: 'clutch', label,
      description: `${J} N·s blunt blow on ${part} (a bruise: no bleed): the hand clutches it for the clutch time, then lets go and does not come back.`,
      duration: HIT_TIME + CLUTCH.after,
      hits: [{ t: HIT_TIME, part, from: 'front', impulse: J, kind: 'blunt', ...(part.startsWith('spine') ? { offset: TORSO_OFFSET } : {}) }],
    });
  }
  // the user's recording: 15 N·s abdomen, then 15 N·s chest 1.42 s later (viewer: balance B, natural arms, timeScale 10)
  for (const viewer of [false, true]) out.push({
    name: `p4-hold-two-torso${viewer ? '-viewer' : ''}`, kind: 'holdLong', label: 'abdomen',
    description: `${HOLD_LONG.twoImpulse} N·s bullet on the abdomen, then one on the chest ${HOLD_LONG.twoGap} s later: the hand settles on the worse bleeder and stays (no on/off cycling between the two)` +
      (viewer ? ' (bodyBalanceB, natural arms, timeScale 10, as in the user recording).' : '.'),
    duration: HIT_TIME + HOLD_LONG.after,
    hits: [
      { t: HIT_TIME, part: 'spine_lower', from: 'front', impulse: HOLD_LONG.twoImpulse, kind: 'bullet', offset: TORSO_OFFSET },
      { t: HIT_TIME + HOLD_LONG.twoGap, part: 'spine_upper', from: 'front', impulse: HOLD_LONG.twoImpulse, kind: 'bullet', offset: TORSO_OFFSET },
    ],
    ...(viewer ? { setup: 'viewerB' as const, config: { timeScale: 10 } } : {}),
  });
  for (const kind of ['blunt', 'blade', 'blast'] as const) {
    out.push({
      name: `p4-react-chest-front-25-${kind}`, kind: 'react', label: 'chest',
      description: `25 N·s ${kind} on the chest from the front, damage 0.5: the kind scales the reaction.`,
      duration: HIT_TIME + REACT.after, hits: [{ t: HIT_TIME, part: 'spine_upper', from: 'front', impulse: 25, kind, damage: 0.5, offset: TORSO_OFFSET }],
    });
  }
  out.push({
    name: 'p4-repeat-chest', kind: 'repeat', label: 'chest',
    description: 'Three 10 N·s bullets on the chest 0.25 s apart: the reaction accumulates (no reset).',
    duration: HIT_TIME + REACT.after,
    hits: [0, 0.25, 0.5].map((dt) => ({ t: HIT_TIME + dt, part: 'spine_upper', from: 'front' as const, impulse: 10, kind: 'bullet' as const, offset: TORSO_OFFSET })),
  });
  out.push({
    name: 'p4-bleed-thigh', kind: 'bleed', label: 'thigh',
    description: `Femoral-type thigh wound (damage ${BLEED.damage}, timeScale ${BLEED.timeScale}, pressure off): stages on the analytic timeline, slow descent, passive at the end.`,
    duration: HIT_TIME + BLEED.after,
    config: { timeScale: BLEED.timeScale, pressureFactor: 0 },
    hits: [{ t: HIT_TIME, part: BLEED.part, from: 'front', impulse: BLEED.impulse, kind: 'bullet', damage: BLEED.damage }],
  });
  out.push({
    name: 'p4-walk-bleed-thigh', kind: 'walkBleed', label: 'thigh', setup: 'walk', walk: WALK_BLEED.speed,
    description: `Walking at ${WALK_BLEED.speed} m/s; a femoral bullet (inner left thigh, damage ${WALK_BLEED.damage}, timeScale ${WALK_BLEED.timeScale}, pressure off): the director's strength slows the walk, stops it (bodyBalanceB takes over), the sink and the descent follow.`,
    duration: WALK_BLEED.hitAt + WALK_BLEED.after,
    config: { timeScale: WALK_BLEED.timeScale, pressureFactor: 0, pressureFactor2: 0 },
    hits: [{ t: WALK_BLEED.hitAt, part: 'thigh_l', from: 'front', impulse: WALK_BLEED.impulse, kind: 'bullet', damage: WALK_BLEED.damage, local: [-0.05, 0.03, 0.03], zone: 'thigh' }],
  });
  for (const side of ['l', 'r'] as const) {
    out.push({
      name: `p4-leggone-shin-${side}`, kind: 'legGone', label: 'shin',
      description: `${LEG_GONE.impulse} N·s bullet on the ${side === 'l' ? 'left' : 'right'} shin, damage ${LEG_GONE.damage} (leg capability 0): staggers on the other leg ${LEG_GONE.delayMin}–${LEG_GONE.delayMax} s (seeded), then a controlled descent.`,
      duration: HIT_TIME + LEG_GONE.after,
      hits: [{ t: HIT_TIME, part: `shin_${side}`, from: 'front', impulse: LEG_GONE.impulse, kind: 'bullet', damage: LEG_GONE.damage, zone: 'shin' }],
    });
    out.push({
      name: `p4-leggone-lift-shin-${side}`, kind: 'legGone', label: 'lift',
      description: `${LEG_GONE.liftImpulse} N·s bullet on the ${side === 'l' ? 'left' : 'right'} shin, damage ${LEG_GONE.damage} (leg capability 0, a light hit): the dead foot is lifted once the hit's transient has passed, the body stands on the good leg, then sets it down and descends.`,
      duration: HIT_TIME + LEG_GONE.after,
      hits: [{ t: HIT_TIME, part: `shin_${side}`, from: 'front', impulse: LEG_GONE.liftImpulse, kind: 'bullet', damage: LEG_GONE.damage, zone: 'shin' }],
    });
  }
  out.push({
    name: 'p4-knockout-head', kind: 'knockout', label: 'head',
    description: `${KNOCKOUT.impulse} N·s blunt on the head from the front: unconscious from the hit step, neck yields, goes passive.`,
    duration: HIT_TIME + KNOCKOUT.after, hits: [{ t: HIT_TIME, part: 'head', from: 'front', impulse: KNOCKOUT.impulse, kind: 'blunt' }],
  });
  out.push({
    name: 'p4-instant-head', kind: 'instant', label: 'head',
    description: `${INSTANT.impulse} N·s bullet to the head: dead at once, passive.`,
    duration: HIT_TIME + INSTANT.after, hits: [{ t: HIT_TIME, part: 'head', from: 'front', impulse: INSTANT.impulse, kind: 'bullet' }],
  });
  out.push({
    name: 'p4-flesh-hand', kind: 'flesh', label: 'hand',
    description: `${FLESH.impulse} N·s bullet through the left hand (timeScale ${FLESH.timeScale}): never past 'wounded'.`,
    duration: HIT_TIME + FLESH.after, config: { timeScale: FLESH.timeScale },
    hits: [{ t: HIT_TIME, part: FLESH.part, from: 'front', impulse: FLESH.impulse, kind: 'bullet' }],
  });
  return out;
}

export const PHASE4_SPECS: readonly Phase4Spec[] = buildPhase4Specs();
export const PHASE4_SCENARIOS: readonly AfterStepScenario[] = PHASE4_SPECS.map(makePhase4);
