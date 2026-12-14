/**
 * The injury director's behaviour layers. Both read a shared InjuryBodyState that the director writes between
 * steps (the BehaviourDef is made per director, bound to its state: params cannot carry typed arrays).
 *
 *  - injuryCondition (PRIORITY.condition, whole body): scales torque and tone, never poses. Below the balance
 *    layer, so bodyBalanceB's feed-forward torque limits and its `weakness` follow it (balance2: weakness =
 *    strength × the legs' toneScale·torqueScale from below). Per limb: capability (a shot arm hangs, a shot leg
 *    carries less); globally: motor strength from blood loss / pain / consciousness; transients set on a hit:
 *    leg buckle (the struck leg's torque drops for ~0.5 s: it gives under the load), trunk give, neck yield (a
 *    stunned neck does not fight the snap: its drive is saturated anyway, see the head-hit measurements).
 *    All scales are exactly 1 for an unhurt character.
 *  - hitReaction (PRIORITY.reactionHigh): location-specific active responses, additive on the layers below
 *    (spine, neck, head, struck arm, guarding arms), never absolute poses. Up to SLOTS hits superpose, each with
 *    its own envelope (latency, minimum-jerk rise, hold, release), so repeated hits add up without resetting.
 *    The direction comes from the hit: the trunk turns with the moment of the impulse about the lumbar joint
 *    (r × d: a left-chest hit from the front turns the chest to the left, i.e. the struck shoulder back).
 */
import { writeJointDofs } from '../../anatomy.js';
import { defineBehaviour } from '../../params.js';
import type { RigInfo } from '../../../rig/types.js';
import { addJointDofs, upperJoints } from '../upperBody.js';
import { ZONES, type Zone } from './zones.js';

const DEG = Math.PI / 180;

/** Number of hits that superpose in the reaction layer. */
export const SLOTS = 4;
/** Floats per slot: 0 age (s, < 0 = idle), 1 intensity, 2 zone index, 3 side, 4..6 travel dir (chest rest), 7..9 moment dir r×d (chest rest). */
export const SLOT_K = 10;

/** S indices. */
export const S_STRENGTH = 0, S_CONSC = 1, S_NECK = 2, S_TRUNK = 3, S_BUCKLE_L = 4, S_BUCKLE_R = 5, S_STUN = 6;
/** Sustained guarding targets (written by the director from the open wounds; rad): trunk flexion, lateral bend (left +),
 *  and per arm how far an injured arm is held in against the body (0..1). */
export const S_GUARD_F = 7, S_GUARD_L = 8, S_ARM_IN_L = 9, S_ARM_IN_R = 10;
/** Leg looseness gate (0..1, written by the director): 1 while standing, 0 once a fall owns the body (bodyFall then holds
 *  each leg joint through its per-joint capability; a loose joint here would take that hold away, scales multiply). */
export const S_LEG_LOOSE = 11;
/** Leg lifted in the single-support stance (legGone with bodyBalanceB liftLeg), per leg (L, R): 1 lifted. */
export const S_LIFT_L = 12, S_LIFT_R = 13;
/** Share (0..1) of an ankle's structural looseness once its lifted foot is off the ground. */
export const S_LIFT_LOOSE = 14;

export class InjuryBodyState {
  /** Capability per limb (LIMB_*): 0..1. */
  readonly limb = new Float64Array(4).fill(1);
  /** Structural loss per joint slot (JOINT_SLOTS: limb × 3, proximal to distal), 0..1: nerve / bone damage. The
   *  condition layer makes the joint loose with it (no drive in any direction), on top of the limb-wide weakness; a leg
   *  joint only while standing (S_LEG_LOOSE). */
  readonly loose = new Float64Array(12);
  /** Scalars, see S_*. Transients (neck, trunk, buckles) decay inside the condition layer. */
  readonly S = new Float64Array(15);
  /** Capability per joint slot (JOINT_SLOTS), 0..1. */
  readonly joint = new Float64Array(12).fill(1);
  readonly slots = new Float64Array(SLOTS * SLOT_K);
  /** Next slot to overwrite when all are busy (oldest). */
  next = 0;
  constructor() {
    this.S[S_STRENGTH] = 1; this.S[S_CONSC] = 1;
    for (let i = 0; i < SLOTS; i++) this.slots[i * SLOT_K] = -1;
  }
  /** Start a reaction slot. dir / moment are unit vectors in the chest's rest axes. */
  trigger(intensity: number, zone: Zone, side: number, dir: ArrayLike<number>, moment: ArrayLike<number>): void {
    let k = -1;
    for (let i = 0; i < SLOTS; i++) if (this.slots[i * SLOT_K]! < 0) { k = i; break; }
    if (k < 0) { k = this.next; this.next = (this.next + 1) % SLOTS; }
    const o = k * SLOT_K, s = this.slots;
    s[o] = 0; s[o + 1] = intensity; s[o + 2] = ZONES.indexOf(zone); s[o + 3] = side;
    s[o + 4] = dir[0]!; s[o + 5] = dir[1]!; s[o + 6] = dir[2]!;
    s[o + 7] = moment[0]!; s[o + 8] = moment[1]!; s[o + 9] = moment[2]!;
  }
  reset(): void {
    this.limb.fill(1); this.joint.fill(1); this.loose.fill(0); this.S.fill(0); this.S[S_STRENGTH] = 1; this.S[S_CONSC] = 1;
    for (let i = 0; i < SLOTS; i++) this.slots[i * SLOT_K] = -1;
  }
}

// zone indices (module-local constants: see AUTHORING on imported numbers in hot code)
const Z = (z: Zone): number => ZONES.indexOf(z);
const Z_HEAD = Z('head'), Z_NECK = Z('neck'), Z_CHEST = Z('chest'), Z_UBACK = Z('upperBack'), Z_ABD = Z('abdomen'), Z_LBACK = Z('lowerBack');
const Z_PELVIS = Z('pelvis'), Z_BUTT = Z('buttock'), Z_SHOULDER = Z('shoulder'), Z_UARM = Z('upperArm'), Z_FARM = Z('forearm'), Z_HAND = Z('hand');
const Z_THIGH = Z('thigh'), Z_KNEE = Z('knee'), Z_SHIN = Z('shin'), Z_FOOT = Z('foot');

/** Joint indices per region, resolved once. */
/** Time constant of the leg looseness gate (s). */
const LEG_GATE_TAU = 0.1;

function legJoints(rig: RigInfo, side: 'l' | 'r'): Int32Array {
  return Int32Array.from(['hip', 'knee', 'ankle'].map((n) => rig.jointIndex(`${n}_${side}`)).filter((j) => j >= 0));
}
function armJoints(rig: RigInfo, side: 'l' | 'r'): Int32Array {
  return Int32Array.from(['clavicle', 'shoulder', 'elbow', 'wrist'].map((n) => rig.jointIndex(`${n}_${side}`)).filter((j) => j >= 0));
}
/** Joint slot (0..2 within the limb) of each joint in legJoints / armJoints order. */
function slotsOf(rig: RigInfo, side: 'l' | 'r', arm: boolean): Int32Array {
  const names = arm ? ['clavicle', 'shoulder', 'elbow', 'wrist'] : ['hip', 'knee', 'ankle'];
  const slot = arm ? [0, 0, 1, 2] : [0, 1, 2];
  return Int32Array.from(names.map((n, i) => (rig.jointIndex(`${n}_${side}`) >= 0 ? slot[i]! : -1)).filter((s) => s >= 0));
}

export function createInjuryConditionDef(state: InjuryBodyState) {
  return defineBehaviour({
    id: 'injuryCondition',
    doc: 'Injury condition: per-limb capability, motor strength and hit transients (leg buckle, trunk give, neck yield) as torque / tone scales. Bound to an InjuryDirector.',
    params: {
      buckleTau: { default: 0.3, min: 0.05, max: 3, unit: 's', doc: 'Decay time of the leg buckle after a leg hit.' },
      trunkTau: { default: 0.15, min: 0.02, max: 2, unit: 's', doc: 'Decay time of the trunk give after a torso hit.' },
      neckTau: { default: 0.4, min: 0.05, max: 3, unit: 's', doc: 'Decay time of the neck yield after a head hit (a stun holds it).' },
      buckleDepth: { default: 0.95, min: 0, max: 1, doc: 'Fraction of leg torque lost at full buckle.' },
    },
    create(params, rig: RigInfo) {
      const legs = [legJoints(rig, 'l'), legJoints(rig, 'r')] as const;
      const arms = [armJoints(rig, 'l'), armJoints(rig, 'r')] as const;
      const armSlots = [slotsOf(rig, 'l', true), slotsOf(rig, 'r', true)] as const;
      const legSlots = [slotsOf(rig, 'l', false), slotsOf(rig, 'r', false)] as const;
      // S_LEG_LOOSE, eased (LEG_GATE_TAU) so an ankle does not snap from loose to held when a fall starts. In a typed array:
      // a double in a mutated closure variable is boxed on every write
      const gate = new Float64Array(1);
      const LO = state.loose;
      const spine = Int32Array.from(['lumbar', 'thoracic'].map((n) => rig.jointIndex(n)).filter((j) => j >= 0));
      const neck = Int32Array.from(['neck', 'head'].map((n) => rig.jointIndex(n)).filter((j) => j >= 0));
      const S = state.S, L = state.limb;
      return {
        update(ctx) {
          const dt = ctx.dt, out = ctx.out;
          S[S_BUCKLE_L] = S[S_BUCKLE_L]! * Math.exp(-dt / params.buckleTau);
          S[S_BUCKLE_R] = S[S_BUCKLE_R]! * Math.exp(-dt / params.buckleTau);
          S[S_TRUNK] = S[S_TRUNK]! * Math.exp(-dt / params.trunkTau);
          S[S_NECK] = S[S_NECK]! * Math.exp(-dt / params.neckTau);
          const g = 0.3 + 0.7 * S[S_STRENGTH]!;
          const gt = S[S_LEG_LOOSE]!;
          const legGate = gt + (gate[0]! - gt) * Math.exp(-dt / LEG_GATE_TAU);
          gate[0] = legGate;
          for (let k = 0; k < 2; k++) {
            const cap = L[2 + k]!, b = S[S_BUCKLE_L + k]!;
            const ts = (0.35 + 0.65 * cap) * (1 - params.buckleDepth * b) * g;
            const tn = 1 - 0.85 * b;
            // legs: the limb-wide scale, and while standing (legGate) a structural loss makes the ankle loose (a broken
            // shin: the foot flops and the leg gives under load; the knee follows passively). Hip and knee keep the
            // limb-wide scale: a loose knee while
            // standing folds under the body and is then extended by the fall (measured: phase 3 woundedDir 56 -> 40/60,
            // head impacts and knee extension past the hand-over angle). Once a fall owns the body the gate closes:
            // bodyFall resists motion in an impaired joint with tone, which a zero here would take away (scales multiply);
            // it gets the per-joint capabilities from the director instead.
            const J = legs[k]!, JS = legSlots[k]!, ol = 6 + 3 * k;
            // lifted leg (single support): the ankle is held while the foot is still down (a loose ankle there lets the
            // body roll onto that side and the weight shift fails), S_LIFT_LOOSE of its looseness once the foot is up
            const lifted = S[S_LIFT_L + k]! > 0, fk = k === 0 ? ctx.sensors.footL : ctx.sensors.footR;
            const liftK = !lifted ? 1 : fk.contact ? 0 : S[S_LIFT_LOOSE]!;
            for (let i = 0; i < J.length; i++) {
              const j = J[i]!, sl = JS[i]!, lo = sl === 2 ? 1 - legGate * LO[ol + sl]! * liftK : 1;
              out.torqueScale[j] = ts * lo; out.toneScale[j] = tn * lo;
            }
            const ca = L[k]!;
            // arms per joint: a structural loss (nerve / bone) makes that joint loose on top of the limb-wide scale (a
            // forearm slash: the wrist hangs, shoulder and elbow keep working)
            const A = arms[k]!, AS = armSlots[k]!, oa = 3 * k;
            const tsa = (0.15 + 0.85 * ca) * g, tna = 0.3 + 0.7 * ca;
            for (let i = 0; i < A.length; i++) { const j = A[i]!, lo = 1 - LO[oa + AS[i]!]!; out.torqueScale[j] = tsa * lo; out.toneScale[j] = tna * lo; }
          }
          const tnT = 1 - 0.5 * S[S_TRUNK]!;
          for (let i = 0; i < spine.length; i++) { const j = spine[i]!; out.torqueScale[j] = g; out.toneScale[j] = tnT; }
          const ny = Math.max(S[S_NECK]!, 0.8 * S[S_STUN]!);
          const tnN = (1 - 0.9 * ny) * (0.4 + 0.6 * S[S_CONSC]!);
          for (let i = 0; i < neck.length; i++) { const j = neck[i]!; out.torqueScale[j] = g; out.toneScale[j] = tnN; }
          return 'running';
        },
      };
    },
  });
}

export function createHitReactionDef(state: InjuryBodyState) {
  return defineBehaviour({
    id: 'hitReaction',
    doc: 'Location-specific hit reactions (additive on the layers below), superposed per hit; bound to an InjuryDirector.',
    params: {
      latency: { default: 0.04, min: 0, max: 0.3, unit: 's', doc: 'Delay before the active response (the impulse itself acts at once).' },
      rise: { default: 0.15, min: 0.03, max: 1, unit: 's', doc: 'Minimum-jerk rise time.' },
      hold: { default: 0.2, min: 0, max: 2, unit: 's', doc: 'Hold at the peak.' },
      release: { default: 0.8, min: 0.1, max: 4, unit: 's', doc: 'Release back to the layers below.' },
      gain: { default: 1, min: 0, max: 2, doc: 'Scale on every reaction angle.' },
      legLatency: { default: 0.12, min: 0, max: 0.5, unit: 's', doc: 'Delay of the struck leg\'s withdrawal (the impulse moves it first).' },
      guardRate: { default: 0.6, min: 0.05, max: 10, unit: '1/s', doc: 'How fast the sustained guarding posture (hunch over a torso wound, injured arm held in) follows its target (fraction of the target per second).' },
      guard: { default: 1, min: 0, max: 2, doc: 'Scale on the sustained guarding posture.' },
    },
    create(params, rig: RigInfo) {
      const J = upperJoints(rig);
      const lumbar = rig.jointIndex('lumbar'), thoracic = rig.jointIndex('thoracic');
      const scratch = new Float32Array(rig.jointCount * 4);
      // accumulators: 0..2 lumbar, 3..5 thoracic, 6..8 neck, 9..11 head, 12..14 shoulder L, 15..17 shoulder R, 18 elbow L, 19 elbow R,
      // 20..21 hip flexion L/R, 22..23 knee flexion L/R, 24..25 ankle dorsiflexion L/R
      const A = new Float64Array(26);
      const legJ = [rig.jointIndex('hip_l'), rig.jointIndex('hip_r'), rig.jointIndex('knee_l'), rig.jointIndex('knee_r'), rig.jointIndex('ankle_l'), rig.jointIndex('ankle_r')];
      const D = new Float64Array(3);
      const slots = state.slots;
      const GV = new Float64Array(4); // ramped guard: trunk flexion, lateral bend, arm in L, arm in R
      return {
        update(ctx) {
          const dt = ctx.dt, out = ctx.out;
          A.fill(0);
          let any = false;
          for (let k = 0; k < SLOTS; k++) {
            const o = k * SLOT_K;
            let t = slots[o]!;
            if (t < 0) continue;
            t += dt; slots[o] = t;
            const tr = t - params.latency;
            let u = tr / params.rise; u = u < 0 ? 0 : u > 1 ? 1 : u;
            const rise = u * u * u * (10 - 15 * u + 6 * u * u);
            let v = (tr - params.rise - params.hold) / params.release; v = v < 0 ? 0 : v > 1 ? 1 : v;
            const rel = 1 - v * v * v * (10 - 15 * v + 6 * v * v);
            if (v >= 1) { slots[o] = -1; continue; }
            any = true;
            const w = rise * rel * slots[o + 1]! * params.gain * DEG;
            const zone = slots[o + 2]!, side = slots[o + 3]!;
            const dx = slots[o + 4]!, dz = slots[o + 6]!;
            const mx = slots[o + 7]!, my = slots[o + 8]!, mz = slots[o + 9]!;
            // trunk with the moment: flexion = +x, lateral bend (left +) = −z, rotation (left +) = +y; 40 % lumbar, 60 % thoracic.
            // Per zone: kf / kl / kr = gains on the moment (deg at unit moment), fold = flexion (+) / arch (−) regardless of it.
            let kf = 0, kl = 0, kr = 0, fold = 0;
            if (zone === Z_CHEST) { kf = 15; kl = 10; kr = 25; }
            else if (zone === Z_SHOULDER) { kf = 10; kl = 12; kr = 35; }
            else if (zone === Z_UBACK) { kl = 10; kr = 25; fold = -20; }
            else if (zone === Z_ABD) { kr = 8; kl = 4; fold = 22; }
            else if (zone === Z_LBACK) { kl = 6; kr = 6; fold = -15; }
            else if (zone === Z_BUTT) { kl = 4; kr = 4; fold = -8; }
            else if (zone === Z_PELVIS) { kl = 4; fold = 12; }
            else if (zone === Z_UARM || zone === Z_FARM || zone === Z_HAND) { kr = 10; kl = 4; }
            else if (zone === Z_THIGH || zone === Z_KNEE || zone === Z_SHIN || zone === Z_FOOT) { fold = 8; }
            else if (zone === Z_NECK) { fold = 6; }
            const f = (kf * mx + fold) * w, l = -kl * mz * w, r = kr * my * w;
            A[0] = A[0]! + 0.4 * f; A[1] = A[1]! + 0.4 * l; A[2] = A[2]! + 0.4 * r;
            A[3] = A[3]! + 0.6 * f; A[4] = A[4]! + 0.6 * l; A[5] = A[5]! + 0.6 * r;
            const legZone = zone === Z_THIGH || zone === Z_KNEE || zone === Z_SHIN || zone === Z_FOOT;
            // leg hits: the trunk leans away from the struck leg, over the good one (side +1 = left struck → bend right)
            if (legZone) { A[1] = A[1]! - 3 * side * w; A[4] = A[4]! - 4 * side * w; }
            // head: snap with the impulse (a front hit, travelling backward, extends)
            if (zone === Z_HEAD) {
              A[6] = A[6]! + 12 * dz * w; A[7] = A[7]! + 10 * dx * w;
              A[9] = A[9]! + 14 * dz * w; A[10] = A[10]! + 12 * dx * w;
            }
            // neck: a smaller snap, then the chin tucks and the shoulders come up around it (guarding the throat)
            if (zone === Z_NECK) {
              A[6] = A[6]! + (6 * dz + 18) * w; A[7] = A[7]! + 5 * dx * w;
              A[9] = A[9]! + (7 * dz + 8) * w; A[10] = A[10]! + 6 * dx * w;
              A[13] = A[13]! + 12 * w; A[16] = A[16]! + 12 * w; A[18] = A[18]! + 30 * w; A[19] = A[19]! + 30 * w;
            }
            // struck arm thrown along the travel; chest / shoulder hits throw the struck side's arm back
            if (zone === Z_UARM || zone === Z_FARM || zone === Z_HAND || zone === Z_SHOULDER || zone === Z_CHEST) {
              const s = side !== 0 ? side : my >= 0 ? 1 : -1; // midline chest: the side the moment turns back (rotation left = left shoulder back)
              const kk = s > 0 ? 12 : 15;
              const armGain = zone === Z_CHEST ? 0.6 : zone === Z_SHOULDER ? 1.3 : 1;
              A[kk] = A[kk]! + 40 * dz * w * armGain; // flexion with the forward component (a hit from the front throws it back)
              A[kk + 1] = A[kk + 1]! + 30 * dx * s * w * armGain; // abduction: out to its own side
            }
            // back hits: arms flung back and out (the startle with the arch), the body pitched forward into a stagger
            if (zone === Z_UBACK || zone === Z_LBACK) {
              const a = zone === Z_UBACK ? 1 : 0.6;
              A[12] = A[12]! - 25 * a * w; A[15] = A[15]! - 25 * a * w; A[13] = A[13]! + 15 * a * w; A[16] = A[16]! + 15 * a * w;
            }
            // legs (per leg: hip flexion, knee flexion, ankle dorsiflexion), delayed by legLatency (the impulse moves the leg first).
            // thigh: withdrawal, the knee gives under the buckle; knee: a deeper buckle; shin: the leg lifts (hip leads);
            // foot: the foot comes off the ground, toes pointed away from the floor (ankle plantarflexes).
            if (legZone || zone === Z_BUTT) {
              const k = side >= 0 ? 0 : 1;
              let ul = (t - params.legLatency) / params.rise; ul = ul < 0 ? 0 : ul > 1 ? 1 : ul;
              const wl = (ul * ul * ul * (10 - 15 * ul + 6 * ul * ul)) * rel * slots[o + 1]! * params.gain * DEG;
              let hp = 10, kn = 25, an = 12;
              if (zone === Z_KNEE) { hp = 5; kn = 40; an = 15; }
              else if (zone === Z_SHIN) { hp = 20; kn = 30; an = 10; }
              else if (zone === Z_FOOT) { hp = 18; kn = 30; an = -15; }
              else if (zone === Z_BUTT) { hp = -20; kn = 10; an = 4; } // buttock: the struck hip extends (glute flinch), the knee softens
              A[20 + k] = A[20 + k]! + hp * wl; A[22 + k] = A[22 + k]! + kn * wl; A[24 + k] = A[24 + k]! + an * wl;
            }
            // abdomen / pelvis: guard, both arms in (flexion, internal rotation, elbows bent); pelvis: the knees give too (a crouch)
            if (zone === Z_ABD || zone === Z_PELVIS) {
              A[12] = A[12]! + 25 * w; A[14] = A[14]! + 25 * w; A[15] = A[15]! + 25 * w; A[17] = A[17]! + 25 * w; A[18] = A[18]! + 60 * w; A[19] = A[19]! + 60 * w;
            }
            if (zone === Z_PELVIS) {
              for (let q = 0; q < 2; q++) { A[20 + q] = A[20 + q]! + 8 * w; A[22 + q] = A[22 + q]! + 14 * w; A[24 + q] = A[24 + q]! + 7 * w; }
            }
          }
          // sustained guarding: hunch over a torso wound and lean toward it, an injured arm held in against the body
          const gs = params.guardRate * dt;
          for (let q = 0; q < 4; q++) {
            const want = state.S[S_GUARD_F + q]! * params.guard, g = GV[q]!, lim = (q < 2 ? 0.25 : 1) * gs; // trunk: rad per s; arms: fraction per s
            GV[q] = want > g ? Math.min(want, g + lim) : Math.max(want, g - lim);
          }
          if (GV[0] !== 0 || GV[1] !== 0 || GV[2] !== 0 || GV[3] !== 0) {
            any = true;
            A[0] = A[0]! + 0.5 * GV[0]!; A[3] = A[3]! + 0.5 * GV[0]!;
            A[1] = A[1]! + 0.4 * GV[1]!; A[4] = A[4]! + 0.6 * GV[1]!;
            for (let q = 0; q < 2; q++) {
              const a = GV[2 + q]!, o = 12 + 3 * q;
              A[o] = A[o]! + 20 * DEG * a; A[o + 2] = A[o + 2]! + 30 * DEG * a; A[18 + q] = A[18 + q]! + 70 * DEG * a;
            }
          }
          if (!any) return 'running';
          // additive writes (only joints with a contribution)
          if (lumbar >= 0) { D[0] = A[0]!; D[1] = A[1]!; D[2] = A[2]!; addJointDofs(rig, ctx.below, out, scratch, lumbar, D); }
          if (thoracic >= 0) { D[0] = A[3]!; D[1] = A[4]!; D[2] = A[5]!; addJointDofs(rig, ctx.below, out, scratch, thoracic, D); }
          if (A[6] !== 0 || A[7] !== 0) {
            D[0] = A[6]!; D[1] = A[7]!; D[2] = A[8]!; addJointDofs(rig, ctx.below, out, scratch, J.neck, D);
            D[0] = A[9]!; D[1] = A[10]!; D[2] = A[11]!; addJointDofs(rig, ctx.below, out, scratch, J.head, D);
          }
          for (let k = 0; k < 2; k++) {
            const o = 12 + 3 * k;
            const sj = J.shoulder[k]!, ej = J.elbow[k]!;
            if (sj >= 0 && (A[o] !== 0 || A[o + 1] !== 0 || A[o + 2] !== 0)) { D[0] = A[o]!; D[1] = A[o + 1]!; D[2] = A[o + 2]!; addJointDofs(rig, ctx.below, out, scratch, sj, D); }
            if (ej >= 0 && A[18 + k] !== 0) { D[0] = A[18 + k]!; D[1] = 0; D[2] = 0; addJointDofs(rig, ctx.below, out, scratch, ej, D); }
          }
          for (let i = 0; i < 6; i++) {
            const j = legJ[i]!;
            if (j < 0 || A[20 + i] === 0) continue;
            D[0] = A[20 + i]!; D[1] = 0; D[2] = 0; addJointDofs(rig, ctx.below, out, scratch, j, D);
          }
          void writeJointDofs;
          return 'running';
        },
      };
    },
  });
}
