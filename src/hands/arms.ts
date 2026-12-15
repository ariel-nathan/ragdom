/**
 * Arm layers of the hands module.
 *
 * armBrace (public behaviour): when the body is falling or staggering toward a wall or object within reach, put a hand
 * flat on it and push with yielding arm stiffness.
 *   - Threat: the capture point outside the support (sensors.stabilityMargin < `triggerMargin`) with the COM moving
 *     faster than `minSpeed` horizontally, or the live param `armed` (a host hook, e.g. Hands' stagger hook); never while
 *     the body is already low (uprightness < 0.5).
 *   - Detection: from each shoulder (the shoulder joint centre, read from the rig), two rays along the horizontal fall
 *     direction (COM velocity, else sensors.fallDirection): level and 20 deg down, up to arm length + `reach`. A hit on a
 *     surface facing the body (normal · direction < -0.5) that is not floor (normal y < 0.7) is a brace point.
 *   - Brace: the arm IK (ik/arm.ts) puts the palm on the point, palm facing the surface, fingers up, the hand centre aimed
 *     `push` m inside the surface: the arm is a spring against the wall (tone `tone`, damping ratio `damping`), so the
 *     contact force is set by the muscles, never by a constraint. Before contact the point stays fixed in the world. After
 *     contact the brace absorbs instead of springing back: the target follows the hand, aimed inside the surface only in
 *     proportion to the COM speed toward the surface (full `push` at 0.5 m/s, none at rest), so a stopped body leans on
 *     a holding arm and is not shoved away from the wall.
 *   - Release: no threat for `releaseTime` s (after at least `minHold` s), the COM moving away from the surface faster than
 *     0.25 m/s after contact (the fall has been stopped; holding on would pull), or the body going down (uprightness < 0.3):
 *     the arm fades back into the layers below over 0.4 s.
 *   Events: brace {hand, distance}, braceContact {hand}, braceRelease {hand}. Region: arm_l, arm_r (only the bracing arm
 *   gets weight). Recommended priority PRIORITY.upperBodyHigh (20). Allocation-free per step.
 *
 * handArms (internal, driven by Hands through a shared HandArmsCommand): per arm 'reach' (IK to a world point with an
 * optional palm normal, used for catching edges and direct grabs) or 'hold' (keep the arm's joint shape captured when the
 * hand was attached, as springs at the hold tone: a hanging body swings on compliant arms).
 */
import { STATE_STRIDE } from '../core/types.js';
import type { QueryHit } from '../backend/types.js';
import type { RigInfo } from '../rig/types.js';
import { armChain, createArmIKResult, solveArmIKInto, type ArmChain, type ArmIKOptions } from '../behaviours/ik/arm.js';
import { partRestToWorld } from '../behaviours/bodyFrame.js';
import { defineBehaviour } from '../behaviours/params.js';
import { conjInto, mulInto, normalizeAt, slerpInto } from '../behaviours/quat.js';
import { rigCache } from '../behaviours/rigCache.js';
import type { BehaviourContext, ControlFrame } from '../behaviours/types.js';

const SIDES = ['left', 'right'] as const;
const DOWN20_C = Math.cos((20 * Math.PI) / 180), DOWN20_S = Math.sin((20 * Math.PI) / 180);

/** Per-arm geometry shared by both layers. */
export interface ArmGeo {
  readonly chain: ArmChain;
  readonly joints: Int32Array; // clavicle, shoulder, elbow, wrist
  readonly clavPart: number;
  readonly hand: number;
  /** Shoulder joint centre in rest space. */
  readonly shoulderRest: Float64Array;
  readonly length: number;
  readonly handRadius: number;
}

export function armGeometry(rig: RigInfo): readonly [ArmGeo, ArmGeo] {
  const cache = rigCache(rig);
  const mk = (side: 'left' | 'right'): ArmGeo => {
    const ch = armChain(rig, side);
    const shape = rig.def.parts[ch.hand]!.shape;
    const r = shape.kind === 'capsule' ? shape.radius : 0.035;
    return {
      chain: ch,
      joints: Int32Array.of(ch.clavicle, ch.shoulder, ch.elbow, ch.wrist),
      clavPart: rig.jointChild[ch.clavicle]!,
      hand: ch.hand,
      shoulderRest: cache.anchor.slice(3 * ch.shoulder, 3 * ch.shoulder + 3),
      length: ch.upperLength + ch.reachLength,
      handRadius: r,
    };
  };
  return [mk('left'), mk('right')];
}

/** Shoulder joint centre (world) of an arm from part states. */
export function shoulderWorld(rig: RigInfo, g: ArmGeo, states: ArrayLike<number>, out: Float64Array): Float64Array {
  partRestToWorld(rig, states, g.clavPart, g.shoulderRest, out);
  return out;
}

function writeArm(out: ControlFrame, g: ArmGeo, w: number, tone: number, damping: number, wristTone = tone): void {
  for (let k = 0; k < 4; k++) {
    const j = g.joints[k]!;
    out.poseWeight[j] = w;
    out.tone[j] = k === 3 ? wristTone : tone;
    out.toneWeight[j] = w;
    out.dampingRatio[j] = damping;
  }
}

// ---- armBrace ---------------------------------------------------------------------------------------------------

const BRACE_TILT = (35 * Math.PI) / 180;
const TILT_C = Math.cos(BRACE_TILT), TILT_S = Math.sin(BRACE_TILT);
/** Weight of world-up against the arm's direction along the surface when choosing the brace fingers direction. */
const FINGER_UP = 0.6;

export const armBrace = defineBehaviour({
  id: 'armBrace',
  doc: 'Brace a hand flat on a wall or object within reach in the direction the body is falling or staggering (raycasts from the shoulders), pushing with yielding arm stiffness. Emits brace / braceContact / braceRelease.',
  params: {
    hand: { default: 'auto', options: ['auto', 'left', 'right', 'both'], doc: "Which hand may brace: 'auto' = every hand whose rays find a surface, except one whose shoulder trails the fall direction by more than 30 deg; 'both' = both whenever either finds one (the other aims at the same surface)." },
    reach: { default: 0.25, min: 0, max: 1, unit: 'm', doc: 'Detection range beyond the arm length (the body is moving toward the surface).' },
    minReach: { default: 0.4, min: 0, max: 1, doc: 'Ignore surfaces nearer the shoulder than this fraction of the arm length: the body is already against them, and folding the arm onto them twisted the wrist past its limits.' },
    triggerMargin: { default: -0.01, min: -0.3, max: 0.1, unit: 'm', doc: 'Brace when the stability margin (capture point to the support edge) drops below this.' },
    minSpeed: { default: 0.3, min: 0, max: 3, unit: 'm/s', doc: 'and the COM moves at least this fast horizontally.' },
    armed: { default: false, doc: 'Live host hook: treat the body as threatened regardless of the margin (e.g. while the balancer staggers).' },
    tone: { default: 0.7, min: 0.1, max: 4, doc: 'Arm tone while bracing (yielding: the arm gives and pushes back like a spring).' },
    damping: { default: 1.6, min: 0.3, max: 4, doc: 'Damping ratio of the arm drives while bracing.' },
    wristTone: { default: 3, min: 0.1, max: 6, doc: 'Wrist tone while bracing: the flat hand carries body weight with the wrist already extended, so it is held stiffer than the arm (at the arm tone it bent 14 deg past its limit under a 75 N·s push).' },
    push: { default: 0.08, min: 0, max: 0.25, unit: 'm', doc: 'The hand centre is aimed this far inside the surface.' },
    minHold: { default: 0.5, min: 0, max: 5, unit: 's', doc: 'Shortest brace.' },
    releaseTime: { default: 0.35, min: 0, max: 5, unit: 's', doc: 'Release after this long without a threat.' },
    fadeIn: { default: 0.1, min: 0.01, max: 1, unit: 's', doc: 'Arm weight ramp-in.' },
    approachSpeed: { default: 2.5, min: 0.5, max: 10, unit: 'm/s', doc: 'The IK target travels from the hand to the brace point at most this fast (world frame): a jump of the target swung the hand into the wall at 6 m/s and bent the wrist past its limit on impact.' },
    fadeOut: { default: 0.4, min: 0.01, max: 2, unit: 's', doc: 'Arm weight ramp-out.' },
  },
  create(params, rig: RigInfo) {
    const geo = armGeometry(rig);
    const hit: QueryHit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 0, 0] };
    const sh = new Float64Array(3);
    const dir = new Float64Array(3);
    const origin: [number, number, number] = [0, 0, 0];
    const rayDir: [number, number, number] = [0, 0, 0];
    // per hand: state 0 idle, 1 bracing, 2 releasing; weight; brace target (hand centre), surface normal
    const state = new Int8Array(2);
    const weight = new Float64Array(2);
    const target = new Float64Array(6);
    const aim = new Float64Array(6); // the IK target actually used: travels toward `target`
    const normal = new Float64Array(6);
    const since = new Float64Array(2);
    const contactSeen = new Uint8Array(2);
    const palm = new Float64Array(3), fingers = new Float64Array(3), tgt = new Float64Array(3);
    const ikOpt: ArmIKOptions = { swivel: 0.3, clavicle: 0.5, palmNormal: palm, fingers, searchSwivel: true };
    const ik = createArmIKResult();
    let calm = 0;
    const evHand = [{ hand: 'left', distance: 0 }, { hand: 'right', distance: 0 }];
    const evSide = [Object.freeze({ hand: 'left' }), Object.freeze({ hand: 'right' })];

    /** Ray from the shoulder of arm s along `dir` (level and 20 deg down); writes the brace point. */
    const probe = (ctx: BehaviourContext, s: number): boolean => {
      const g = geo[s]!;
      shoulderWorld(rig, g, ctx.sensors.states, sh);
      origin[0] = sh[0]!; origin[1] = sh[1]!; origin[2] = sh[2]!;
      const range = g.length + params.reach;
      for (let k = 0; k < 2; k++) {
        const c = k === 0 ? 1 : DOWN20_C, sy = k === 0 ? 0 : -DOWN20_S;
        rayDir[0] = dir[0]! * c; rayDir[1] = sy; rayDir[2] = dir[2]! * c;
        if (!ctx.world.raycast(origin, rayDir, range, hit)) continue;
        if (hit.distance < params.minReach * g.length) continue;
        const n = hit.normal;
        if (n[1] > 0.7) continue;
        if (n[0] * rayDir[0] + n[1] * rayDir[1] + n[2] * rayDir[2] > -0.5) continue;
        const inset = g.handRadius - params.push;
        target[3 * s] = hit.point[0] + n[0] * inset;
        target[3 * s + 1] = hit.point[1] + n[1] * inset;
        target[3 * s + 2] = hit.point[2] + n[2] * inset;
        normal[3 * s] = n[0]; normal[3 * s + 1] = n[1]; normal[3 * s + 2] = n[2];
        evHand[s]!.distance = hit.distance;
        return true;
      }
      return false;
    };

    const aimFromHand = (st: Float32Array, s: number): void => {
      const hp = STATE_STRIDE * geo[s]!.hand;
      aim[3 * s] = st[hp]!; aim[3 * s + 1] = st[hp + 1]!; aim[3 * s + 2] = st[hp + 2]!;
    };

    return {
      onStart() {
        state.fill(0); weight.fill(0); calm = 0; contactSeen.fill(0);
      },
      update(ctx) {
        const S = ctx.sensors;
        const dt = ctx.dt;
        const vx = S.comVel[0]!, vz = S.comVel[2]!;
        const hs = Math.sqrt(vx * vx + vz * vz);
        if (hs > 0.2) { dir[0] = vx / hs; dir[2] = vz / hs; } else { dir[0] = S.fallDirection[0]!; dir[2] = S.fallDirection[2]!; }
        dir[1] = 0;
        const upright = S.uprightness;
        const threatened = upright > 0.5 && (params.armed || (S.stabilityMargin < params.triggerMargin && hs > params.minSpeed));
        calm = threatened ? 0 : calm + dt;
        const allow = params.hand;
        // start braces
        if (threatened) {
          let any = -1;
          // which shoulder leads in the fall direction: a hand whose shoulder trails by more than 30 deg would reach across
          // the chest, so 'auto' leaves it out (both hands for a fall within 30 deg of straight ahead / behind)
          shoulderWorld(rig, geo[0]!, S.states, sh);
          const lx = sh[0]!, lz = sh[2]!;
          shoulderWorld(rig, geo[1]!, S.states, sh);
          const ax = lx - sh[0]!, az = lz - sh[2]!, al = Math.sqrt(ax * ax + az * az) || 1;
          const lead = (dir[0]! * ax + dir[2]! * az) / al; // > 0: the left shoulder leads
          for (let s = 0; s < 2; s++) {
            if (state[s] === 1) continue;
            if (allow === 'left' && s === 1) continue;
            if (allow === 'right' && s === 0) continue;
            if (allow === 'auto' && (s === 0 ? -lead : lead) > 0.5) continue;
            if (probe(ctx, s)) {
              if (state[s] === 0) aimFromHand(S.states, s);
              state[s] = 1; since[s] = 0; contactSeen[s] = 0; any = s;
              ctx.emit('brace', evHand[s]!);
            }
          }
          if (allow === 'both' && any >= 0) {
            const o = 1 - any;
            if (state[o] !== 1) {
              // the other hand aims at the same surface, beside the first (shoulder width apart)
              const g = geo[o]!, ga = geo[any]!;
              shoulderWorld(rig, g, S.states, sh);
              const ox = sh[0]!; const oy = sh[1]!; const oz = sh[2]!;
              shoulderWorld(rig, ga, S.states, sh);
              target[3 * o] = target[3 * any]! + (ox - sh[0]!);
              target[3 * o + 1] = target[3 * any + 1]! + (oy - sh[1]!);
              target[3 * o + 2] = target[3 * any + 2]! + (oz - sh[2]!);
              normal[3 * o] = normal[3 * any]!; normal[3 * o + 1] = normal[3 * any + 1]!; normal[3 * o + 2] = normal[3 * any + 2]!;
              if (state[o] === 0) aimFromHand(S.states, o);
              state[o] = 1; since[o] = 0; contactSeen[o] = 0;
              evHand[o]!.distance = evHand[any]!.distance;
              ctx.emit('brace', evHand[o]!);
            }
          }
        }
        const out = ctx.out;
        for (let s = 0; s < 2; s++) {
          if (state[s] === 1) {
            since[s] = since[s]! + dt;
            // COM speed toward the surface (along -normal)
            const vin = -(S.comVel[0]! * normal[3 * s]! + S.comVel[1]! * normal[3 * s + 1]! + S.comVel[2]! * normal[3 * s + 2]!);
            if (contactSeen[s]) {
              // absorb: aim at the hand's own centre, pushed in only while the body still moves toward the surface
              const hp = STATE_STRIDE * geo[s]!.hand, st = S.states;
              const k = params.push * Math.min(1, Math.max(0, vin / 0.5));
              target[3 * s] = st[hp]! - normal[3 * s]! * k;
              target[3 * s + 1] = st[hp + 1]! - normal[3 * s + 1]! * k;
              target[3 * s + 2] = st[hp + 2]! - normal[3 * s + 2]! * k;
            }
            if ((calm >= params.releaseTime && since[s]! >= params.minHold) || upright < 0.3 || (contactSeen[s] && vin < -0.25)) {
              state[s] = 2;
              ctx.emit('braceRelease', evSide[s]!);
            }
          }
          const goal = state[s] === 1 ? 1 : 0;
          const rate = dt / (goal > weight[s]! ? params.fadeIn : params.fadeOut);
          weight[s] = goal > weight[s]! ? Math.min(1, weight[s]! + rate) : Math.max(0, weight[s]! - rate);
          if (state[s] === 2 && weight[s] === 0) state[s] = 0;
          const w = weight[s]!;
          if (w <= 0) continue;
          const g = geo[s]!;
          // palm into the surface, fingers up (world up made perpendicular to the normal), tilted BRACE_TILT toward the
          // surface: a hand flat on a wall in front of a level forearm is 90 deg of wrist extension, past the 75 deg limit,
          // so the heel of the hand leads and the wrist stays about 20 deg inside its range
          const nx = normal[3 * s]!, ny = normal[3 * s + 1]!, nz = normal[3 * s + 2]!;
          // fingers: up in the surface plane, turned toward the arm's own direction along the surface (the shoulder-to-
          // point direction projected on the surface), else a wall beside or at an angle needs the hand bent sideways at
          // the wrist past its 25/35 deg deviation limits
          let ux = -ny * nx, uy = 1 - ny * ny, uz = -ny * nz;
          let ul = Math.sqrt(ux * ux + uy * uy + uz * uz) || 1;
          shoulderWorld(rig, g, S.states, sh);
          let ax = target[3 * s]! - sh[0]!, ay = target[3 * s + 1]! - sh[1]!, az = target[3 * s + 2]! - sh[2]!;
          const al = Math.sqrt(ax * ax + ay * ay + az * az) || 1;
          const an = ax * nx + ay * ny + az * nz;
          ax = (ax - an * nx) / al; ay = (ay - an * ny) / al; az = (az - an * nz) / al;
          ux = ux / ul * FINGER_UP + ax; uy = uy / ul * FINGER_UP + ay; uz = uz / ul * FINGER_UP + az;
          ul = Math.sqrt(ux * ux + uy * uy + uz * uz) || 1;
          ux /= ul; uy /= ul; uz /= ul;
          palm[0] = -nx * TILT_C - ux * TILT_S; palm[1] = -ny * TILT_C - uy * TILT_S; palm[2] = -nz * TILT_C - uz * TILT_S;
          fingers[0] = ux * TILT_C - nx * TILT_S; fingers[1] = uy * TILT_C - ny * TILT_S; fingers[2] = uz * TILT_C - nz * TILT_S;
          if (state[s] === 1 && !contactSeen[s]) {
            // travel toward the brace point at the approach speed
            const ex = target[3 * s]! - aim[3 * s]!, ey = target[3 * s + 1]! - aim[3 * s + 1]!, ez = target[3 * s + 2]! - aim[3 * s + 2]!;
            const el = Math.sqrt(ex * ex + ey * ey + ez * ez), mx = params.approachSpeed * dt;
            const f = el > mx ? mx / el : 1;
            aim[3 * s] = aim[3 * s]! + ex * f; aim[3 * s + 1] = aim[3 * s + 1]! + ey * f; aim[3 * s + 2] = aim[3 * s + 2]! + ez * f;
          } else if (state[s] === 1) {
            aim[3 * s] = target[3 * s]!; aim[3 * s + 1] = target[3 * s + 1]!; aim[3 * s + 2] = target[3 * s + 2]!;
          }
          tgt[0] = aim[3 * s]!; tgt[1] = aim[3 * s + 1]!; tgt[2] = aim[3 * s + 2]!;
          solveArmIKInto(rig, SIDES[s]!, S.states, tgt, out.pose, ikOpt, ik, STATE_STRIDE);
          writeArm(out, g, w, params.tone, params.damping, params.wristTone);
          if (state[s] === 1 && !contactSeen[s] && S.partContact[g.hand]) {
            contactSeen[s] = 1;
            ctx.emit('braceContact', evSide[s]!);
          }
        }
        return 'running';
      },
    };
  },
});

// ---- handArms (internal) -------------------------------------------------------------------------------------------

export const ARM_OFF = 0, ARM_REACH = 1, ARM_HOLD = 2;

/** Shared command block between Hands (host) and its handArms layer. */
export class HandArmsCommand {
  /** Per arm: ARM_OFF, ARM_REACH or ARM_HOLD. */
  readonly mode = new Int8Array(2);
  /** Reach: hand-centre target (world), 3 per arm. */
  readonly target = new Float64Array(6);
  /** Reach: desired palm normal (world unit), 3 per arm; NaN x = neutral wrist. */
  readonly palm = new Float64Array(6).fill(Number.NaN);
  /** Reach: desired finger direction (world unit, ⊥ palm), 3 per arm; NaN x = the IK's default (along the forearm). */
  readonly fingers = new Float64Array(6).fill(Number.NaN);
  readonly tone = Float64Array.of(2, 2);
  readonly damping = Float64Array.of(1, 1);
  /** Hold: wrist tone floor, and how far the held wrist shape is drawn back toward neutral (0 = as captured, 1 = neutral).
   *  Hanging pulls the wrist toward its limits; captured as it was at the catch (often already near them) and held at the
   *  arm tone, it was pulled up to 9 deg past them (about 6 with these settings: the rest is the rigid hand lying flat on
   *  a ledge top, see HANDS-NOTES). */
  readonly holdWristTone = Float64Array.of(3, 3);
  /** Per arm (Hands sets 0.5 for ledges, 0 for bars and points: drawing a bar-holding wrist toward neutral pulled the
   *  grip past its strength within 0.7 s). */
  readonly holdWristNeutral = new Float64Array(2);
  /** Output: current layer weight per arm, and the IK residual (m) of the last reach solve. */
  readonly weight = new Float64Array(2);
  readonly residual = new Float64Array(2);
  /** Hold: time constant (s) with which the held arm shape relaxes toward the measured one (0 = never). */
  holdRelax = 0;
  /** Ramp times (s). */
  fadeIn = 0.06;
  fadeOut = 0.35;
}

export function createHandArmsDef(cmd: HandArmsCommand) {
  return defineBehaviour({
    id: 'handArms',
    doc: 'Internal layer of Hands: per-arm reach (arm IK to a world point) and hold (keep the attach-time arm shape as springs).',
    params: {},
    create(_params, rig: RigInfo) {
      const geo = armGeometry(rig);
      const palm = new Float64Array(3), tgt = new Float64Array(3);
      const ikPalm: ArmIKOptions = { swivel: 0, clavicle: 0.6, palmNormal: palm, searchSwivel: true };
      const ikFree: ArmIKOptions = { swivel: 0, clavicle: 0.6, palmNormal: null, searchSwivel: true };
      const fing = new Float64Array(3);
      const ikPalmF: ArmIKOptions = { swivel: 0, clavicle: 0.6, palmNormal: palm, fingers: fing, searchSwivel: true };
      const ik = createArmIKResult();
      const held = new Float32Array(2 * 16 + 4); // captured joint deltas, 4 joints x 4 floats per arm; [32..35] scratch
      const lastMode = new Int8Array(2);
      const q = new Float64Array(12);
      const restRot = rig.partRestRotation;
      /** Measured delta D_j = Rp0 · Rp⁻¹ · Rc · Rc0⁻¹ of joint j into held[o..o+3]. */
      const measure = (states: ArrayLike<number>, j: number, o: number): void => {
        const c = rig.jointChild[j]!, p = rig.partParent[c]!;
        conjInto(q, 0, states, STATE_STRIDE * p + 3); // Rp⁻¹
        mulInto(q, 0, q, 0, states, STATE_STRIDE * c + 3); // Rp⁻¹ Rc
        conjInto(q, 4, restRot, 4 * c); // Rc0⁻¹
        mulInto(q, 0, q, 0, q, 4);
        mulInto(q, 8, restRot, 4 * p, q, 0); // Rp0 · ...
        normalizeAt(q, 8);
        held[o] = q[8]!; held[o + 1] = q[9]!; held[o + 2] = q[10]!; held[o + 3] = q[11]!;
      };
      return {
        update(ctx) {
          const S = ctx.sensors, out = ctx.out, dt = ctx.dt;
          for (let s = 0; s < 2; s++) {
            const m = cmd.mode[s]!;
            const goal = m === ARM_OFF ? 0 : 1;
            const w0 = cmd.weight[s]!;
            cmd.weight[s] = goal > w0 ? Math.min(1, w0 + dt / cmd.fadeIn) : Math.max(0, w0 - dt / cmd.fadeOut);
            const g = geo[s]!;
            if (m === ARM_HOLD && lastMode[s] !== ARM_HOLD) {
              for (let k = 0; k < 4; k++) measure(S.states, g.joints[k]!, 16 * s + 4 * k);
              // wrist (k = 3) drawn toward neutral (identity delta)
              const o = 16 * s + 12;
              held[32] = 0; held[33] = 0; held[34] = 0; held[35] = 1;
              slerpInto(held, o, held, o, held, 32, cmd.holdWristNeutral[s]!);
            }
            if (m !== ARM_OFF) lastMode[s] = m;
            else if (cmd.weight[s] === 0) lastMode[s] = ARM_OFF;
            const w = cmd.weight[s]!;
            if (w <= 0) continue;
            if (lastMode[s] === ARM_HOLD) {
              // the held shape relaxes toward the measured one (time constant holdRelax): springy against fast loads, no
              // standing internal squeeze through the grip once the body has settled under it
              const a = cmd.holdRelax > 0 ? 1 - Math.exp(-dt / cmd.holdRelax) : 0;
              for (let k = 0; k < 4; k++) {
                const j = g.joints[k]!, o = 16 * s + 4 * k;
                if (a > 0) {
                  measure(S.states, j, 32);
                  slerpInto(held, o, held, o, held, 32, a);
                }
                out.pose[4 * j] = held[o]!; out.pose[4 * j + 1] = held[o + 1]!; out.pose[4 * j + 2] = held[o + 2]!; out.pose[4 * j + 3] = held[o + 3]!;
              }
            } else {
              tgt[0] = cmd.target[3 * s]!; tgt[1] = cmd.target[3 * s + 1]!; tgt[2] = cmd.target[3 * s + 2]!;
              const hasPalm = !Number.isNaN(cmd.palm[3 * s]!);
              if (hasPalm) { palm[0] = cmd.palm[3 * s]!; palm[1] = cmd.palm[3 * s + 1]!; palm[2] = cmd.palm[3 * s + 2]!; }
              const hasF = hasPalm && !Number.isNaN(cmd.fingers[3 * s]!);
              if (hasF) { fing[0] = cmd.fingers[3 * s]!; fing[1] = cmd.fingers[3 * s + 1]!; fing[2] = cmd.fingers[3 * s + 2]!; }
              solveArmIKInto(rig, SIDES[s]!, S.states, tgt, out.pose, hasF ? ikPalmF : hasPalm ? ikPalm : ikFree, ik, STATE_STRIDE);
              cmd.residual[s] = ik.residual;
            }
            writeArm(out, g, w, cmd.tone[s]!, cmd.damping[s]!, lastMode[s] === ARM_HOLD ? Math.max(cmd.tone[s]!, cmd.holdWristTone[s]!) : cmd.tone[s]!);
          }
          return 'running';
        },
      };
    },
  });
}
