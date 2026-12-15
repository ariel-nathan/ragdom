import type { PhysicsBackend } from '../backend/types.js';
import type { ControlFrame } from '../behaviours/types.js';
import { TONE_MAX } from '../behaviours/types.js';
import type { RigInfo } from '../rig/types.js';
import type { MuscleOptions, MuscleSystem } from './types.js';
import { DEFAULT_END_RANGE_BAND_DEG, DEFAULT_END_RANGE_STIFFNESS, DEFAULT_PASSIVE_DAMPING, DEFAULT_PASSIVE_FRICTION } from './types.js';
import type { PartContacts } from '../sensors/types.js';
import { createEndRange } from './endRange.js';
import { createGravityCompensation } from './gravityComp.js';
import { createInertiaGains } from './inertiaGains.js';
import { GRAVITY, STATE_STRIDE } from '../core/types.js';
import { hypot3, hypot4 } from '../core/math.js';
import { spineSplitOf } from '../rig/variants.js';

/**
 * Create the muscle system of one character.
 * `joints` are the backend joint ids per rig joint, `bodies` the backend body ids per part.
 */
export function createMuscleSystem(
  backend: PhysicsBackend,
  rig: RigInfo,
  bodies: Int32Array,
  joints: Int32Array,
  options: MuscleOptions = {},
): MuscleSystem {
  const J = rig.jointCount;
  const passive = options.passiveFriction ?? DEFAULT_PASSIVE_FRICTION;
  const minTone = options.minTone ?? 1e-3;
  // Scalar constants of the joint loop, read from a typed array: a captured or imported number is a
  // tagged value, and merging it into a double (tone = toneMax) allocated a HeapNumber per joint once
  // TurboFan could not fold it (imported bindings under the tsx / vite transforms; any captured
  // constant once a second world has created a second closure of apply)
  const K = Float64Array.of(minTone, TONE_MAX);
  // Per joint: Rp0⁻¹ (conjugate of the parent's rest rotation) and Rc0.
  const rp0inv = new Float64Array(J * 4);
  const rc0 = new Float64Array(J * 4);
  for (let j = 0; j < J; j++) {
    const c = rig.jointChild[j]!;
    const p = rig.partParent[c]!;
    const R = rig.partRestRotation;
    rp0inv[j * 4] = -R[p * 4]!;
    rp0inv[j * 4 + 1] = -R[p * 4 + 1]!;
    rp0inv[j * 4 + 2] = -R[p * 4 + 2]!;
    rp0inv[j * 4 + 3] = R[p * 4 + 3]!;
    rc0.set(R.subarray(c * 4, c * 4 + 4), j * 4);
  }
  const targets = new Float32Array(J * 4);
  const drives = new Float32Array(J * 3);
  const point: [number, number, number] = [0, 0, 0];
  const vec: [number, number, number] = [0, 0, 0];

  const dampRatio = Math.max(0, options.passiveDamping ?? DEFAULT_PASSIVE_DAMPING);
  // Per joint: dry friction f0 (N·m) and passive damping c (N·m·s/rad, 0 on the spine).
  const fric0 = new Float64Array(J);
  const damp = passiveDampingCoefficients(rig, dampRatio);
  const fricSent = new Float64Array(J);
  const endRangeK = Math.max(0, options.endRangeStiffness ?? DEFAULT_END_RANGE_STIFFNESS);
  // off (the default): never built, never applied; the step is bit-identical to having no end-range code
  const endRange = endRangeK > 0 ? createEndRange(backend, rig, bodies, ((options.endRangeBandDeg ?? DEFAULT_END_RANGE_BAND_DEG) * Math.PI) / 180, endRangeK) : null;
  // gravity-compensation feed-forward: off (the default) → never built, never applied
  const gcOpt = options.gravityCompensation;
  const gravity = gcOpt !== undefined && (gcOpt.scale ?? 1) > 0 ? createGravityCompensation(backend, rig, bodies, gcOpt) : null;
  // inertia-scaled gains: off (the default) → never built, never applied
  const inertia = options.inertiaGains !== undefined ? createInertiaGains(rig, options.inertiaGains) : null;
  // per-part contact friction scale (ControlFrame.frictionScale): body friction = rig friction · scale²; nothing is
  // sent while the scale stays 1
  const P = rig.partCount;
  const fricBase = new Float64Array(P);
  for (let p = 0; p < P; p++) fricBase[p] = rig.def.parts[p]!.friction;
  const fricScaleSent = new Float64Array(P).fill(1);
  function applyFrictionScale(fs: Float32Array): void {
    const n = fs.length < P ? fs.length : P;
    for (let p = 0; p < n; p++) {
      let v = fs[p]!;
      if (!(v >= 0)) v = 1;
      if (v === fricScaleSent[p]) continue;
      fricScaleSent[p] = v;
      backend.setFriction(bodies[p]!, fricBase[p]! * v * v);
    }
  }
  // split spine: leader/follower joint pairs (split targets, copied tone) and drive damping multipliers; null on a rig without the split
  // (empty pairs and multipliers of exactly 1 on a rig without the split: x * 1 is exact, so its drives are unchanged bit for bit)
  const split = spineSplitOf(rig.def);
  const pairL = Int32Array.from(split ? split.pairs.map((p) => rig.jointIndex(p.leader)) : []);
  const pairF = Int32Array.from(split ? split.pairs.map((p) => rig.jointIndex(p.follower)) : []);
  const dampScale = new Float64Array(J).fill(1);
  if (split) for (const [n, v] of Object.entries(split.dampingScale)) dampScale[rig.jointIndex(n)] = v;
  const jParent = new Int32Array(J);
  for (let j = 0; j < J; j++) {
    fric0[j] = passive * rig.jointMaxTorque[j]!;
    jParent[j] = rig.partParent[rig.jointChild[j]!]!;
  }

  // split spine, pair model: each follower is slaved to its leader's MEASURED angle (slaveFollowers), so a pair bends
  // as two equal halves of the base's joint under any load. Per pair: the leader's parent / child part and the rest-frame
  // quaternions pre / post that map the leader's measured relative rotation onto the follower's joint target.
  const npair = pairL.length;
  const pairPP = new Int32Array(npair), pairPC = new Int32Array(npair);
  const pairPre = new Float64Array(npair * 4), pairPost = new Float64Array(npair * 4);
  const qa = new Float64Array(4), qb = new Float64Array(4);
  const pairLast = new Float64Array(npair * 4); // last follower target sent (held while the leader's angle moves less than 1e-3 rad)
  const pairTop = new Int32Array(npair); // the follower's child (top body of the pair)
  // Passive damping of a limp pair's differential mode (N·m·s/rad). Motor off, the two halves of a pair are two free joints,
  // so the pair can bend one way at one half and the other way at the other: a mode the base's single joint does not have.
  // Spine joints get no passive damping (it would slow the fold of a collapsing body), and this mode then rocked a limp body
  // lying on the ground for well over 10 s (2-3 cm/s at the clavicles; the base's body sleeps in about 12 s). The damping
  // acts on |ω_follower − ω_leader| only, so a pair folding as one joint (equal halves) is not slowed. Coefficient: the
  // leader's chain, as passiveDampingCoefficients (2·ζ·sqrt(m g d I) of everything above the pair's lower joint), at HALF
  // the limbs' ratio: measured, 0.3-0.7× the ratio all let the limp body of endRange.real sleep (about 5 s) and the arms of
  // limpSwing.real hang within their times; at 1× the knocked-out body of falls.real (koRelease, seed 3) still slid at 6 s.
  // The damping torque is capped at PAIR_DAMPING_MAX_TORQUE: it is there for the slow rocking of a body at rest (0.1-0.3 rad/s,
  // under 3 N·m), and uncapped it also stiffened the trunk through a fall (several rad/s): in the phase-3 limp mode the head
  // impulse limit then failed in 445 of 480 runs (pair damping off: 347; the 19-part body: 411). Capped at 6 N·m: 416, with
  // 29 runs failing the time to rest (off: 39; 19-part body: 46), the tests above still passing (caps of 2-3 N·m let the
  // koRelease body slide past 6 s) and the phase-3 knockouts at rest as uncapped (84/100; 4 N·m: 80).
  const PAIR_DAMPING_SHARE = 0.5;
  const PAIR_DAMPING_MAX_TORQUE = 6;
  const pairDamp = Float64Array.from(pairL, (l) => chainDampingCoefficient(rig, l, PAIR_DAMPING_SHARE * dampRatio));
  for (let i = 0; i < npair; i++) pairTop[i] = rig.jointChild[pairF[i]!]!;
  const pairShift = new Float64Array(npair * 3); // last leader target shift sent (rotation vector, held while it moves less than 1e-3 rad)
  const rvA = new Float64Array(6), rvB = new Float64Array(6);
  for (let i = 0; i < npair; i++) {
    const l = pairL[i]!, f = pairF[i]!;
    pairPC[i] = rig.jointChild[l]!;
    pairPP[i] = rig.partParent[pairPC[i]!]!;
    // target_f = Rp0_f⁻¹ · D_l · Rc0_f with D_l = Rp0_l · (Rp⁻¹ Rc) · Rc0_l⁻¹: pre = rp0inv_f · conj(rp0inv_l), post = conj(rc0_l) · rc0_f
    qmulInto(rp0inv, 4 * f, -rp0inv[4 * l]!, -rp0inv[4 * l + 1]!, -rp0inv[4 * l + 2]!, rp0inv[4 * l + 3]!, pairPre, 4 * i);
    qa[0] = -rc0[4 * l]!; qa[1] = -rc0[4 * l + 1]!; qa[2] = -rc0[4 * l + 2]!; qa[3] = rc0[4 * l + 3]!;
    qmulInto(qa, 0, rc0[4 * f]!, rc0[4 * f + 1]!, rc0[4 * f + 2]!, rc0[4 * f + 3]!, pairPost, 4 * i);
  }
  /**
   * Pair model of the split spine (rig/variants.ts): with its own spring the follower deflects by M_u / k_f while the leader
   * deflects by M_l / k_l; the moment at the upper joint M_u is smaller than at the lower one M_l under any load that is not a
   * pure torque on the top body (a push, a landing, gravity), so the leader reached its HALF limit and its torque cap first
   * and the pair bent less than the base's joint (e.g. at a landing −10° / −2° where the base's lumbar bends −16°). Here the
   * follower tracks the leader's measured angle (stiffly, FOLLOW_STIFFNESS × the leader's drive stiffness, so it follows the
   * tone), so θ_follower = θ_leader under load: the pair's total bend is 2 θ_leader, and the leader (2× the base's stiffness on
   * half the target, the base's peak torque) then gives exactly the base's joint law on the pair's total angle: bend = M_l / k,
   * yield at the base's peak torque, both halves reaching their half limits together (the base's full range). The follower's cap
   * is its own peak torque (the base's, not scaled: it only holds the share). While the leader's motor is off (limp) the
   * follower is off too (a limp pair; the sleep policy still sees every motor off; its differential mode is damped, pairDamp). Allocation-free.
   */
  function slaveFollowers(states: Float32Array): void {
    for (let i = 0; i < npair; i++) {
      const l = pairL[i]!, f = pairF[i]!;
      if (drives[3 * l]! === 0) continue;
      compensateLeader(states, i);
      const a = pairPP[i]! * STATE_STRIDE + 3, b = pairPC[i]! * STATE_STRIDE + 3;
      // q = Rp⁻¹ · Rc (measured leader relative rotation)
      const px = -states[a]!, py = -states[a + 1]!, pz = -states[a + 2]!, pw = states[a + 3]!;
      const cx = states[b]!, cy = states[b + 1]!, cz = states[b + 2]!, cw = states[b + 3]!;
      qa[0] = pw * cx + px * cw + py * cz - pz * cy;
      qa[1] = pw * cy - px * cz + py * cw + pz * cx;
      qa[2] = pw * cz + px * cy - py * cx + pz * cw;
      qa[3] = pw * cw - px * cx - py * cy - pz * cz;
      // target_f = pre · q · post
      qmulInto(pairPre, 4 * i, qa[0]!, qa[1]!, qa[2]!, qa[3]!, qb, 0);
      qmulInto(qb, 0, pairPost[4 * i]!, pairPost[4 * i + 1]!, pairPost[4 * i + 2]!, pairPost[4 * i + 3]!, qa, 0);
      let x = qa[0]!, y = qa[1]!, z = qa[2]!, w = qa[3]!;
      const n = hypot4(x, y, z, w);
      x /= n; y /= n; z /= n; w /= n;
      if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
      // deadband: a body at rest sends the same target (a changed motor target wakes the bodies: the engine could never
      // put a toned body to sleep, and the backend skips unchanged targets)
      const o4 = 4 * i;
      if (Math.abs(x * pairLast[o4]! + y * pairLast[o4 + 1]! + z * pairLast[o4 + 2]! + w * pairLast[o4 + 3]!) > SLAVE_DEADBAND) {
        x = pairLast[o4]!; y = pairLast[o4 + 1]!; z = pairLast[o4 + 2]!; w = pairLast[o4 + 3]!;
      } else {
        pairLast[o4] = x; pairLast[o4 + 1] = y; pairLast[o4 + 2] = z; pairLast[o4 + 3] = w;
      }
      const k4 = 4 * f;
      targets[k4] = x; targets[k4 + 1] = y; targets[k4 + 2] = z; targets[k4 + 3] = w;
      const kS = drives[3 * l]! * FOLLOW_STIFFNESS;
      drives[3 * f] = kS;
      drives[3 * f + 1] = 2 * FOLLOW_DAMPING * Math.sqrt(kS * rig.jointChainInertia[f]!);
      drives[3 * f + 2] = rig.jointMaxTorque[f]!;
    }
  }

  /**
   * Leader compensation of the pair model. The follower tracks the leader's measured angle one step late and through its
   * own (stiff, heavily damped) drive, so in a fast load (a push, the landing of a crossover step) it lags the leader by
   * a few degrees for a few steps. Meanwhile the leader, sized for an equal split (2× the base's stiffness on half the target,
   * 2× the base's damping coefficient on half the speed), gives 2 k θ_l + 2 c ω_l instead of the base's k (θ_l + θ_f) + c (ω_l + ω_f):
   * the lagging pair is stiffer and twice as damped as the base's joint, it bends less into a landing and returns slower
   * (push-090-75: lumbar −9° at the landing where the base's joint bends −12.6°, the pelvis pitched back −7.5° vs −4.5°).
   * The leader's target is shifted by r = ½ (θ_l − θ_f) + c_l / (2 k_l) · (ω_l − ω_f) (measured rotation vectors / relative
   * angular velocities, leader in the pelvis-side body's frame, follower in the middle body's frame), so at the start of
   * each step the leader's drive gives k_l (θ_cmd / 2 + r − θ_l) − c_l ω_l = k (θ_cmd − θ_l − θ_f) − c (ω_l + ω_f): today's
   * joint law on the pair's total. Zero when the halves move together (static bends unchanged). The shift is held while it
   * moves less than 1e-3 rad, like the follower target: a changed motor target wakes the bodies, so without the hold a body
   * at rest (a toned statue the engine may put to sleep) could never sleep. Allocation-free.
   */
  function compensateLeader(states: Float32Array, i: number): void {
    const l = pairL[i]!;
    relRotation(states, pairPP[i]!, pairPC[i]!, rvA);
    relRotation(states, pairPC[i]!, pairTop[i]!, rvB);
    const g = drives[3 * l + 1]! / (2 * drives[3 * l]!);
    let rx = 0.5 * (rvA[0]! - rvB[0]!) + g * (rvA[3]! - rvB[3]!);
    let ry = 0.5 * (rvA[1]! - rvB[1]!) + g * (rvA[4]! - rvB[4]!);
    let rz = 0.5 * (rvA[2]! - rvB[2]!) + g * (rvA[5]! - rvB[5]!);
    const o3 = 3 * i;
    if (hypot3(rx - pairShift[o3]!, ry - pairShift[o3 + 1]!, rz - pairShift[o3 + 2]!) < 1e-3) {
      rx = pairShift[o3]!; ry = pairShift[o3 + 1]!; rz = pairShift[o3 + 2]!;
    } else {
      pairShift[o3] = rx; pairShift[o3 + 1] = ry; pairShift[o3 + 2] = rz;
    }
    const ang = hypot3(rx, ry, rz);
    if (!(ang > 1e-9)) return;
    // the spine bodies rest axis-aligned (identity rest rotations), so a joint target is the relative rotation in the parent
    // frame and the shift composes on the left
    const s = Math.sin(0.5 * ang) / ang, ex = rx * s, ey = ry * s, ez = rz * s, ew = Math.cos(0.5 * ang);
    const k4 = 4 * l, qx = targets[k4]!, qy = targets[k4 + 1]!, qz = targets[k4 + 2]!, qw = targets[k4 + 3]!;
    let x = ew * qx + ex * qw + ey * qz - ez * qy, y = ew * qy - ex * qz + ey * qw + ez * qx;
    let z = ew * qz + ex * qy - ey * qx + ez * qw, w = ew * qw - ex * qx - ey * qy - ez * qz;
    if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
    targets[k4] = x; targets[k4 + 1] = y; targets[k4 + 2] = z; targets[k4 + 3] = w;
  }

  function setFriction(): void {
    for (let j = 0; j < J; j++) {
      fricSent[j] = fric0[j]!;
      backend.setJointFriction(joints[j]!, fric0[j]!);
    }
  }
  setFriction();

  /**
   * Passive damping of motor-off joints: Jolt's joint friction (only active while the motor is off) is
   * set each step to f0 + c·|ω_child − ω_parent|. The friction clamp never reverses the relative
   * velocity, so this is unconditionally stable, and it vanishes at rest (cannot hold a posture).
   */
  function updatePassiveDamping(states: Float32Array): void {
    for (let j = 0; j < J; j++) {
      let f = fric0[j]!;
      const c = damp[j]!;
      if (c > 0 && drives[j * 3]! === 0) {
        const a = rig.jointChild[j]! * STATE_STRIDE + 10, b = jParent[j]! * STATE_STRIDE + 10;
        const wx = states[a]! - states[b]!, wy = states[a + 1]! - states[b + 1]!, wz = states[a + 2]! - states[b + 2]!;
        f += c * Math.sqrt(wx * wx + wy * wy + wz * wz);
      } else if (drives[j * 3]! !== 0) continue; // motor on: friction unused, keep the last value
      if (f === fricSent[j]) continue;
      fricSent[j] = f;
      backend.setJointFriction(joints[j]!, f);
    }
    // a limp split-spine pair: the halves' DIFFERENCE is damped (both joints get c_pair·|ω_f − ω_l| on top of f0), see pairDamp
    for (let i = 0; i < npair; i++) {
      const l = pairL[i]!, fo = pairF[i]!;
      if (drives[l * 3]! !== 0 || drives[fo * 3]! !== 0) continue;
      const la = rig.jointChild[l]! * STATE_STRIDE + 10, lb = jParent[l]! * STATE_STRIDE + 10;
      const fa = rig.jointChild[fo]! * STATE_STRIDE + 10, fb = jParent[fo]! * STATE_STRIDE + 10;
      const dx = states[fa]! - states[fb]! - (states[la]! - states[lb]!), dy = states[fa + 1]! - states[fb + 1]! - (states[la + 1]! - states[lb + 1]!);
      const dz = states[fa + 2]! - states[fb + 2]! - (states[la + 2]! - states[lb + 2]!);
      const add = Math.min(PAIR_DAMPING_MAX_TORQUE, pairDamp[i]! * Math.sqrt(dx * dx + dy * dy + dz * dz));
      let f = fric0[l]! + add;
      if (f !== fricSent[l]) { fricSent[l] = f; backend.setJointFriction(joints[l]!, f); }
      f = fric0[fo]! + add;
      if (f !== fricSent[fo]) { fricSent[fo] = f; backend.setJointFriction(joints[fo]!, f); }
    }
  }

  const sys: MuscleSystem & { assistForce: number; assistTorque: number } = {
    targets,
    drives,
    endRangeTorque: endRange ? endRange.torque : new Float64Array(J),
    gravityTorque: gravity ? gravity.magnitude : undefined,
    gravitySupport: () => (gravity ? gravity.support : 0),
    inertiaRatio: inertia ? inertia.ratio : undefined,
    assistForce: 0,
    assistTorque: 0,

    apply(frame: ControlFrame, states?: Float32Array, contacts?: PartContacts, dt?: number): void {
      if (pairL.length > 0) splitSpine(frame, pairL, pairF);
      const pose = frame.pose;
      for (let j = 0; j < J; j++) {
        const k4 = j * 4;
        // D_j (normalised defensively)
        let dx = pose[k4]!, dy = pose[k4 + 1]!, dz = pose[k4 + 2]!, dw = pose[k4 + 3]!;
        const l = hypot4(dx, dy, dz, dw);
        if (l > 1e-9) {
          dx /= l; dy /= l; dz /= l; dw /= l;
        } else {
          dx = 0; dy = 0; dz = 0; dw = 1;
        }
        // a = Rp0⁻¹ · D
        const ax = rp0inv[k4]!, ay = rp0inv[k4 + 1]!, az = rp0inv[k4 + 2]!, aw = rp0inv[k4 + 3]!;
        const tx = aw * dx + ax * dw + ay * dz - az * dy;
        const ty = aw * dy - ax * dz + ay * dw + az * dx;
        const tz = aw * dz + ax * dy - ay * dx + az * dw;
        const tw = aw * dw - ax * dx - ay * dy - az * dz;
        // q = a · Rc0
        const bx = rc0[k4]!, by = rc0[k4 + 1]!, bz = rc0[k4 + 2]!, bw = rc0[k4 + 3]!;
        let qx = tw * bx + tx * bw + ty * bz - tz * by;
        let qy = tw * by - tx * bz + ty * bw + tz * bx;
        let qz = tw * bz + tx * by - ty * bx + tz * bw;
        let qw = tw * bw - tx * bx - ty * by - tz * bz;
        if (qw < 0) {
          qx = -qx; qy = -qy; qz = -qz; qw = -qw;
        }
        targets[k4] = qx;
        targets[k4 + 1] = qy;
        targets[k4 + 2] = qz;
        targets[k4 + 3] = qw;

        let tone = frame.tone[j]! * frame.toneScale[j]!;
        if (!(tone > 0)) tone = 0;
        const toneMax = K[1]!;
        if (tone > toneMax) tone = toneMax;
        const k3 = j * 3;
        if (tone < K[0]!) {
          drives[k3] = 0;
          drives[k3 + 1] = 0;
          drives[k3 + 2] = 0;
        } else {
          const kS = rig.jointStiffness[j]! * tone;
          const zeta = Math.max(0, frame.dampingRatio[j]!);
          drives[k3] = kS;
          drives[k3 + 1] = 2 * zeta * Math.sqrt(kS * rig.jointChainInertia[j]!) * dampScale[j]!;
          drives[k3 + 2] = rig.jointMaxTorque[j]! * Math.max(0, frame.torqueScale[j]!);
        }
      }
      if (inertia !== null && states !== undefined) inertia.apply(frame, states, contacts, dt ?? 0, drives);
      if (gravity !== null && states !== undefined) gravity.apply(frame, states, contacts, dt ?? 0, drives, minTone);
      if (pairL.length > 0 && states !== undefined) slaveFollowers(states);
      backend.setJointTargets(joints, targets);
      backend.setJointDrives(joints, drives);
      if (frame.frictionScale !== undefined) applyFrictionScale(frame.frictionScale);
      if (states !== undefined) {
        updatePassiveDamping(states);
        if (endRange !== null && dt !== undefined && dt > 0) {
          let limp = frame.assists.count === 0;
          for (let j = 0; limp && j < J; j++) if (drives[j * 3] !== 0) limp = false;
          endRange.apply(states, contacts, dt, limp);
        }
      }

      // assists
      const a = frame.assists;
      let f = 0, t = 0;
      for (let i = 0; i < a.count; i++) {
        const part = a.part[i]!;
        if (part < 0 || part >= bodies.length) continue;
        vec[0] = a.vector[i * 3]!;
        vec[1] = a.vector[i * 3 + 1]!;
        vec[2] = a.vector[i * 3 + 2]!;
        const mag = hypot3(vec[0], vec[1], vec[2]);
        if (!(mag > 0)) continue;
        if (a.kind[i] === 1) {
          backend.addTorque(bodies[part]!, vec);
          t += mag;
        } else {
          const px = a.point[i * 3]!;
          if (Number.isNaN(px)) backend.addForce(bodies[part]!, vec);
          else {
            point[0] = px;
            point[1] = a.point[i * 3 + 1]!;
            point[2] = a.point[i * 3 + 2]!;
            backend.addForce(bodies[part]!, vec, point);
          }
          f += mag;
        }
      }
      sys.assistForce = f;
      sys.assistTorque = t;
    },

    reset(): void {
      // Re-sending identical values is skipped by the backend; nothing else is cached here.
      sys.assistForce = 0;
      sys.assistTorque = 0;
      setFriction();
      gravity?.reset();
      inertia?.reset();
      for (let p = 0; p < P; p++) {
        if (fricScaleSent[p] === 1) continue;
        fricScaleSent[p] = 1;
        backend.setFriction(bodies[p]!, fricBase[p]!);
      }
    },
  };
  return sys;
}

/**
 * split spine: behaviours drive the two-segment trunk joints (the leaders) and never name the followers. The stack's
 * base writes every joint (rest pose, weight 1, tone 1), so the followers always arrive "written" with the base's
 * identity. The total bend asked of the old joint is D_l * D_f (D_f is identity unless something wrote it); each of
 * the two joints gets half of it, sqrt(D_l * D_f) (exact for these rest-aligned bodies), and the follower takes the
 * leader's weights, tone, damping ratio and scales. Mutates the frame in place (it is the final blended frame,
 * rebuilt every step). Allocation-free.
 */
function splitSpine(frame: ControlFrame, pairL: Int32Array, pairF: Int32Array): void {
  const pose = frame.pose;
  for (let i = 0; i < pairL.length; i++) {
    const l = pairL[i]!, f = pairF[i]!;
    if (l < 0 || f < 0) continue;
    const a = 4 * l, b = 4 * f;
    const ax = pose[a]!, ay = pose[a + 1]!, az = pose[a + 2]!, aw = pose[a + 3]!;
    const bx = pose[b]!, by = pose[b + 1]!, bz = pose[b + 2]!, bw = pose[b + 3]!;
    let x = aw * bx + ax * bw + ay * bz - az * by;
    let y = aw * by - ax * bz + ay * bw + az * bx;
    let z = aw * bz + ax * by - ay * bx + az * bw;
    let w = aw * bw - ax * bx - ay * by - az * bz;
    const n = hypot4(x, y, z, w);
    if (n > 1e-9) { x /= n; y /= n; z /= n; w /= n; } else { x = 0; y = 0; z = 0; w = 1; }
    if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
    // sqrt(q) = normalise(x, y, z, 1 + w)
    const m = hypot4(x, y, z, 1 + w);
    x /= m; y /= m; z /= m; w = (1 + w) / m;
    pose[a] = x; pose[a + 1] = y; pose[a + 2] = z; pose[a + 3] = w;
    pose[b] = x; pose[b + 1] = y; pose[b + 2] = z; pose[b + 3] = w;
    frame.poseWeight[f] = frame.poseWeight[l]!;
    frame.tone[f] = frame.tone[l]!;
    frame.dampingRatio[f] = frame.dampingRatio[l]!;
    frame.toneWeight[f] = frame.toneWeight[l]!;
    frame.toneScale[f] = frame.toneScale[l]!;
    frame.torqueScale[f] = frame.torqueScale[l]!;
    const gs = frame.gravityScale;
    if (gs !== undefined) gs[f] = gs[l]!;
  }
}

/** Split-spine follower drive: stiffness = FOLLOW_STIFFNESS × the leader's drive stiffness (16: the pair's static bend
 *  matches the base's joint within 0.5 % on a pinned-pelvis bench); damping ratio FOLLOW_DAMPING about the
 *  follower's chain inertia. */
const FOLLOW_STIFFNESS = 16;
const FOLLOW_DAMPING = 2;
/** cos of half the angle (1e-3 rad) below which a follower target change is not sent. */
const SLAVE_DEADBAND = Math.cos(0.5e-3);

/**
 * Body states (stride STATE_STRIDE): rotation vector (rad) of part c's orientation relative to part p's, in p's frame, into
 * out[0..2], and c's angular velocity relative to p's (rad/s), in p's frame, into out[3..5].
 */
function relRotation(states: Float32Array, p: number, c: number, out: Float64Array): void {
  const a = p * STATE_STRIDE + 3, b = c * STATE_STRIDE + 3;
  // q = conj(Rp) · Rc
  const px = -states[a]!, py = -states[a + 1]!, pz = -states[a + 2]!, pw = states[a + 3]!;
  const cx = states[b]!, cy = states[b + 1]!, cz = states[b + 2]!, cw = states[b + 3]!;
  let x = pw * cx + px * cw + py * cz - pz * cy, y = pw * cy - px * cz + py * cw + pz * cx;
  let z = pw * cz + px * cy - py * cx + pz * cw, w = pw * cw - px * cx - py * cy - pz * cz;
  if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
  const sn = hypot3(x, y, z), k = sn > 1e-12 ? (2 * Math.atan2(sn, w)) / sn : 2;
  out[0] = x * k; out[1] = y * k; out[2] = z * k;
  // ω_c − ω_p (world) rotated into p's frame: v' = v + 2 pw (p × v) + 2 p × (p × v) with p = conj(Rp)
  const wx = states[b + 7]! - states[a + 7]!, wy = states[b + 8]! - states[a + 8]!, wz = states[b + 9]! - states[a + 9]!;
  const tx = 2 * (py * wz - pz * wy), ty = 2 * (pz * wx - px * wz), tz = 2 * (px * wy - py * wx);
  out[3] = wx + pw * tx + (py * tz - pz * ty);
  out[4] = wy + pw * ty + (pz * tx - px * tz);
  out[5] = wz + pw * tz + (px * ty - py * tx);
}

/** out[o..o+3] = a[ai..ai+3] · (bx, by, bz, bw) (xyzw). `out` may not alias `a` at the same offset. */
function qmulInto(a: ArrayLike<number>, ai: number, bx: number, by: number, bz: number, bw: number, out: Float64Array, o: number): void {
  const ax = a[ai]!, ay = a[ai + 1]!, az = a[ai + 2]!, aw = a[ai + 3]!;
  out[o] = aw * bx + ax * bw + ay * bz - az * by;
  out[o + 1] = aw * by - ax * bz + ay * bw + az * bx;
  out[o + 2] = aw * bz + ax * by - ay * bx + az * bw;
  out[o + 3] = aw * bw - ax * bx - ay * by - az * bz;
}

/**
 * Passive damping coefficient (N·m·s/rad) per joint: c_j = 2·ζ·sqrt(K_j·I_j), with I_j the rest inertia
 * of everything distal to the joint about it (rig.jointChainInertia) and K_j = m_j·g·d_j its hanging
 * gravity stiffness (distal mass times the anchor-to-distal-COM distance). A limb hanging from joint j
 * then swings with damping ratio about ζ. Spine joints (region 'spine') get 0: what they carry is the
 * trunk, which never hangs from them, and damping them slows the fold of a collapsing body.
 */
export function passiveDampingCoefficients(rig: RigInfo, ratio: number): Float64Array {
  const J = rig.jointCount;
  const out = new Float64Array(J);
  for (let j = 0; j < J; j++) if (rig.jointRegion[j] !== 'spine') out[j] = chainDampingCoefficient(rig, j, ratio);
  return out;
}

/** 2·ζ·sqrt(K_j·I_j) of joint j (see passiveDampingCoefficients), whatever its region. */
export function chainDampingCoefficient(rig: RigInfo, j: number, ratio: number): number {
  const parts = rig.def.parts;
  const inChain = new Uint8Array(rig.partCount);
  const c = rig.jointChild[j]!;
  const a = parts[c]!.joint!.anchor;
  let m = 0, x = 0, y = 0, z = 0;
  for (let i = c; i < rig.partCount; i++) {
    if (i !== c && (rig.partParent[i]! < 0 || !inChain[rig.partParent[i]!])) continue;
    inChain[i] = 1;
    const pm = rig.partMass[i]!, p = parts[i]!.position;
    m += pm; x += pm * p[0]; y += pm * p[1]; z += pm * p[2];
  }
  const d = m > 0 ? hypot3(x / m - a[0], y / m - a[1], z / m - a[2]) : 0;
  return 2 * ratio * Math.sqrt(m * GRAVITY * d * rig.jointChainInertia[j]!);
}
