/**
 * Passive end-range torque: the stiffening, damped tissue at the end of a joint's range.
 *
 * Per limited coordinate of each joint (hinge angle; swing-twist: swing about the constraint Y and Z
 * axes and twist about X, evaluated like rig/limits.ts and the Jolt backend), inside the last `band`
 * radians before a limit (penetration x, s = x / band):
 *     spring   τs = K · τmax · s²                 (zero and flat at the band edge; K·τmax at the limit)
 *     slope    k  = 2 · K · τmax · s / band
 *     damping  c  = 2 · ζ · sqrt(k · I_eff)        only while moving INTO the limit (speed v > 0)
 * applied as one implicit-Euler step on the effective inertia I_eff of the two sides:
 *     τ = (τs + (k·dt + c)·v) / (1 + (c·dt + k·dt²) / I_eff),   clamped to [0, TAU_CAP·τmax]
 * so a stiff stop on a light link (a free foot, a hand) stays stable at 60 Hz. I_eff = 1 / (1/I_c + 1/I_p)
 * with I_c, I_p the child's and the parent's own inertia about their centres of mass and the coordinate's
 * rest axis; a planted foot (carrying PLANTED_LOAD of the body weight) as the child counts as ground.
 * These are lower bounds of what the articulated chains present within one step: a rigid-chain inertia
 * overestimates it, and the "stop in one step" term then reverses the speed and pumps energy into the body.
 *
 * The torque is external to the muscle model: it acts whether the motor is on or off and is not limited
 * by maxTorque. It is applied as equal and opposite torques on child and parent (momentum conserving).
 * Zero outside the band, so it holds no posture away from the limits. The band never reaches the rest
 * pose: per side it is min(band, half the distance from rest to that limit), so limits at the rest pose
 * (knee and elbow extension) keep only the hard stop. The hard limit stays as the backstop.
 * Allocation-free after construction.
 *
 * Off by default (DEFAULT_END_RANGE_STIFFNESS 0; opt in with MuscleOptions.endRangeStiffness).
 *
 * Stability bound: an external torque recomputed once per 60 Hz step can only be as stiff as the inertia
 * that responds within that step allows. With lower-bound inertias the implicit step caps the static
 * spring at about I·x / (2·dt²) per joint, independent of K (K = 4 behaves like K = 1): against a drive
 * pushing past a limit the joint sits only 0.05–0.6° inside the stop (elbow 0.5 N·m, knee 4 N·m), and at
 * a loaded stance ankle it gives 1–11 N·m, too weak to matter against body weight. What remains is the
 * critically damped arrival (a fast shoulder swing into the stop overshoots 1.90° -> 1.13°). A stiffer stop
 * needs the constraint solver itself (Jolt limit springs: hinge / SixDOF only, and they replace the hard stop).
 *
 * Dead ends:
 *  1. Inertia of the whole distal chain (and the whole body behind a planted foot) as if rigid. It
 *     overestimates what an articulated chain presents within one step, so the "stop in one step" term
 *     reversed the speed and pumped energy in: a limp body never came to rest (lumbar torque at the cap,
 *     parts at 4–5 m/s after 6 s). Per-axis chain inertias did not fix it; the links' own inertias did.
 *  2. A static spring on limp characters. Any torque applied every step keeps Jolt bodies awake, so a limp
 *     body resting inside a band never slept; switching the spring off below a speed kicked the limb. Limp
 *     characters therefore get only damping of arrivals above LIMP_MIN_RATE. That threshold is chaotic for
 *     individual runs (0.5 rad/s sent sensors (e) nudge 330° from all-fours to prone at 5 s).
 */
import { GRAVITY, STATE_STRIDE } from '../core/types.js';
import { CONTACT_STRIDE } from '../backend/types.js';
import type { PhysicsBackend } from '../backend/types.js';
import type { RigInfo } from '../rig/types.js';
import type { PartContacts } from '../sensors/types.js';
import { createLimitFrames } from '../rig/limits.js';
import { stabilisedInertia } from '../rig/inertia.js';
import { hypot2, hypot3 } from '../core/math.js';

/** Upper bound of the end-range torque, as a multiple of the joint's peak torque (safety only). */
const TAU_CAP = 5;
/** Damping ratio of the end stop (critical: arrives without bouncing). */
const END_ZETA = 1;
/** Fraction of the body weight a foot must carry (contact impulses of the last step) to count as planted. */
const PLANTED_LOAD = 0.2;
/**
 * Limp characters (every motor off, no assist) get only the damping of an arrival, c·(v − LIMP_MIN_RATE)
 * for speeds into the limit above this (rad/s): no static spring. Any force applied every step keeps Jolt
 * from putting a body to sleep, so a static end-range spring would keep a resting limp body awake forever
 * (and switching it on and off with the speed kicks the limb); at rest the hard limit holds it.
 */
const LIMP_MIN_RATE = 0.3;

export interface EndRangeSystem {
  /** Compute and apply this step's end-range torques. */
  /** `limp`: every motor off and no assist (the world's sleep rule); see LIMP_MIN_RATE. */
  apply(states: Float32Array, contacts: PartContacts | undefined, dt: number, limp: boolean): void;
  /** Per joint, the magnitude (N·m) of the end-range torque applied in the last `apply`. */
  readonly torque: Float64Array;
}

// q = a·b into o[k..k+3] (x, y, z, w)
function qmul(ax: number, ay: number, az: number, aw: number, bx: number, by: number, bz: number, bw: number, o: Float64Array, k: number): void {
  o[k] = aw * bx + ax * bw + ay * bz - az * by;
  o[k + 1] = aw * by - ax * bz + ay * bw + az * bx;
  o[k + 2] = aw * bz + ax * by - ay * bx + az * bw;
  o[k + 3] = aw * bw - ax * bx - ay * by - az * bz;
}
// v' = q·v·q⁻¹ into o[k..k+2]
function qrot(qx: number, qy: number, qz: number, qw: number, vx: number, vy: number, vz: number, o: Float64Array, k: number): void {
  const tx = 2 * (qy * vz - qz * vy), ty = 2 * (qz * vx - qx * vz), tz = 2 * (qx * vy - qy * vx);
  o[k] = vx + qw * tx + (qy * tz - qz * ty);
  o[k + 1] = vy + qw * ty + (qz * tx - qx * tz);
  o[k + 2] = vz + qw * tz + (qx * ty - qy * tx);
}
const wrap = (a: number): number => (a > Math.PI ? a - 2 * Math.PI : a < -Math.PI ? a + 2 * Math.PI : a);

export function createEndRange(backend: PhysicsBackend, rig: RigInfo, bodies: Int32Array, band: number, stiffness: number): EndRangeSystem {
  const J = rig.jointCount, P = rig.partCount;
  const frames = createLimitFrames(rig);
  const hinge = new Uint8Array(J);
  const rp0 = new Float64Array(4 * J), rc0i = new Float64Array(4 * J), cs1i = new Float64Array(4 * J), cs2 = new Float64Array(4 * J), axis = new Float64Array(3 * J);
  // per joint, 3 coordinates (hinge: only 0): [lo, hi] limit and band per side
  const lo = new Float64Array(3 * J), hi = new Float64Array(3 * J), bLo = new Float64Array(3 * J), bHi = new Float64Array(3 * J);
  const tmax = new Float64Array(J), parent = new Int32Array(J), child = new Int32Array(J);
  // per joint and coordinate (3 slots): inertia of the distal chain / the rest of the body about the coordinate's axis
  const iC = new Float64Array(3 * J), iP = new Float64Array(3 * J);
  const diag = stabilisedInertia(rig.def);
  const s = new Float64Array(16);
  const torque = new Float64Array(J);
  const touching = new Uint8Array(P);
  const tv = new Float64Array(3);
  const footL = rig.footL, footR = rig.footR, weight = rig.totalMass * GRAVITY;

  /** Coordinates of joint j for parent / child world rotations into s[8..10]; frame axes into s[0..7]. */
  function coords(j: number, px: number, py: number, pz: number, pw: number, cx: number, cy: number, cz: number, cw: number): void {
    const k = 4 * j;
    // q = P⁻¹·C;  D = Rp0·q·Rc0⁻¹
    qmul(-px, -py, -pz, pw, cx, cy, cz, cw, s, 12);
    qmul(rp0[k]!, rp0[k + 1]!, rp0[k + 2]!, rp0[k + 3]!, s[12]!, s[13]!, s[14]!, s[15]!, s, 0);
    qmul(s[0]!, s[1]!, s[2]!, s[3]!, rc0i[k]!, rc0i[k + 1]!, rc0i[k + 2]!, rc0i[k + 3]!, s, 4); // D in s[4..7]
    if (hinge[j]) {
      const a = 3 * j;
      s[8] = wrap(2 * Math.atan2(s[4]! * axis[a]! + s[5]! * axis[a + 1]! + s[6]! * axis[a + 2]!, s[7]!));
      return;
    }
    // qcs = CS1⁻¹·D·CS2, swing·twist about X
    qmul(cs1i[k]!, cs1i[k + 1]!, cs1i[k + 2]!, cs1i[k + 3]!, s[4]!, s[5]!, s[6]!, s[7]!, s, 12);
    qmul(s[12]!, s[13]!, s[14]!, s[15]!, cs2[k]!, cs2[k + 1]!, cs2[k + 2]!, cs2[k + 3]!, s, 0);
    const x = s[0]!, w = s[3]!, l = hypot2(x, w);
    const tx = l > 1e-12 ? x / l : 0, tw = l > 1e-12 ? w / l : 1;
    // swing = qcs·twist⁻¹
    qmul(s[0]!, s[1]!, s[2]!, s[3]!, -tx, 0, 0, tw, s, 12);
    let sy = s[13]!, sz = s[14]!, sw = s[15]!;
    if (sw < 0) { sy = -sy; sz = -sz; sw = -sw; }
    s[8] = 2 * Math.atan2(sy, sw); // about CS Y (halfPlane)
    s[9] = 2 * Math.atan2(sz, sw); // about CS Z (halfNormal)
    s[10] = wrap(2 * Math.atan2(tx, tw)); // twist about X
  }

  for (let j = 0; j < J; j++) {
    const f = frames[j]!;
    const c = rig.jointChild[j]!, p = rig.partParent[c]!;
    child[j] = c; parent[j] = p;
    tmax[j] = rig.jointMaxTorque[j]!;
    hinge[j] = f.type === 'hinge' ? 1 : 0;
    const k = 4 * j;
    rp0.set(f.rp0, k);
    rc0i[k] = -f.rc0[0]; rc0i[k + 1] = -f.rc0[1]; rc0i[k + 2] = -f.rc0[2]; rc0i[k + 3] = f.rc0[3];
    cs1i[k] = -f.cs1[0]; cs1i[k + 1] = -f.cs1[1]; cs1i[k + 2] = -f.cs1[2]; cs1i[k + 3] = f.cs1[3];
    cs2.set(f.cs2, k);
    axis.set(f.axis, 3 * j);
    const a = 3 * j;
    if (f.type === 'hinge') {
      lo[a] = f.min; hi[a] = f.max;
    } else {
      lo[a] = -f.halfPlane; hi[a] = f.halfPlane;
      lo[a + 1] = -f.halfNormal; hi[a + 1] = f.halfNormal;
      lo[a + 2] = f.twistMin; hi[a + 2] = f.twistMax;
    }
    // rest coordinates (parent and child at their rest rotations)
    const R = rig.partRestRotation;
    coords(j, R[4 * p]!, R[4 * p + 1]!, R[4 * p + 2]!, R[4 * p + 3]!, R[4 * c]!, R[4 * c + 1]!, R[4 * c + 2]!, R[4 * c + 3]!);
    const n = f.type === 'hinge' ? 1 : 3;
    for (let m = 0; m < n; m++) {
      const r = s[8 + m]!;
      bLo[a + m] = Math.max(0, Math.min(band, 0.5 * (r - lo[a + m]!)));
      bHi[a + m] = Math.max(0, Math.min(band, 0.5 * (hi[a + m]! - r)));
    }
    // per coordinate, the child's and the parent's own inertia about that coordinate's rest axis
    for (let m = 0; m < n; m++) {
      if (f.type === 'hinge') { tv[0] = f.axis[0]; tv[1] = f.axis[1]; tv[2] = f.axis[2]; }
      else if (m === 0) qrot(f.cs1[0], f.cs1[1], f.cs1[2], f.cs1[3], 0, 1, 0, tv, 0);
      else if (m === 1) qrot(f.cs1[0], f.cs1[1], f.cs1[2], f.cs1[3], 0, 0, 1, tv, 0);
      else qrot(f.cs2[0], f.cs2[1], f.cs2[2], f.cs2[3], 1, 0, 0, tv, 0);
      iC[a + m] = Math.max(1e-6, ownInertia(c));
      iP[a + m] = Math.max(1e-6, ownInertia(p));
    }
  }

  /** Inertia of part i about its centre of mass and the rest axis in tv. */
  function ownInertia(i: number): number {
    const d = diag[i]!, q = rig.def.parts[i]!.rotation;
    qrot(-q[0], -q[1], -q[2], q[3], tv[0]!, tv[1]!, tv[2]!, s, 12); // axis in the part's frame
    return d[0] * s[12]! ** 2 + d[1] * s[13]! ** 2 + d[2] * s[14]! ** 2;
  }

  const kScale = stiffness;
  return {
    torque,
    apply(states: Float32Array, contacts: PartContacts | undefined, dt: number, limp: boolean): void {
      // planted feet: a foot carrying PLANTED_LOAD of the body weight over the last step acts as ground
      touching.fill(0);
      if (contacts) {
        let lL = 0, lR = 0;
        for (let i = 0; i < contacts.count; i++) {
          if (contacts.self[i] !== 0) continue;
          const pi = contacts.part[i]!;
          if (pi === footL) lL += contacts.data[i * CONTACT_STRIDE + 8]!;
          else if (pi === footR) lR += contacts.data[i * CONTACT_STRIDE + 8]!;
        }
        const need = PLANTED_LOAD * weight * dt;
        if (lL >= need) touching[footL] = 1;
        if (lR >= need) touching[footR] = 1;
      }
      for (let j = 0; j < J; j++) {
        torque[j] = 0;
        if (!(kScale > 0)) continue;
        const p = parent[j]!, c = child[j]!;
        const po = p * STATE_STRIDE, co = c * STATE_STRIDE;
        const px = states[po + 3]!, py = states[po + 4]!, pz = states[po + 5]!, pw = states[po + 6]!;
        const cx = states[co + 3]!, cy = states[co + 4]!, cz = states[co + 5]!, cw = states[co + 6]!;
        coords(j, px, py, pz, pw, cx, cy, cz, cw);
        const a = 3 * j, n = hinge[j] ? 1 : 3;
        // any coordinate inside its band?
        let any = false;
        for (let m = 0; m < n; m++) {
          const v = s[8 + m]!;
          if ((bHi[a + m]! > 0 && v > hi[a + m]! - bHi[a + m]!) || (bLo[a + m]! > 0 && v < lo[a + m]! + bLo[a + m]!)) any = true;
        }
        if (!any) continue;
        // effective inertia: a planted foot as the child counts as ground
        const dG = touching[c] === 1;
        // world frame of the coordinates: parent-side "rest world" frame W = P·Rp0⁻¹ (·CS1 for swing-twist)
        const k4 = 4 * j;
        qmul(px, py, pz, pw, -rp0[k4]!, -rp0[k4 + 1]!, -rp0[k4 + 2]!, rp0[k4 + 3]!, s, 0); // W in s[0..3]
        const wx = states[co + 10]! - states[po + 10]!, wy = states[co + 11]! - states[po + 11]!, wz = states[co + 12]! - states[po + 12]!;
        let Tx = 0, Ty = 0, Tz = 0;
        const v8 = s[8]!, v9 = s[9]!, v10 = s[10]!;
        if (!hinge[j]) {
          // W1 = W·CS1 (CS1 = conj of cs1i)
          qmul(s[0]!, s[1]!, s[2]!, s[3]!, -cs1i[k4]!, -cs1i[k4 + 1]!, -cs1i[k4 + 2]!, cs1i[k4 + 3]!, s, 4);
        }
        for (let m = 0; m < n; m++) {
          const val = m === 0 ? v8 : m === 1 ? v9 : v10;
          // axis of this coordinate in world
          if (hinge[j]) qrot(s[0]!, s[1]!, s[2]!, s[3]!, axis[a]!, axis[a + 1]!, axis[a + 2]!, tv, 0);
          else if (m === 0) qrot(s[4]!, s[5]!, s[6]!, s[7]!, 0, 1, 0, tv, 0);
          else if (m === 1) qrot(s[4]!, s[5]!, s[6]!, s[7]!, 0, 0, 1, tv, 0);
          else {
            // twist axis: the child's constraint X = C·Rc0⁻¹·CS2·X
            qmul(cx, cy, cz, cw, rc0i[k4]!, rc0i[k4 + 1]!, rc0i[k4 + 2]!, rc0i[k4 + 3]!, s, 12);
            const ax = s[12]!, ay = s[13]!, az = s[14]!, aw = s[15]!;
            qmul(ax, ay, az, aw, cs2[k4]!, cs2[k4 + 1]!, cs2[k4 + 2]!, cs2[k4 + 3]!, s, 12);
            qrot(s[12]!, s[13]!, s[14]!, s[15]!, 1, 0, 0, tv, 0);
          }
          const rate = wx * tv[0]! + wy * tv[1]! + wz * tv[2]!;
          const Ieff = dG ? iP[a + m]! : 1 / (1 / iC[a + m]! + 1 / iP[a + m]!);
          for (let side = 0; side < 2; side++) {
            const B = side === 0 ? bHi[a + m]! : bLo[a + m]!;
            if (!(B > 0)) continue;
            const x = side === 0 ? val - (hi[a + m]! - B) : lo[a + m]! + B - val;
            if (!(x > 0)) continue;
            const sgn = side === 0 ? 1 : -1; // +1: limit in the + direction of the axis
            const sN = Math.min(2, x / B);
            const T0 = kScale * tmax[j]!;
            const ts = T0 * sN * sN;
            const kk = (2 * T0 * sN) / B;
            const v = sgn * rate; // speed into the limit
            const cc = v > 0 ? 2 * END_ZETA * Math.sqrt(kk * Ieff) : 0;
            let tau: number;
            if (limp) {
              // limp: damping of the arrival only (continuous, zero at rest), so a resting body can sleep
              if (!(v > LIMP_MIN_RATE)) continue;
              tau = (cc * (v - LIMP_MIN_RATE)) / (1 + (cc * dt) / Ieff);
            } else tau = (ts + (kk * dt + cc) * v) / (1 + (cc * dt + kk * dt * dt) / Ieff);
            if (!(tau > 0)) continue;
            if (tau > TAU_CAP * tmax[j]!) tau = TAU_CAP * tmax[j]!;
            // restoring: on the child against the limit direction
            Tx -= sgn * tau * tv[0]!;
            Ty -= sgn * tau * tv[1]!;
            Tz -= sgn * tau * tv[2]!;
          }
        }
        const mag = hypot3(Tx, Ty, Tz);
        if (!(mag > 0)) continue;
        if (!backend.isActive(bodies[c]!) && !backend.isActive(bodies[p]!)) continue; // asleep: leave it asleep
        torque[j] = mag;
        tv[0] = Tx; tv[1] = Ty; tv[2] = Tz;
        backend.addTorque(bodies[c]!, tv as unknown as [number, number, number]);
        tv[0] = -Tx; tv[1] = -Ty; tv[2] = -Tz;
        backend.addTorque(bodies[p]!, tv as unknown as [number, number, number]);
      }
    },
  };
}
