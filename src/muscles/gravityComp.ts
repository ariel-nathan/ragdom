/**
 * Gravity-compensation feed-forward of the muscle layer (MuscleOptions.gravityCompensation; off by default).
 *
 * Each driven joint gets, on top of its spring, the torque that holds still everything it carries, so a loaded
 * joint does not have to sag to make its spring produce that torque (static inverse dynamics; Coros, Beaudoin and
 * van de Panne 2010 use the same idea as virtual-force gravity compensation, Geijtenbeek and Pronost 2012 survey it).
 *
 * Re-rooting at whatever carries the body comes out of one formula. For joint j (child part c, joint centre p_j) the
 * external vertical forces on the child's subtree S_c are the gravity of its parts and the support forces on them,
 * and the joint must supply
 *     τ_j = −Σ_{i∈S_c} (x_i − p_j) × f_i                      (world, the torque on the child)
 * with f_i = −m_i·s·g·ŷ at each part's centre of mass and an upward support force on every part that touches
 * something:
 *   - s, the share of the weight that is carried, comes from the COM's vertical acceleration, s = 1 + a_y/g clamped
 *     to [0, 1] and low-pass filtered: 1 at rest whatever holds the body (ground, a pinned part, a grab), 0 in free
 *     fall (nothing has to be held: all parts fall together), a landing is clamped to 1;
 *   - the carried weight s·M·g is split between the touching parts in proportion to their measured vertical contact
 *     forces (low-pass filtered; a part that leaves contact drops out at once). What the contacts do not carry (a pin,
 *     a grab) is held at the root, i.e. plain pelvis-rooted compensation;
 *   - each touching part's force acts below that part's own centre of mass, all shifted by one common offset so that
 *     the combined centre of pressure lies under the COM (for two feet: the lever rule with the measured split). That
 *     is the static equilibrium the joints are asked to hold. Not the measured centre of pressure, and nothing clamped
 *     into the contact patch: both follow the drives' own effect (a foot rolling onto its toe moves its patch), feed it
 *     back into the feed-forward, and a crouching statue rocked off its feet with either (probe, scripts/dev history).
 * So standing on two feet a stance-leg joint holds the rest of the body over its foot (the chain re-rooted at the
 * stance foot), an arm joint holds its arm (no contact in its subtree), and kneeling, a hand on the ground or lying
 * work the same way with those contacts. Only vertical forces enter, so per part three sums (Fy, Σx·Fy, Σz·Fy),
 * accumulated leaves-to-root, give every joint's torque in O(parts).
 *
 * Applied as momentum-conserving internal torque pairs (+τ on the child, −τ on the parent; one addTorque per part).
 * Per joint it is
 *   - scaled by the tone like a muscle torque: × min(1, tone / toneFull), and zero below the motor-off tone (a limp
 *     body still folds);
 *   - projected on the hinge axis for hinges (the constraint carries the rest anyway);
 *   - clamped to torqueFraction · jointMaxTorque · torqueScale (strength and injury capability come in through
 *     torqueScale); with shareLimit the motor's own limit is lowered by what the feed-forward uses, so spring plus
 *     feed-forward never exceed the joint's peak torque (rig limits unchanged);
 *   - multiplied by the frame's per-joint gravityScale (ControlFrame.gravityScale, default 1: a layer sets 0 where
 *     gravity is meant to act, e.g. a controlled descent), and limited to the joints of the `regions` / `joints`
 *     mask when one is given (e.g. ['arm']);
 *   - skipped where a behaviour already does its own feed-forward: a joint whose child part receives a torque assist
 *     in the frame is left to that behaviour (bodyBalanceB, the old balancer and the walking layer emit their
 *     virtual-force and gravity torques as such pairs; nothing else in the library writes torque assists), so the two
 *     never compensate the same joint twice. Under bodyBalanceB or walking this leaves the clavicles, shoulders, elbows
 *     and wrists (and any leg or trunk joint the behaviour does not torque that step) to the muscle layer.
 * Allocation-free per step.
 */
import type { PhysicsBackend } from '../backend/types.js';
import type { ControlFrame } from '../behaviours/types.js';
import { TONE_MAX } from '../behaviours/types.js';
import type { RigInfo } from '../rig/types.js';
import type { PartContacts } from '../sensors/types.js';
import { CONTACT_STRIDE } from '../backend/types.js';
import { GRAVITY, STATE_STRIDE } from '../core/types.js';
import { hypot3 } from '../core/math.js';

export interface GravityCompensationOptions {
  /** Overall scale (0 = off: the whole path is skipped). Typical 1. */
  readonly scale?: number;
  /** Effective tone at and above which the full compensation applies (linear below). Default 0.25. */
  readonly toneFull?: number;
  /** Per-joint cap as a fraction of jointMaxTorque · torqueScale. Default 0.85. */
  readonly torqueFraction?: number;
  /** Lower the motor's torque limit by the feed-forward used so the sum stays within the joint's peak. Default true. */
  readonly shareLimit?: boolean;
  /** Time constant (s) of the carried-weight share and contact-split filters. Default 0.05. */
  readonly supportTau?: number;
  /** Leave joints whose child part gets a behaviour torque assist to that behaviour. Default true. */
  readonly yieldToBehaviours?: boolean;
  /**
   * Joint mask: only joints whose rig region starts with one of these (e.g. ['arm']: clavicles, shoulders, elbows,
   * wrists) or whose name is listed in `joints` are compensated. Both unset: every joint.
   */
  readonly regions?: readonly string[];
  readonly joints?: readonly string[];
}

export interface GravityCompensation {
  /** Per joint, the feed-forward torque applied in the last step (world, on the child, 3 per joint). */
  readonly torque: Float64Array;
  /** Per joint, its magnitude (N·m). */
  readonly magnitude: Float64Array;
  /** Carried share of the body weight used in the last step (0..1). */
  readonly support: number;
  /**
   * Compute and apply this step's feed-forward. `drives` (stiffness, damping, maxTorque per joint, already filled
   * for this frame) gets its maxTorque lowered when shareLimit is on.
   */
  apply(frame: ControlFrame, states: Float32Array, contacts: PartContacts | undefined, dt: number, drives: Float32Array, minTone: number): void;
  reset(): void;
}

export function createGravityCompensation(backend: PhysicsBackend, rig: RigInfo, bodies: Int32Array, o: GravityCompensationOptions): GravityCompensation {
  const P = rig.partCount, J = rig.jointCount, S = STATE_STRIDE;
  const scale = Math.max(0, o.scale ?? 1);
  const toneFull = Math.max(1e-6, o.toneFull ?? 0.25);
  const frac = Math.max(0, o.torqueFraction ?? 0.85);
  const share = o.shareLimit ?? true;
  const tau = Math.max(0, o.supportTau ?? 0.05);
  const yieldB = o.yieldToBehaviours ?? true;
  const M = rig.totalMass, Mg = M * GRAVITY;
  // joint mask (regions by prefix, joints by name; neither given → all)
  const mask = new Uint8Array(J);
  for (let j = 0; j < J; j++) {
    const none = o.regions === undefined && o.joints === undefined;
    const byRegion = o.regions !== undefined && o.regions.some((r) => rig.jointRegion[j]!.startsWith(r));
    const byName = o.joints !== undefined && o.joints.includes(rig.jointNames[j]!);
    mask[j] = none || byRegion || byName ? 1 : 0;
  }

  // joint anchor and hinge axis in the child's body frame
  const anchorLocal = new Float64Array(J * 3);
  const axisLocal = new Float64Array(J * 3);
  const isHinge = new Uint8Array(J);
  const jParent = new Int32Array(J);
  for (let j = 0; j < J; j++) {
    const c = rig.jointChild[j]!;
    jParent[j] = rig.partParent[c]!;
    const jd = rig.def.parts[c]!.joint!;
    const qx = -rig.partRestRotation[4 * c]!, qy = -rig.partRestRotation[4 * c + 1]!, qz = -rig.partRestRotation[4 * c + 2]!, qw = rig.partRestRotation[4 * c + 3]!;
    rot(qx, qy, qz, qw, jd.anchor[0] - rig.partRestPosition[3 * c]!, jd.anchor[1] - rig.partRestPosition[3 * c + 1]!, jd.anchor[2] - rig.partRestPosition[3 * c + 2]!, anchorLocal, 3 * j);
    if (jd.type === 'hinge') {
      isHinge[j] = 1;
      const a = jd.axis, l = hypot3(a[0], a[1], a[2]) || 1;
      rot(qx, qy, qz, qw, a[0] / l, a[1] / l, a[2] / l, axisLocal, 3 * j);
    }
  }
  // per part: measured vertical contact force (raw, filtered); external-force sums (Fy, Σx·Fy, Σz·Fy) of the subtree
  const cF = new Float64Array(P), cFf = new Float64Array(P);
  const sF = new Float64Array(P), sX = new Float64Array(P), sZ = new Float64Array(P);
  const claimed = new Uint8Array(P);
  const partT = new Float64Array(P * 3);
  const torque = new Float64Array(J * 3);
  const magnitude = new Float64Array(J);
  const tmp = new Float64Array(3);
  const vec: [number, number, number] = [0, 0, 0];
  // filter state in a typed array: doubles written to closure variables or object fields are boxed by V8 (a heap
  // allocation per write); [0] carried share (< 0: not initialised), [1] previous COM vertical velocity
  const sv = new Float64Array(2);
  sv[0] = -1;

  const gc: GravityCompensation = {
    torque, magnitude,
    get support() { return sv[0]! < 0 ? 0 : sv[0]!; },
    apply(frame, st, contacts, dt, drives, minTone) {
      const alpha = tau > 0 && dt > 0 ? Math.min(1, dt / tau) : 1;
      // 1. whole-body COM and its vertical velocity
      let cx = 0, cz = 0, vy = 0;
      for (let p = 0; p < P; p++) {
        const m = rig.partMass[p]!, b = p * S;
        cx += m * st[b]!; cz += m * st[b + 2]!; vy += m * st[b + 8]!;
      }
      cx /= M; cz /= M; vy /= M;
      // 2. carried share of the weight
      let support = sv[0]!;
      if (support >= 0 && dt > 0) {
        let s = 1 + (vy - sv[1]!) / (dt * GRAVITY);
        s = s > 1 ? 1 : s > 0 ? s : 0;
        support += (s - support) * alpha;
      } else support = 1;
      sv[0] = support;
      sv[1] = vy;
      // 3. measured vertical contact force per part (non-self, last step), filtered
      cF.fill(0);
      if (contacts !== undefined && dt > 0) {
        const d = contacts.data, inv = 1 / dt;
        for (let i = 0; i < contacts.count; i++) {
          if (contacts.self[i] === 1) continue;
          const k = i * CONTACT_STRIDE;
          const fy = d[k + 8]! * inv * d[k + 4]!;
          if (!(fy > 0)) continue;
          const p = contacts.part[i]!;
          cF[p] = cF[p]! + fy;
        }
      }
      let W = 0, mx = 0, mz = 0;
      for (let p = 0; p < P; p++) {
        if (cF[p] === 0) { cFf[p] = 0; continue; }
        const w = cFf[p] = cFf[p]! + (cF[p]! - cFf[p]!) * alpha;
        W += w; mx += w * st[p * S]!; mz += w * st[p * S + 2]!;
      }
      // contacts carry at most support·M·g (the rest is held at the root); their common shift puts the combined
      // centre of pressure under the COM
      const Ws = support * Mg;
      const cs = W > Ws ? Ws / W : W > 0 ? 1 : 0;
      const ox = W > 0 ? cx - mx / W : 0, oz = W > 0 ? cz - mz / W : 0;
      const gs = support * GRAVITY;
      // 4. per part external vertical forces, then subtree sums (parents precede children)
      for (let p = 0; p < P; p++) {
        const b = p * S, x = st[b]!, z = st[b + 2]!;
        const fg = -rig.partMass[p]! * gs;
        const fc = cs * cFf[p]!;
        sF[p] = fg + fc;
        sX[p] = fg * x + fc * (x + ox);
        sZ[p] = fg * z + fc * (z + oz);
      }
      for (let p = P - 1; p > 0; p--) {
        const q = rig.partParent[p]!;
        if (q < 0) continue;
        sF[q] = sF[q]! + sF[p]!; sX[q] = sX[q]! + sX[p]!; sZ[q] = sZ[q]! + sZ[p]!;
      }
      // 5. parts already torqued by a behaviour
      claimed.fill(0);
      if (yieldB) {
        const a = frame.assists;
        for (let i = 0; i < a.count; i++) {
          if (a.kind[i] !== 1) continue;
          const p = a.part[i]!;
          if (p >= 0 && p < P) claimed[p] = 1;
        }
      }
      // 6. per joint torque, scaled (tone, frame.gravityScale), projected, clamped; paired onto the parts
      partT.fill(0);
      const gsc = frame.gravityScale;
      for (let j = 0; j < J; j++) {
        const c = rig.jointChild[j]!;
        const j3 = 3 * j;
        torque[j3] = 0; torque[j3 + 1] = 0; torque[j3 + 2] = 0; magnitude[j] = 0;
        if (mask[j] === 0 || claimed[c] === 1) continue;
        let fs = gsc === undefined ? 1 : gsc[j]!;
        if (!(fs > 0)) continue; // 0, negative or NaN: off for this joint
        let tone = frame.tone[j]! * frame.toneScale[j]!;
        if (!(tone > 0)) tone = 0;
        if (tone > TONE_MAX) tone = TONE_MAX;
        if (tone < minTone) continue;
        if (fs > 4) fs = 4;
        const g = scale * fs * (tone < toneFull ? tone / toneFull : 1);
        // joint centre (world) from the child's pose
        const b = c * S;
        const qx = st[b + 3]!, qy = st[b + 4]!, qz = st[b + 5]!, qw = st[b + 6]!;
        rot(qx, qy, qz, qw, anchorLocal[j3]!, anchorLocal[j3 + 1]!, anchorLocal[j3 + 2]!, tmp, 0);
        const px = tmp[0]! + st[b]!, pz = tmp[2]! + st[b + 2]!;
        // τ = −(M_ext − p × F_ext) with M_ext = Σ x × (0, fy, 0) = (−Σz·fy, 0, Σx·fy)
        let tx = g * (sZ[c]! - pz * sF[c]!), ty = 0, tz = g * (px * sF[c]! - sX[c]!);
        if (isHinge[j] === 1) {
          rot(qx, qy, qz, qw, axisLocal[j3]!, axisLocal[j3 + 1]!, axisLocal[j3 + 2]!, tmp, 0);
          const ax = tmp[0]!, ay = tmp[1]!, az = tmp[2]!;
          const dd = tx * ax + tz * az;
          tx = dd * ax; ty = dd * ay; tz = dd * az;
        }
        let n = Math.sqrt(tx * tx + ty * ty + tz * tz);
        if (!(n > 1e-9)) continue;
        const lim = frac * rig.jointMaxTorque[j]! * Math.max(0, frame.torqueScale[j]!);
        if (n > lim) {
          const r = lim > 0 ? lim / n : 0;
          tx *= r; ty *= r; tz *= r; n = lim;
        }
        torque[j3] = tx; torque[j3 + 1] = ty; torque[j3 + 2] = tz; magnitude[j] = n;
        const pp = jParent[j]!;
        partT[3 * c] = partT[3 * c]! + tx; partT[3 * c + 1] = partT[3 * c + 1]! + ty; partT[3 * c + 2] = partT[3 * c + 2]! + tz;
        partT[3 * pp] = partT[3 * pp]! - tx; partT[3 * pp + 1] = partT[3 * pp + 1]! - ty; partT[3 * pp + 2] = partT[3 * pp + 2]! - tz;
        if (share) {
          const k = j3 + 2; // drives: 3 floats per joint, the third is maxTorque
          const m = drives[k]! - n;
          drives[k] = m > 0 ? m : 0;
        }
      }
      for (let p = 0; p < P; p++) {
        const x = partT[3 * p]!, y = partT[3 * p + 1]!, z = partT[3 * p + 2]!;
        if (Math.abs(x) + Math.abs(y) + Math.abs(z) < 1e-9) continue;
        vec[0] = x; vec[1] = y; vec[2] = z;
        backend.addTorque(bodies[p]!, vec);
      }
    },
    reset() {
      sv[0] = -1;
      sv[1] = 0;
      cFf.fill(0);
      torque.fill(0);
      magnitude.fill(0);
    },
  };
  return gc;
}

/** Rotate (vx, vy, vz) by unit quaternion (x, y, z, w) into out[o..o+2]. */
function rot(x: number, y: number, z: number, w: number, vx: number, vy: number, vz: number, out: Float64Array, o: number): void {
  const tx = 2 * (y * vz - z * vy), ty = 2 * (z * vx - x * vz), tz = 2 * (x * vy - y * vx);
  out[o] = vx + w * tx + (y * tz - z * ty);
  out[o + 1] = vy + w * ty + (z * tx - x * tz);
  out[o + 2] = vz + w * tz + (x * ty - y * tx);
}
