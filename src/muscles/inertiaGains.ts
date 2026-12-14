/**
 * Inertia-scaled muscle gains (MuscleOptions.inertiaGains; off by default): a diagonal computed-torque PD.
 *
 * Today each joint's spring is k = jointStiffness · tone and its damping c = 2ζ·sqrt(k · I_rest), with I_rest the
 * rest-pose inertia of everything distal to the joint (rig.jointChainInertia, worst joint axis). So the natural
 * frequency ω = sqrt(k / I) and the damping ratio are right only in the rest pose: a folded arm (smaller I) is
 * driven faster and over-damped, a loaded or re-rooted chain (larger I) slower and under-damped.
 *
 * With this option both gains are multiplied each step by r = I(q) / I_rest, I(q) the effective inertia in the
 * current pose, so that ω and ζ stay what the rig and the behaviour asked for in every pose (k = ω²·I(q),
 * c = 2ζω·I(q): the PD of computed-torque control with the mass matrix replaced by its diagonal; Khatib 1987,
 * Hogan 1985 for the impedance view). I(q) is the moment of inertia, about the joint centre along the joint's own
 * axes (worst axis, as for I_rest), of
 *   - the child's subtree (parts' own inertia rotated to world plus the parallel-axis term), or
 *   - with `reroot` (off by default), when that subtree carries the body (a supporting contact in it: a stance leg's ankle, knee
 *     and hip), the rest of the body about the same point: what the joint actually swings is then the body over
 *     the planted foot, not the foot. With both feet down the loop is closed and this is an upper bound.
 * Per part three moments and the 3×3 composite inertia (about the pelvis, for precision) are accumulated
 * leaves-to-root, O(parts) per step; r is clamped to [ratioMin, ratioMax] and low-pass filtered (tau).
 *
 * Overshoot guard: with an overestimated I(q) (the closed loop of two stance feet) the real ζ is higher than asked
 * (over-damped: no overshoot); with an underestimated one it is lower and the joint rings. So with `guard` the
 * damping is never scaled below its rest value (c × max(r, 1)): where the pose lowers the inertia the joint gets
 * softer but not less damped. Jolt's spring is implicit (Catto soft constraint), so no gain makes a step unstable;
 * what is guarded against is overshoot, not divergence.
 * Allocation-free per step.
 */
import type { ControlFrame } from '../behaviours/types.js';
import type { RigInfo } from '../rig/types.js';
import type { PartContacts } from '../sensors/types.js';
import { CONTACT_STRIDE } from '../backend/types.js';
import { STATE_STRIDE } from '../core/types.js';
import { hypot3 } from '../core/math.js';

export interface InertiaGainsOptions {
  /**
   * Lower clamp of r = I(q) / I_rest. Default 1 (gains are only raised, never lowered): measured, a folded chain
   * (elbow bent 120° under a shoulder step, knee bent 100° under a hip step) responded no better with r < 1 (with
   * the guard it settled 2× slower: 0.35 vs 0.17 s; without it the same as the default gains).
   */
  readonly ratioMin?: number;
  /** Upper clamp of r. Default 4. */
  readonly ratioMax?: number;
  /**
   * Use the rest of the body as the inertia of a joint whose subtree carries a supporting contact. Default false:
   * standing, it gives r ≈ 3.6 at the hips, ≈ 64 at the knees and ≈ 1000 at the ankles, so the stance leg sits at
   * ratioMax (a 4× stiffer stance leg), which retunes standing balance rather than preserving its dynamics.
   */
  readonly reroot?: boolean;
  /** Never scale damping below its rest value. Default true. */
  readonly guard?: boolean;
  /** Time constant (s) of the ratio filter. Default 0.05. */
  readonly tau?: number;
}

export interface InertiaGains {
  /** Per joint, the ratio r applied in the last step. */
  readonly ratio: Float64Array;
  /** Scale this frame's drives (stiffness, damping, maxTorque per joint) in place. */
  apply(frame: ControlFrame, states: Float32Array, contacts: PartContacts | undefined, dt: number, drives: Float32Array): void;
  reset(): void;
}

export function createInertiaGains(rig: RigInfo, o: InertiaGainsOptions): InertiaGains {
  const P = rig.partCount, J = rig.jointCount, S = STATE_STRIDE;
  const rMin = Math.max(1e-3, o.ratioMin ?? 1);
  const rMax = Math.max(rMin, o.ratioMax ?? 4);
  const reroot = o.reroot ?? false;
  const guard = o.guard ?? true;
  const tau = Math.max(0, o.tau ?? 0.05);
  const diag = rig.partInertiaDiag;
  if (diag === undefined) throw new Error('inertiaGains needs rig.partInertiaDiag');

  // per joint: anchor and up to three axes in the child's body frame (hinge: 1 axis; swing-twist: swing1, swing2, twist)
  const anchorLocal = new Float64Array(J * 3);
  const axesLocal = new Float64Array(J * 9);
  const nAxes = new Uint8Array(J);
  const iRest = new Float64Array(J);
  for (let j = 0; j < J; j++) {
    const c = rig.jointChild[j]!;
    const jd = rig.def.parts[c]!.joint!;
    const R = rig.partRestRotation;
    const qx = -R[4 * c]!, qy = -R[4 * c + 1]!, qz = -R[4 * c + 2]!, qw = R[4 * c + 3]!;
    rot(qx, qy, qz, qw, jd.anchor[0] - rig.partRestPosition[3 * c]!, jd.anchor[1] - rig.partRestPosition[3 * c + 1]!, jd.anchor[2] - rig.partRestPosition[3 * c + 2]!, anchorLocal, 3 * j);
    const axes = jd.type === 'hinge' ? [jd.axis] : [jd.swing1.axis, jd.swing2.axis, jd.twistAxis];
    nAxes[j] = axes.length;
    for (let a = 0; a < axes.length; a++) {
      const v = axes[a]!, l = hypot3(v[0], v[1], v[2]) || 1;
      rot(qx, qy, qz, qw, v[0] / l, v[1] / l, v[2] / l, axesLocal, 9 * j + 3 * a);
    }
    iRest[j] = Math.max(1e-9, rig.jointChainInertia[j]!);
  }
  // per part subtree sums about the root part's position o: mass, first moment m·x, composite inertia
  // Jo = Σ (R·I·Rᵀ + m(|x|²E − x·xᵀ)) as xx, yy, zz, xy, xz, yz; and whether the subtree touches a support
  const sm = new Float64Array(P), sx = new Float64Array(P * 3), sj = new Float64Array(P * 6);
  const sup = new Uint8Array(P);
  const ratio = new Float64Array(J).fill(1);
  const tmp = new Float64Array(3);
  const first = new Uint8Array(1);
  first[0] = 1;
  const root = (() => { for (let p = 0; p < P; p++) if (rig.partParent[p]! < 0) return p; return 0; })();

  return {
    ratio,
    apply(frame, st, contacts, dt, drives) {
      void frame;
      const ox = st[root * S]!, oy = st[root * S + 1]!, oz = st[root * S + 2]!;
      // 1. per part own terms
      for (let p = 0; p < P; p++) {
        const b = p * S, m = rig.partMass[p]!;
        const x = st[b]! - ox, y = st[b + 1]! - oy, z = st[b + 2]! - oz;
        const qx = st[b + 3]!, qy = st[b + 4]!, qz = st[b + 5]!, qw = st[b + 6]!;
        // R·diag(I)·Rᵀ from the rotation matrix columns
        const xx = qx * qx, yy = qy * qy, zz = qz * qz, xy = qx * qy, xz = qx * qz, yz = qy * qz, wx = qw * qx, wy = qw * qy, wz = qw * qz;
        const r00 = 1 - 2 * (yy + zz), r01 = 2 * (xy - wz), r02 = 2 * (xz + wy);
        const r10 = 2 * (xy + wz), r11 = 1 - 2 * (xx + zz), r12 = 2 * (yz - wx);
        const r20 = 2 * (xz - wy), r21 = 2 * (yz + wx), r22 = 1 - 2 * (xx + yy);
        const a = diag[3 * p]!, bb = diag[3 * p + 1]!, c = diag[3 * p + 2]!;
        const r2 = x * x + y * y + z * z;
        const k6 = 6 * p;
        sj[k6] = a * r00 * r00 + bb * r01 * r01 + c * r02 * r02 + m * (r2 - x * x);
        sj[k6 + 1] = a * r10 * r10 + bb * r11 * r11 + c * r12 * r12 + m * (r2 - y * y);
        sj[k6 + 2] = a * r20 * r20 + bb * r21 * r21 + c * r22 * r22 + m * (r2 - z * z);
        sj[k6 + 3] = a * r00 * r10 + bb * r01 * r11 + c * r02 * r12 - m * x * y;
        sj[k6 + 4] = a * r00 * r20 + bb * r01 * r21 + c * r02 * r22 - m * x * z;
        sj[k6 + 5] = a * r10 * r20 + bb * r11 * r21 + c * r12 * r22 - m * y * z;
        sm[p] = m; sx[3 * p] = m * x; sx[3 * p + 1] = m * y; sx[3 * p + 2] = m * z;
        sup[p] = 0;
      }
      if (reroot && contacts !== undefined) {
        const d = contacts.data;
        for (let i = 0; i < contacts.count; i++) {
          if (contacts.self[i] === 1) continue;
          if (!(d[i * CONTACT_STRIDE + 8]! * d[i * CONTACT_STRIDE + 4]! > 0)) continue; // a vertical push
          sup[contacts.part[i]!] = 1;
        }
      }
      // 2. subtree sums (parents precede children)
      for (let p = P - 1; p > 0; p--) {
        const q = rig.partParent[p]!;
        if (q < 0) continue;
        sm[q] = sm[q]! + sm[p]!;
        for (let k = 0; k < 3; k++) sx[3 * q + k] = sx[3 * q + k]! + sx[3 * p + k]!;
        for (let k = 0; k < 6; k++) sj[6 * q + k] = sj[6 * q + k]! + sj[6 * p + k]!;
        if (sup[p] === 1) sup[q] = 1;
      }
      const alpha = first[0] === 1 || !(tau > 0) || !(dt > 0) ? 1 : Math.min(1, dt / tau);
      first[0] = 0;
      // 3. per joint effective inertia about its centre, worst of its axes
      for (let j = 0; j < J; j++) {
        const c = rig.jointChild[j]!, b = c * S;
        const qx = st[b + 3]!, qy = st[b + 4]!, qz = st[b + 5]!, qw = st[b + 6]!;
        rot(qx, qy, qz, qw, anchorLocal[3 * j]!, anchorLocal[3 * j + 1]!, anchorLocal[3 * j + 2]!, tmp, 0);
        const px = tmp[0]! + st[b]! - ox, py = tmp[1]! + st[b + 1]! - oy, pz = tmp[2]! + st[b + 2]! - oz;
        // inertia about p of a set with sums (m, mx, Jo): Jo − [2(p·mx)E − (p·mxᵀ + mx·pᵀ)] + m(|p|²E − p·pᵀ)
        const useRest = reroot && sup[c] === 1;
        let m = sm[c]!, mx = sx[3 * c]!, my = sx[3 * c + 1]!, mz = sx[3 * c + 2]!;
        let jxx = sj[6 * c]!, jyy = sj[6 * c + 1]!, jzz = sj[6 * c + 2]!, jxy = sj[6 * c + 3]!, jxz = sj[6 * c + 4]!, jyz = sj[6 * c + 5]!;
        if (useRest) {
          m = sm[root]! - m; mx = sx[3 * root]! - mx; my = sx[3 * root + 1]! - my; mz = sx[3 * root + 2]! - mz;
          jxx = sj[6 * root]! - jxx; jyy = sj[6 * root + 1]! - jyy; jzz = sj[6 * root + 2]! - jzz;
          jxy = sj[6 * root + 3]! - jxy; jxz = sj[6 * root + 4]! - jxz; jyz = sj[6 * root + 5]! - jyz;
        }
        const pm = px * mx + py * my + pz * mz, p2 = px * px + py * py + pz * pz;
        const ixx = jxx - 2 * pm + 2 * px * mx + m * (p2 - px * px);
        const iyy = jyy - 2 * pm + 2 * py * my + m * (p2 - py * py);
        const izz = jzz - 2 * pm + 2 * pz * mz + m * (p2 - pz * pz);
        const ixy = jxy + (px * my + mx * py) - m * px * py;
        const ixz = jxz + (px * mz + mx * pz) - m * px * pz;
        const iyz = jyz + (py * mz + my * pz) - m * py * pz;
        let worst = 0;
        for (let a = 0; a < nAxes[j]!; a++) {
          const k = 9 * j + 3 * a;
          rot(qx, qy, qz, qw, axesLocal[k]!, axesLocal[k + 1]!, axesLocal[k + 2]!, tmp, 0);
          const ax = tmp[0]!, ay = tmp[1]!, az = tmp[2]!;
          const I = ixx * ax * ax + iyy * ay * ay + izz * az * az + 2 * (ixy * ax * ay + ixz * ax * az + iyz * ay * az);
          if (I > worst) worst = I;
        }
        let r = worst / iRest[j]!;
        r = r < rMin ? rMin : r > rMax ? rMax : r;
        r = ratio[j]! + (r - ratio[j]!) * alpha;
        ratio[j] = r;
        const k3 = 3 * j;
        if (drives[k3] === 0) continue; // motor off
        drives[k3] = drives[k3]! * r;
        drives[k3 + 1] = drives[k3 + 1]! * (guard && r < 1 ? 1 : r);
      }
    },
    reset() {
      ratio.fill(1);
      first[0] = 1;
    },
  };
}

/** Rotate (vx, vy, vz) by unit quaternion (x, y, z, w) into out[o..o+2]. */
function rot(x: number, y: number, z: number, w: number, vx: number, vy: number, vz: number, out: Float64Array, o: number): void {
  const tx = 2 * (y * vz - z * vy), ty = 2 * (z * vx - x * vz), tz = 2 * (x * vy - y * vx);
  out[o] = vx + w * tx + (y * tz - z * ty);
  out[o + 1] = vy + w * ty + (z * tx - x * tz);
  out[o + 2] = vz + w * tz + (x * ty - y * tx);
}
