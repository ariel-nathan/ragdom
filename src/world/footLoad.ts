/**
 * Per-foot ground reaction estimate from the ankle joint reactions, for backends whose contact
 * buffer carries no impulses (Jolt: capabilities.contactImpulses = false).
 *
 * Newton-Euler on the foot body over the last step (impulses, world frame):
 *   m·Δv = J_ground + J_ankle + m·g·dt                       (linear)
 *   0   ≈ L_ground + L_ankle + (a − x) × J_ankle             (angular about the foot COM x;
 *                                                             the foot's I·Δω is neglected)
 * J_ankle / L_ankle come from PhysicsBackend.readJointReactions (impulse on the child = foot,
 * linear part acting at the joint anchor a). J_ground is the total ground impulse on the foot and
 * the centre of pressure c follows from (c − x) × J_ground = L_ground with c.y = the mean height
 * of the foot's contact points.
 *
 * The total normal impulse J_ground·n is then split over the foot's (non-self) contact points with
 * the least-norm weights whose weighted mean point is the CoP (weights clamped to >= 0, so a CoP
 * outside the contact patch is pulled to its edge), and written into the contact impulse slot
 * (CONTACT_STRIDE offset 8). Per-foot TOTALS are physically meaningful (measured: two-foot sum
 * within 0.1 % of M·g standing); the per-point split is a model, not solver output.
 * Allocation-free after construction.
 */
import { CONTACT_STRIDE } from '../backend/types.js';
import type { PhysicsBackend } from '../backend/types.js';
import { STATE_STRIDE } from '../core/types.js';
import type { RigInfo } from '../rig/types.js';
import type { PartContacts } from '../sensors/types.js';

const G_Y = -9.81;
const MAX_PTS = 64;

export class FootLoadEstimator {
  private readonly feet: Int32Array; // part indices [L, R]
  private readonly ankles: Int32Array; // backend joint handles [L, R]
  private readonly mass = new Float64Array(2);
  private readonly anchorLocal = new Float64Array(6); // ankle anchor in the foot body frame
  private readonly prevVel = new Float64Array(6);
  private hasPrev = false;
  private readonly react = new Float32Array(12);
  private readonly idx = new Int32Array(MAX_PTS);
  private readonly w = new Float64Array(MAX_PTS);
  /** Last estimate per foot: total ground impulse (N·s, world xyz) and CoP (world xyz). */
  readonly impulse = new Float64Array(6);
  readonly cop = new Float64Array(6);
  readonly valid = new Uint8Array(2);

  constructor(rig: RigInfo, joints: Int32Array) {
    this.feet = Int32Array.of(rig.footL, rig.footR);
    this.ankles = new Int32Array(2);
    for (let s = 0; s < 2; s++) {
      const f = this.feet[s]!;
      const j = rig.partJoint[f]!;
      this.ankles[s] = joints[j]!;
      this.mass[s] = rig.partMass[f]!;
      const jd = rig.def.parts[f]!.joint!;
      // anchor (rest, world) into the foot's rest body frame
      const px = jd.anchor[0] - rig.partRestPosition[3 * f]!;
      const py = jd.anchor[1] - rig.partRestPosition[3 * f + 1]!;
      const pz = jd.anchor[2] - rig.partRestPosition[3 * f + 2]!;
      const qx = -rig.partRestRotation[4 * f]!, qy = -rig.partRestRotation[4 * f + 1]!, qz = -rig.partRestRotation[4 * f + 2]!, qw = rig.partRestRotation[4 * f + 3]!;
      rot(qx, qy, qz, qw, px, py, pz, this.anchorLocal, 3 * s);
    }
  }

  /** Forget the previous velocity (after a teleport / reset). */
  reset(): void {
    this.hasPrev = false;
  }

  /**
   * Estimate from the step that just ran. `states` = part states AFTER that step,
   * `contacts` = the character's part contacts of that step (impulse slots are written).
   */
  update(be: PhysicsBackend, states: Float32Array, contacts: PartContacts, dt: number): void {
    be.readJointReactions(this.ankles, this.react);
    const re = this.react, data = contacts.data as Float32Array;
    for (let s = 0; s < 2; s++) {
      const f = this.feet[s]!, o = f * STATE_STRIDE, m = this.mass[s]!;
      const vx = states[o + 7]!, vy = states[o + 8]!, vz = states[o + 9]!;
      let dvx = 0, dvy = 0, dvz = 0;
      if (this.hasPrev) {
        dvx = vx - this.prevVel[3 * s]!;
        dvy = vy - this.prevVel[3 * s + 1]!;
        dvz = vz - this.prevVel[3 * s + 2]!;
      }
      this.prevVel[3 * s] = vx;
      this.prevVel[3 * s + 1] = vy;
      this.prevVel[3 * s + 2] = vz;
      const k = 6 * s;
      const jax = re[k]!, jay = re[k + 1]!, jaz = re[k + 2]!;
      const Jx = m * dvx - jax, Jy = m * dvy - jay - m * G_Y * dt, Jz = m * dvz - jaz;
      // anchor arm (world) = R_foot · anchorLocal
      const xx = states[o]!, xy = states[o + 1]!, xz = states[o + 2]!;
      const ax = this.anchorLocal[3 * s]!, ay = this.anchorLocal[3 * s + 1]!, az = this.anchorLocal[3 * s + 2]!;
      const ar = this.cop; // scratch: arm into cop[k3..]
      const k3 = 3 * s;
      rot(states[o + 3]!, states[o + 4]!, states[o + 5]!, states[o + 6]!, ax, ay, az, ar, k3);
      const rx = ar[k3]!, ry = ar[k3 + 1]!, rz = ar[k3 + 2]!;
      // L_ground = −L_ankle − r × J_ankle
      const Lx = -re[k + 3]! - (ry * jaz - rz * jay);
      const Lz = -re[k + 5]! - (rx * jay - ry * jax);
      this.impulse[k3] = Jx;
      this.impulse[k3 + 1] = Jy;
      this.impulse[k3 + 2] = Jz;
      // this foot's ground contacts (exclude self-contacts)
      let n = 0, cy = 0, nx = 0, ny = 0, nz = 0;
      for (let i = 0; i < contacts.count && n < MAX_PTS; i++) {
        if (contacts.part[i] !== f || contacts.self[i]) continue;
        this.idx[n++] = i;
        const d = i * CONTACT_STRIDE;
        cy += data[d + 1]!;
        nx += data[d + 3]!;
        ny += data[d + 4]!;
        nz += data[d + 5]!;
      }
      if (n === 0 || !(Jy > 1e-4)) {
        this.valid[s] = 0;
        this.cop[k3] = xx;
        this.cop[k3 + 1] = xy;
        this.cop[k3 + 2] = xz;
        continue;
      }
      cy /= n;
      // centre of pressure: (c − x) × J = L with c.y = cy
      const py = cy - xy;
      const pz = (py * Jz - Lx) / Jy;
      const px = (Lz + py * Jx) / Jy;
      const cx = xx + px, cz = xz + pz;
      this.cop[k3] = cx;
      this.cop[k3 + 1] = cy;
      this.cop[k3 + 2] = cz;
      this.valid[s] = 1;
      // total normal impulse along the mean contact normal
      const nl = Math.hypot(nx, ny, nz) || 1;
      const jn = Math.max(0, (Jx * nx + Jy * ny + Jz * nz) / nl);
      // least-norm weights with sum 1 and weighted mean (x, z) = CoP
      let mx = 0, mz = 0;
      for (let t = 0; t < n; t++) {
        const d = this.idx[t]! * CONTACT_STRIDE;
        mx += data[d]!;
        mz += data[d + 2]!;
      }
      mx /= n;
      mz /= n;
      let sxx = 0, sxz = 0, szz = 0;
      for (let t = 0; t < n; t++) {
        const d = this.idx[t]! * CONTACT_STRIDE;
        const ex = data[d]! - mx, ez = data[d + 2]! - mz;
        sxx += ex * ex;
        sxz += ex * ez;
        szz += ez * ez;
      }
      sxx /= n;
      sxz /= n;
      szz /= n;
      const det = sxx * szz - sxz * sxz;
      const tx = cx - mx, tz = cz - mz;
      let gx = 0, gz = 0;
      if (det > 1e-12) {
        gx = (szz * tx - sxz * tz) / det;
        gz = (-sxz * tx + sxx * tz) / det;
      } else if (sxx + szz > 1e-12) {
        // collinear points: fit along the principal direction only
        const tr = sxx + szz;
        gx = tx / tr;
        gz = tz / tr;
      }
      let sum = 0;
      for (let t = 0; t < n; t++) {
        const d = this.idx[t]! * CONTACT_STRIDE;
        const wt = Math.max(0, 1 + gx * (data[d]! - mx) + gz * (data[d + 2]! - mz));
        this.w[t] = wt;
        sum += wt;
      }
      if (!(sum > 0)) {
        for (let t = 0; t < n; t++) this.w[t] = 1;
        sum = n;
      }
      for (let t = 0; t < n; t++) data[this.idx[t]! * CONTACT_STRIDE + 8] = (jn * this.w[t]!) / sum;
    }
    this.hasPrev = true;
  }
}

function rot(qx: number, qy: number, qz: number, qw: number, vx: number, vy: number, vz: number, out: Float64Array, o: number): void {
  // v' = v + 2w(q×v) + 2 q×(q×v)
  const tx = 2 * (qy * vz - qz * vy), ty = 2 * (qz * vx - qx * vz), tz = 2 * (qx * vy - qy * vx);
  out[o] = vx + qw * tx + (qy * tz - qz * ty);
  out[o + 1] = vy + qw * ty + (qz * tx - qx * tz);
  out[o + 2] = vz + qw * tz + (qx * ty - qy * tx);
}
