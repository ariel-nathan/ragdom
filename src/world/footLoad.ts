/**
 * Ground reaction estimate for every part of a character that touches something, for backends
 * whose contact buffer carries no impulses (Jolt: capabilities.contactImpulses = false).
 *
 * Over the step that just ran (impulses, world frame; x = part COM, H = I_world·ω its own angular
 * momentum, both read after the step; v̄, H̄ = means of the values before and after):
 *
 *  1. Per part, Newton–Euler with everything but contacts and joints known:
 *       K_i = m·Δv − m·g·dt + m·c·v̄·dt − E_i               (c = linear damping, E = API impulses)
 *       A_i = ΔH + c_a·H̄·dt − E^ang_i                       (about x_i; c_a = angular damping)
 *     K_i / A_i are the contact + joint impulse / angular impulse the part received. The damping,
 *     gravity and API terms (forces consumed by the step, impulses applied since the previous
 *     step) come from PhysicsBackend.readBodyExternals; without it c = c_a = 0, E = 0, g = −9.81 ŷ.
 *  2. Per touching part k, the joint reactions are removed (PhysicsBackend.readJointReactions;
 *     linear part acting at the joint anchor a, sign flipped for the parent):
 *       J_k = K_k − Σ R_j,   L_k = A_k − Σ (Lr_j + (a_j − x_k) × R_j)
 *     Jolt reports the LAST substep's constraint impulse scaled by the substep count, which is a
 *     poor estimate whenever the impulse is not spread evenly over the substeps (impacts, fast
 *     limb motion; the quality policy then also raises the substep count).
 *  3. Whole-body closure (exact up to the step discretisation): joint impulses cancel in the sums,
 *       J_tot = Σ_i K_i,   L_tot (about the COM c) = L_c(after) − L_c(before) − Σ (x_i − c) × X_i − Σ X^ang_i
 *     (X = gravity + damping + API impulses). The residuals J_tot − Σ J_k and then
 *     L_tot − Σ ((x_k − c) × J_k + L_k) are distributed over the touching parts in proportion to
 *     their estimated normal impulses (equally when none is positive). With one touching part the
 *     result is exact; with several, only the SPLIT relies on the joint reactions. Skipped (step 2
 *     only) on the first update after a reset, when a part is not dynamic, had its pose / velocity
 *     set, or carries joints other than the rig's (e.g. an attachment to the world).
 *  4. Per touching part, the centre of pressure on its contact plane (normal n = mean contact
 *     normal, through the mean contact point q):  c_raw = q + n × (L_k − (q − x_k) × J_k) / (n·J_k).
 *     This is `partCopRaw` (it lies outside the contact patch while the part rolls over an edge).
 *     The representable CoP `partCop` is c_raw if it lies inside the convex hull of the part's
 *     contact points, else the closest point of that hull. The normal impulse n·J_k (> 0) is split
 *     over the contact points with non-negative weights whose weighted mean is exactly `partCop`
 *     (least-norm weights, blended with barycentric ones where those would go negative; only the
 *     edge's two points carry load when clamped) and written into the contact impulse slot
 *     (CONTACT_STRIDE offset 8). Totals are physical; the per-point split is a model.
 *
 * Self-contacts are ignored (internal). Contacts with props / other characters count like ground.
 * Allocation-free after construction (the contact scratch grows once if the contact capacity does).
 */
import { BODY_EXTERNALS_STRIDE, CONTACT_STRIDE } from '../backend/types.js';
import type { PhysicsBackend } from '../backend/types.js';
import { STATE_STRIDE } from '../core/types.js';
import type { RigInfo } from '../rig/types.js';
import type { PartContacts } from '../sensors/types.js';

const G_Y = -9.81;
/** Contact points per part used for the split (extra points get no impulse). */
const MAX_PTS = 64;
/** Smallest normal impulse (N·s) for which a part gets a CoP / impulse. */
const JN_MIN = 1e-6;
const EXT = BODY_EXTERNALS_STRIDE;

export class GroundLoadEstimator {
  private readonly P: number;
  private readonly bodies: Int32Array;
  private readonly mass: Float64Array;
  private readonly inertia: Float64Array; // body-frame principal moments, 3 per part
  private readonly totalMass: number;
  // joints (rig order)
  private readonly jHandle: Int32Array;
  private readonly jChild: Int32Array;
  private readonly jParent: Int32Array;
  private readonly jAnchor: Float64Array; // anchor in the child body frame
  private readonly adjStart: Int32Array; // CSR: joints touching each part
  private readonly adjJoint: Int32Array;
  private readonly jMark: Int32Array; // joint -> slot in this update's reaction read, -1 none
  private readonly jList: Int32Array;
  private readonly jViews: Int32Array[];
  private readonly react: Float32Array;
  private readonly ext: Float32Array;
  // history
  private hasPrev = false;
  private readonly prevVel: Float64Array;
  private readonly prevH: Float64Array;
  /** Per part: asleep after the previous update (externals flag 4). */
  private readonly prevAsleep: Uint8Array;
  private readonly onset: Uint8Array;
  /** Per part: velocity used for this update (the state's, or the previous one on a sleep-onset step). */
  private readonly useVel: Float64Array;
  private readonly prevLc = new Float64Array(3);
  // per-update scratch
  private readonly curH: Float64Array;
  private readonly kinJ: Float64Array;
  private readonly kinL: Float64Array;
  private readonly extJ: Float64Array; // gravity + damping + API impulse per part (for the COM moment)
  private readonly extL: Float64Array;
  private readonly cnt: Int32Array;
  private readonly start: Int32Array;
  private readonly fill: Int32Array;
  private list = new Int32Array(512);
  private readonly touch: Int32Array; // touching parts this update
  private readonly nrm: Float64Array; // mean contact normal per part (unit)
  private readonly qpt: Float64Array; // mean contact point per part
  private readonly pu = new Float64Array(MAX_PTS);
  private readonly pv = new Float64Array(MAX_PTS);
  private readonly order = new Int32Array(MAX_PTS);
  private readonly hull = new Int32Array(2 * MAX_PTS + 2);
  private readonly w = new Float64Array(MAX_PTS);
  private readonly b = new Float64Array(MAX_PTS);
  /** Step-2 normal impulse per part (>= 0), the closure weights. */
  private readonly wjn: Float64Array;

  // ---- outputs (valid until the next update) --------------------------------------------
  /** Per part: total contact impulse on it over the last step (N·s, world xyz); 0 when not estimated. */
  readonly partImpulse: Float64Array;
  /** Per part: normal impulse n·J (N·s) split into its contact slots; 0 when not estimated. */
  readonly partNormalImpulse: Float64Array;
  /** Per part: representable CoP (world; the weighted mean of its slots); NaN when not estimated. */
  readonly partCop: Float64Array;
  /** Per part: unclamped CoP on its contact plane (world); NaN when not estimated. */
  readonly partCopRaw: Float64Array;
  /** Per part: 1 when estimated this update. */
  readonly partValid: Uint8Array;
  /** 1 when the whole-body closure (step 3) was applied this update. */
  closed = 0;
  /** Feet [L, R] views kept for older callers: impulse / cop 3 floats per foot, valid per foot. */
  readonly impulse = new Float64Array(6);
  readonly cop = new Float64Array(6);
  readonly valid = new Uint8Array(2);
  private readonly feet: Int32Array;

  constructor(rig: RigInfo, bodies: Int32Array, joints: Int32Array) {
    const P = rig.partCount;
    this.P = P;
    this.bodies = bodies;
    this.feet = Int32Array.of(rig.footL, rig.footR);
    this.mass = new Float64Array(P);
    this.inertia = new Float64Array(3 * P);
    let M = 0;
    const rid = rig.partInertiaDiag;
    for (let p = 0; p < P; p++) {
      this.mass[p] = rig.partMass[p]!;
      M += rig.partMass[p]!;
      if (rid && rid.length >= 3 * P) for (let k = 0; k < 3; k++) this.inertia[3 * p + k] = rid[3 * p + k]!;
    }
    this.totalMass = M;
    const J = rig.jointCount;
    this.jHandle = new Int32Array(J);
    this.jChild = new Int32Array(J);
    this.jParent = new Int32Array(J);
    this.jAnchor = new Float64Array(3 * J);
    const deg = new Int32Array(P);
    for (let j = 0; j < J; j++) {
      const c = rig.jointChild[j]!;
      const par = rig.partParent[c]!;
      this.jHandle[j] = joints[j]!;
      this.jChild[j] = c;
      this.jParent[j] = par;
      deg[c]!++;
      if (par >= 0) deg[par]!++;
      const jd = rig.def.parts[c]!.joint!;
      const px = jd.anchor[0] - rig.partRestPosition[3 * c]!;
      const py = jd.anchor[1] - rig.partRestPosition[3 * c + 1]!;
      const pz = jd.anchor[2] - rig.partRestPosition[3 * c + 2]!;
      rot(-rig.partRestRotation[4 * c]!, -rig.partRestRotation[4 * c + 1]!, -rig.partRestRotation[4 * c + 2]!, rig.partRestRotation[4 * c + 3]!, px, py, pz, this.jAnchor, 3 * j);
    }
    this.adjStart = new Int32Array(P + 1);
    for (let p = 0; p < P; p++) this.adjStart[p + 1] = this.adjStart[p]! + deg[p]!;
    this.adjJoint = new Int32Array(this.adjStart[P]!);
    const f = new Int32Array(P);
    for (let j = 0; j < J; j++) {
      const c = this.jChild[j]!, par = this.jParent[j]!;
      this.adjJoint[this.adjStart[c]! + f[c]!++] = j;
      if (par >= 0) this.adjJoint[this.adjStart[par]! + f[par]!++] = j;
    }
    this.jMark = new Int32Array(J).fill(-1);
    this.jList = new Int32Array(J);
    this.jViews = [];
    for (let n = 0; n <= J; n++) this.jViews.push(this.jList.subarray(0, n));
    this.react = new Float32Array(6 * J);
    this.ext = new Float32Array(EXT * P);
    this.prevVel = new Float64Array(3 * P);
    this.prevH = new Float64Array(3 * P);
    this.prevAsleep = new Uint8Array(P);
    this.onset = new Uint8Array(P);
    this.useVel = new Float64Array(3 * P);
    this.curH = new Float64Array(3 * P);
    this.kinJ = new Float64Array(3 * P);
    this.kinL = new Float64Array(3 * P);
    this.extJ = new Float64Array(3 * P);
    this.extL = new Float64Array(3 * P);
    this.cnt = new Int32Array(P);
    this.start = new Int32Array(P + 1);
    this.fill = new Int32Array(P);
    this.touch = new Int32Array(P);
    this.nrm = new Float64Array(3 * P);
    this.qpt = new Float64Array(3 * P);
    this.partImpulse = new Float64Array(3 * P);
    this.partNormalImpulse = new Float64Array(P);
    this.partCop = new Float64Array(3 * P).fill(Number.NaN);
    this.partCopRaw = new Float64Array(3 * P).fill(Number.NaN);
    this.partValid = new Uint8Array(P);
    this.wjn = new Float64Array(P);
    this.dropped = new Uint8Array(P);
  }

  /** Forget the previous velocities (after a teleport / reset). */
  reset(): void {
    this.hasPrev = false;
  }

  /**
   * Estimate from the step that just ran. `states` = part states AFTER that step, `contacts` =
   * the character's part contacts of that step (their impulse slots are written).
   */
  update(be: PhysicsBackend, states: Float32Array, contacts: PartContacts, dt: number): void {
    const P = this.P, st = states, ext = this.ext;
    const hasExt = be.readBodyExternals !== undefined;
    if (hasExt) be.readBodyExternals!(this.bodies, ext);
    let hist = this.hasPrev;
    let closable = hasExt;
    if (hasExt) {
      for (let p = 0; p < P; p++) {
        const fl = ext[EXT * p + 11]!;
        if ((fl & 2) !== 0) hist = false; // velocity / pose set from outside: no usable Δv
        if ((fl & 1) === 0 || ext[EXT * p + 12]! !== this.adjStart[p + 1]! - this.adjStart[p]!) closable = false;
      }
    }
    if (!hist) closable = false;
    // Sleep onset: the engine zeroed the velocities of the bodies it put to sleep at the end of
    // the step, so the step's Δv / ΔH would read that as a large impulse (one-frame CoP spike of
    // several cm on a character coming to rest). For a part that fell asleep during this step,
    // use its previous velocity / angular momentum as the end-of-step value (Δ = 0: it was at
    // rest to within the sleep threshold). Asleep for longer: the state's zero velocities are real.
    const uv = this.useVel;
    for (let p = 0; p < P; p++) {
      const o = p * STATE_STRIDE, k = 3 * p;
      const asleep = hasExt && (ext[EXT * p + 11]! & 4) !== 0 ? 1 : 0;
      const onset = asleep === 1 && this.prevAsleep[p] === 0 && hist;
      this.prevAsleep[p] = asleep;
      if (onset) { uv[k] = this.prevVel[k]!; uv[k + 1] = this.prevVel[k + 1]!; uv[k + 2] = this.prevVel[k + 2]!; this.onset[p] = 1; }
      else { uv[k] = st[o + 7]!; uv[k + 1] = st[o + 8]!; uv[k + 2] = st[o + 9]!; this.onset[p] = 0; }
    }

    // ---- 1. per-part balance, whole-body sums ---------------------------------------------
    const I = this.inertia, H = this.curH, kJ = this.kinJ, kL = this.kinL, eJ = this.extJ, eL = this.extL;
    let M = 0, cx = 0, cy = 0, cz = 0, Jtx = 0, Jty = 0, Jtz = 0;
    for (let p = 0; p < P; p++) {
      const o = p * STATE_STRIDE, m = this.mass[p]!, k = 3 * p, e = EXT * p;
      const qx = st[o + 3]!, qy = st[o + 4]!, qz = st[o + 5]!, qw = st[o + 6]!;
      // H = R diag(I) Rᵀ ω
      if (this.onset[p] === 1) {
        H[k] = this.prevH[k]!; H[k + 1] = this.prevH[k + 1]!; H[k + 2] = this.prevH[k + 2]!;
      } else {
        rot(-qx, -qy, -qz, qw, st[o + 10]!, st[o + 11]!, st[o + 12]!, H, k);
        rot(qx, qy, qz, qw, I[k]! * H[k]!, I[k + 1]! * H[k + 1]!, I[k + 2]! * H[k + 2]!, H, k);
      }
      const vx = uv[k]!, vy = uv[k + 1]!, vz = uv[k + 2]!;
      let dvx = 0, dvy = 0, dvz = 0, dhx = 0, dhy = 0, dhz = 0;
      let mvx = vx, mvy = vy, mvz = vz, mhx = H[k]!, mhy = H[k + 1]!, mhz = H[k + 2]!;
      if (hist) {
        const pvx = this.prevVel[k]!, pvy = this.prevVel[k + 1]!, pvz = this.prevVel[k + 2]!;
        const phx = this.prevH[k]!, phy = this.prevH[k + 1]!, phz = this.prevH[k + 2]!;
        dvx = vx - pvx; dvy = vy - pvy; dvz = vz - pvz;
        dhx = mhx - phx; dhy = mhy - phy; dhz = mhz - phz;
        mvx = 0.5 * (vx + pvx); mvy = 0.5 * (vy + pvy); mvz = 0.5 * (vz + pvz);
        mhx = 0.5 * (mhx + phx); mhy = 0.5 * (mhy + phy); mhz = 0.5 * (mhz + phz);
      }
      let cl = 0, ca = 0, gx = 0, gy = G_Y, gz = 0, ax = 0, ay = 0, az = 0, bx = 0, by = 0, bz = 0;
      if (hasExt) {
        cl = ext[e]!; ca = ext[e + 1]!;
        gx = ext[e + 2]!; gy = ext[e + 3]!; gz = ext[e + 4]!;
        ax = ext[e + 5]!; ay = ext[e + 6]!; az = ext[e + 7]!;
        bx = ext[e + 8]!; by = ext[e + 9]!; bz = ext[e + 10]!;
      }
      // non-contact, non-joint impulse X = gravity + damping + API
      const xx = m * gx * dt - m * cl * mvx * dt + ax;
      const xy = m * gy * dt - m * cl * mvy * dt + ay;
      const xz = m * gz * dt - m * cl * mvz * dt + az;
      eJ[k] = xx; eJ[k + 1] = xy; eJ[k + 2] = xz;
      eL[k] = -ca * mhx * dt + bx; eL[k + 1] = -ca * mhy * dt + by; eL[k + 2] = -ca * mhz * dt + bz;
      kJ[k] = m * dvx - xx; kJ[k + 1] = m * dvy - xy; kJ[k + 2] = m * dvz - xz;
      kL[k] = dhx - eL[k]!; kL[k + 1] = dhy - eL[k + 1]!; kL[k + 2] = dhz - eL[k + 2]!;
      M += m;
      cx += m * st[o]!; cy += m * st[o + 1]!; cz += m * st[o + 2]!;
      Jtx += kJ[k]!; Jty += kJ[k + 1]!; Jtz += kJ[k + 2]!;
    }
    cx /= M; cy /= M; cz /= M;
    // angular momentum about the COM after the step, and the non-contact angular impulse about it
    let Lx = 0, Ly = 0, Lz = 0, Xx = 0, Xy = 0, Xz = 0;
    for (let p = 0; p < P; p++) {
      const o = p * STATE_STRIDE, m = this.mass[p]!, k = 3 * p;
      const rx = st[o]! - cx, ry = st[o + 1]! - cy, rz = st[o + 2]! - cz;
      const vx = uv[k]!, vy = uv[k + 1]!, vz = uv[k + 2]!;
      Lx += m * (ry * vz - rz * vy) + H[k]!;
      Ly += m * (rz * vx - rx * vz) + H[k + 1]!;
      Lz += m * (rx * vy - ry * vx) + H[k + 2]!;
      Xx += ry * eJ[k + 2]! - rz * eJ[k + 1]! + eL[k]!;
      Xy += rz * eJ[k]! - rx * eJ[k + 2]! + eL[k + 1]!;
      Xz += rx * eJ[k + 1]! - ry * eJ[k]! + eL[k + 2]!;
    }
    const Ltx = Lx - this.prevLc[0]! - Xx, Lty = Ly - this.prevLc[1]! - Xy, Ltz = Lz - this.prevLc[2]! - Xz;
    // history for the next update: the ACTUAL end-of-step values (after a sleep onset the zeroed
    // velocities, so the next update does not see the drop either)
    let anyOnset = false;
    for (let p = 0; p < P; p++) {
      const o = p * STATE_STRIDE, k = 3 * p;
      this.prevVel[k] = st[o + 7]!; this.prevVel[k + 1] = st[o + 8]!; this.prevVel[k + 2] = st[o + 9]!;
      if (this.onset[p] === 1) {
        anyOnset = true;
        const qx = st[o + 3]!, qy = st[o + 4]!, qz = st[o + 5]!, qw = st[o + 6]!, h = this.prevH;
        rot(-qx, -qy, -qz, qw, st[o + 10]!, st[o + 11]!, st[o + 12]!, h, k);
        rot(qx, qy, qz, qw, I[k]! * h[k]!, I[k + 1]! * h[k + 1]!, I[k + 2]! * h[k + 2]!, h, k);
      } else {
        this.prevH[k] = H[k]!; this.prevH[k + 1] = H[k + 1]!; this.prevH[k + 2] = H[k + 2]!;
      }
    }
    if (anyOnset) {
      Lx = 0; Ly = 0; Lz = 0;
      for (let p = 0; p < P; p++) {
        const o = p * STATE_STRIDE, m = this.mass[p]!, k = 3 * p, h = this.prevH;
        const rx = st[o]! - cx, ry = st[o + 1]! - cy, rz = st[o + 2]! - cz;
        const vx = st[o + 7]!, vy = st[o + 8]!, vz = st[o + 9]!;
        Lx += m * (ry * vz - rz * vy) + h[k]!;
        Ly += m * (rz * vx - rx * vz) + h[k + 1]!;
        Lz += m * (rx * vy - ry * vx) + h[k + 2]!;
      }
    }
    this.prevLc[0] = Lx; this.prevLc[1] = Ly; this.prevLc[2] = Lz;
    this.hasPrev = true;

    // ---- contacts per part (CSR), touching parts, mean point / normal -----------------------
    const data = contacts.data as Float32Array;
    let n = contacts.count;
    if (n > contacts.part.length) n = contacts.part.length;
    if (this.list.length < n) this.list = new Int32Array(contacts.part.length);
    const cnt = this.cnt;
    cnt.fill(0);
    this.partValid.fill(0);
    this.partImpulse.fill(0);
    this.partNormalImpulse.fill(0);
    this.partCop.fill(Number.NaN);
    this.partCopRaw.fill(Number.NaN);
    for (let i = 0; i < n; i++) {
      if (contacts.self[i]) continue;
      const p = contacts.part[i]!;
      if (p >= 0 && p < P) cnt[p]!++;
    }
    this.start[0] = 0;
    for (let p = 0; p < P; p++) this.start[p + 1] = this.start[p]! + cnt[p]!;
    this.fill.fill(0);
    for (let i = 0; i < n; i++) {
      if (contacts.self[i]) continue;
      const p = contacts.part[i]!;
      if (p >= 0 && p < P) this.list[this.start[p]! + this.fill[p]!++] = i;
    }
    let K = 0, nj = 0;
    const touch = this.touch, nrm = this.nrm, qpt = this.qpt;
    for (let p = 0; p < P; p++) {
      if (cnt[p] === 0) continue;
      if (hasExt && (ext[EXT * p + 11]! & 1) === 0) continue; // not dynamic
      touch[K++] = p;
      let sx = 0, sy = 0, sz = 0, nx = 0, ny = 0, nz = 0;
      const s0 = this.start[p]!, s1 = this.start[p + 1]!;
      for (let t = s0; t < s1; t++) {
        const d = this.list[t]! * CONTACT_STRIDE;
        sx += data[d]!; sy += data[d + 1]!; sz += data[d + 2]!;
        nx += data[d + 3]!; ny += data[d + 4]!; nz += data[d + 5]!;
      }
      const c = s1 - s0, k = 3 * p;
      qpt[k] = sx / c; qpt[k + 1] = sy / c; qpt[k + 2] = sz / c;
      const nl = Math.sqrt(nx * nx + ny * ny + nz * nz);
      if (nl > 1e-9) { nrm[k] = nx / nl; nrm[k + 1] = ny / nl; nrm[k + 2] = nz / nl; }
      else { nrm[k] = 0; nrm[k + 1] = 1; nrm[k + 2] = 0; }
      for (let a = this.adjStart[p]!; a < this.adjStart[p + 1]!; a++) {
        const j = this.adjJoint[a]!;
        if (this.jMark[j]! < 0) {
          this.jMark[j] = nj;
          this.jList[nj++] = this.jHandle[j]!;
        }
      }
    }
    this.closed = 0;
    if (K === 0) {
      this.finishFeet();
      return;
    }
    if (nj > 0) be.readJointReactions(this.jViews[nj]!, this.react);

    // ---- 2. per touching part: remove the joint reactions -------------------------------------
    const PI = this.partImpulse, LI = this.kinL; // L_k is written over kinL for touching parts
    const re = this.react;
    let wsum = 0;
    for (let t = 0; t < K; t++) {
      const p = touch[t]!, k = 3 * p, o = p * STATE_STRIDE;
      const xx = st[o]!, xy = st[o + 1]!, xz = st[o + 2]!;
      let Jx = kJ[k]!, Jy = kJ[k + 1]!, Jz = kJ[k + 2]!;
      let Ax = kL[k]!, Ay = kL[k + 1]!, Az = kL[k + 2]!;
      for (let a = this.adjStart[p]!; a < this.adjStart[p + 1]!; a++) {
        const j = this.adjJoint[a]!, r = 6 * this.jMark[j]!;
        const sgn = this.jChild[j] === p ? 1 : -1;
        const Rx = sgn * re[r]!, Ry = sgn * re[r + 1]!, Rz = sgn * re[r + 2]!;
        // anchor (world) from the child's pose
        const ch = this.jChild[j]!, oc = ch * STATE_STRIDE;
        rot(st[oc + 3]!, st[oc + 4]!, st[oc + 5]!, st[oc + 6]!, this.jAnchor[3 * j]!, this.jAnchor[3 * j + 1]!, this.jAnchor[3 * j + 2]!, this.t3, 0);
        const rx = st[oc]! + this.t3[0]! - xx, ry = st[oc + 1]! + this.t3[1]! - xy, rz = st[oc + 2]! + this.t3[2]! - xz;
        Jx -= Rx; Jy -= Ry; Jz -= Rz;
        Ax -= sgn * re[r + 3]! + (ry * Rz - rz * Ry);
        Ay -= sgn * re[r + 4]! + (rz * Rx - rx * Rz);
        Az -= sgn * re[r + 5]! + (rx * Ry - ry * Rx);
      }
      PI[k] = Jx; PI[k + 1] = Jy; PI[k + 2] = Jz;
      LI[k] = Ax; LI[k + 1] = Ay; LI[k + 2] = Az;
      const jn = Jx * nrm[k]! + Jy * nrm[k + 1]! + Jz * nrm[k + 2]!;
      this.wjn[p] = jn > 0 ? jn : 0;
      if (jn > 0) wsum += jn;
    }
    for (let t = 0; t < K; t++) {
      const p = touch[t]!;
      for (let a = this.adjStart[p]!; a < this.adjStart[p + 1]!; a++) this.jMark[this.adjJoint[a]!] = -1;
    }

    // ---- 3. whole-body closure ----------------------------------------------------------------
    if (closable) {
      this.closed = 1;
      let rx = Jtx, ry = Jty, rz = Jtz;
      for (let t = 0; t < K; t++) {
        const k = 3 * touch[t]!;
        rx -= PI[k]!; ry -= PI[k + 1]!; rz -= PI[k + 2]!;
      }
      for (let t = 0; t < K; t++) {
        const p = touch[t]!, k = 3 * p;
        const wt = this.weight(p, wsum, K);
        PI[k] = PI[k]! + wt * rx; PI[k + 1] = PI[k + 1]! + wt * ry; PI[k + 2] = PI[k + 2]! + wt * rz;
      }
      // A contact cannot pull. A part whose share still has a non-positive normal impulse (the joint reactions
      // misplaced load between parts: a hand propped under a limp body read -30 N while the pelvis, forearm and
      // thigh carried 1.04 M·g) gives its whole impulse back to the other touching parts, by their weights; the
      // sum stays J_tot. Repeated while one more part drops out; the angular closure below then excludes them.
      this.arg2[0] = wsum;
      this.dropPulling(K, st);
      wsum = this.arg2[0]!;
      let ax = Ltx, ay = Lty, az = Ltz;
      for (let t = 0; t < K; t++) {
        const p = touch[t]!, k = 3 * p, o = p * STATE_STRIDE;
        const dx = st[o]! - cx, dy = st[o + 1]! - cy, dz = st[o + 2]! - cz;
        ax -= dy * PI[k + 2]! - dz * PI[k + 1]! + LI[k]!;
        ay -= dz * PI[k]! - dx * PI[k + 2]! + LI[k + 1]!;
        az -= dx * PI[k + 1]! - dy * PI[k]! + LI[k + 2]!;
      }
      for (let t = 0; t < K; t++) {
        const p = touch[t]!, k = 3 * p;
        if (this.dropped[p] === 1) continue;
        const wt = this.weight(p, wsum, K - this.nDropped);
        LI[k] = LI[k]! + wt * ax; LI[k + 1] = LI[k + 1]! + wt * ay; LI[k + 2] = LI[k + 2]! + wt * az;
      }
    }

    // ---- 4. CoP and the per-point split ---------------------------------------------------------
    for (let t = 0; t < K; t++) this.splitPart(touch[t]!, st, data);
    this.finishFeet();
  }

  private readonly t3 = new Float64Array(3);
  /** double arguments of weights() / blendLeastNorm(), passed through memory: doubles passed to a
   *  method that is not inlined are boxed (one HeapNumber each per call) */
  private readonly arg2 = new Float64Array(2);

  /** Parts given no contact impulse by dropPulling (1), and how many. */
  private readonly dropped: Uint8Array;
  private nDropped = 0;

  /**
   * After the linear closure: drop every touching part whose normal impulse is not positive, moving its impulse
   * (linear and angular, so the totals hold) to the remaining parts by weight. Returns the weight sum of the parts
   * left in arg2[0] (in: the weight sum; out: 0 for equal shares). The last part left is never dropped.
   */
  private dropPulling(K: number, st: Float32Array): void {
    let wsum = this.arg2[0]!;
    const PI = this.partImpulse, LI = this.kinL, touch = this.touch, nrm = this.nrm;
    this.dropped.fill(0);
    this.nDropped = 0;
    for (let iter = 0; iter < K; iter++) {
      let rx = 0, ry = 0, rz = 0, lx = 0, ly = 0, lz = 0, any = false;
      for (let t = 0; t < K; t++) {
        const p = touch[t]!, k = 3 * p;
        if (this.dropped[p] === 1) continue;
        if (PI[k]! * nrm[k]! + PI[k + 1]! * nrm[k + 1]! + PI[k + 2]! * nrm[k + 2]! > JN_MIN) continue;
        if (this.nDropped + 1 >= K) break;
        // its angular impulse about the origin: x × J + L (moved as a whole, so the moment about any point holds)
        const o = p * STATE_STRIDE, x0 = st[o]!, x1 = st[o + 1]!, x2 = st[o + 2]!;
        rx += PI[k]!; ry += PI[k + 1]!; rz += PI[k + 2]!;
        lx += x1 * PI[k + 2]! - x2 * PI[k + 1]! + LI[k]!;
        ly += x2 * PI[k]! - x0 * PI[k + 2]! + LI[k + 1]!;
        lz += x0 * PI[k + 1]! - x1 * PI[k]! + LI[k + 2]!;
        PI[k] = 0; PI[k + 1] = 0; PI[k + 2] = 0; LI[k] = 0; LI[k + 1] = 0; LI[k + 2] = 0;
        this.dropped[p] = 1;
        this.nDropped++;
        wsum -= this.wjn[p]!;
        this.wjn[p] = 0;
        any = true;
      }
      if (!any) break;
      const left = K - this.nDropped;
      for (let t = 0; t < K; t++) {
        const p = touch[t]!, k = 3 * p;
        if (this.dropped[p] === 1) continue;
        const wt = this.weight(p, wsum, left), o = p * STATE_STRIDE;
        const jx = wt * rx, jy = wt * ry, jz = wt * rz;
        PI[k] = PI[k]! + jx; PI[k + 1] = PI[k + 1]! + jy; PI[k + 2] = PI[k + 2]! + jz;
        // L_k takes the share of the moment less what the linear share already carries about x_k
        LI[k] = LI[k]! + wt * lx - (st[o + 1]! * jz - st[o + 2]! * jy);
        LI[k + 1] = LI[k + 1]! + wt * ly - (st[o + 2]! * jx - st[o]! * jz);
        LI[k + 2] = LI[k + 2]! + wt * lz - (st[o]! * jy - st[o + 1]! * jx);
      }
    }
    this.arg2[0] = wsum > 1e-12 ? wsum : 0;
  }

  /** Share of the closure residual for touching part p (weights from the step-2 normal impulses). */
  private weight(p: number, wsum: number, K: number): number {
    return wsum > 0 ? this.wjn[p]! / wsum : 1 / K;
  }

  private splitPart(p: number, st: Float32Array, data: Float32Array): void {
    const k = 3 * p, o = p * STATE_STRIDE;
    const Jx = this.partImpulse[k]!, Jy = this.partImpulse[k + 1]!, Jz = this.partImpulse[k + 2]!;
    const nx = this.nrm[k]!, ny = this.nrm[k + 1]!, nz = this.nrm[k + 2]!;
    const jn = Jx * nx + Jy * ny + Jz * nz;
    if (!(jn > JN_MIN)) {
      this.partImpulse[k] = 0; this.partImpulse[k + 1] = 0; this.partImpulse[k + 2] = 0;
      return;
    }
    const qx = this.qpt[k]!, qy = this.qpt[k + 1]!, qz = this.qpt[k + 2]!;
    // M = L − (q − x) × J ; c_raw = q + n × M / jn
    const ex = qx - st[o]!, ey = qy - st[o + 1]!, ez = qz - st[o + 2]!;
    const Mx = this.kinL[k]! - (ey * Jz - ez * Jy);
    const My = this.kinL[k + 1]! - (ez * Jx - ex * Jz);
    const Mz = this.kinL[k + 2]! - (ex * Jy - ey * Jx);
    const rx = qx + (ny * Mz - nz * My) / jn, ry = qy + (nz * Mx - nx * Mz) / jn, rz = qz + (nx * My - ny * Mx) / jn;
    this.partCopRaw[k] = rx; this.partCopRaw[k + 1] = ry; this.partCopRaw[k + 2] = rz;
    this.partNormalImpulse[p] = jn;
    this.partValid[p] = 1;
    // 2D coordinates on the contact plane: drop the axis most aligned with n (affine, so convexity
    // and weights are the same as on the plane itself)
    const anx = Math.abs(nx), any = Math.abs(ny), anz = Math.abs(nz);
    const ua = any >= anx && any >= anz ? 2 : anx >= anz ? 1 : 0; // u axis
    const va = any >= anx && any >= anz ? 0 : anx >= anz ? 2 : 1; // v axis
    const s0 = this.start[p]!;
    let np = this.start[p + 1]! - s0;
    if (np > MAX_PTS) np = MAX_PTS;
    const pu = this.pu, pv = this.pv;
    for (let i = 0; i < np; i++) {
      const d = this.list[s0 + i]! * CONTACT_STRIDE;
      pu[i] = data[d + ua]!;
      pv[i] = data[d + va]!;
    }
    const tu = ua === 0 ? rx : ua === 1 ? ry : rz, tv = va === 0 ? rx : va === 1 ? ry : rz;
    this.arg2[0] = tu; this.arg2[1] = tv;
    this.weights(np);
    let cx = 0, cy = 0, cz = 0;
    const w = this.w;
    for (let i = 0; i < np; i++) {
      const d = this.list[s0 + i]! * CONTACT_STRIDE;
      const wi = w[i]!;
      data[d + 8] = jn * wi;
      cx += wi * data[d]!; cy += wi * data[d + 1]!; cz += wi * data[d + 2]!;
    }
    this.partCop[k] = cx; this.partCop[k + 1] = cy; this.partCop[k + 2] = cz;
  }

  /**
   * Non-negative weights (sum 1) over the np points (pu, pv) whose weighted mean is the point of
   * their convex hull closest to (tu, tv); into this.w.
   */
  private weights(np: number): void {
    const tu = this.arg2[0]!, tv = this.arg2[1]!;
    const pu = this.pu, pv = this.pv, w = this.w, b = this.b;
    if (np === 1) {
      w[0] = 1;
      return;
    }
    const h = this.convexHull(np);
    const hl = this.hull;
    b.fill(0, 0, np);
    let clamped = false;
    let su = tu, sv = tv;
    if (h === 1) {
      for (let i = 0; i < np; i++) w[i] = 1 / np;
      return;
    }
    // inside test (CCW hull) and closest boundary point
    let inside = h >= 3;
    if (inside) {
      for (let i = 0; i < h; i++) {
        const a = hl[i]!, c = hl[i + 1 === h ? 0 : i + 1]!;
        const cr = (pu[c]! - pu[a]!) * (tv - pv[a]!) - (pv[c]! - pv[a]!) * (tu - pu[a]!);
        if (cr < -1e-12) { inside = false; break; }
      }
    }
    if (!inside) {
      let best = Infinity;
      const edges = h === 2 ? 1 : h;
      for (let i = 0; i < edges; i++) {
        const a = hl[i]!, c = hl[i + 1 === h ? 0 : i + 1]!;
        const dx = pu[c]! - pu[a]!, dy = pv[c]! - pv[a]!;
        const l2 = dx * dx + dy * dy;
        let s = l2 > 0 ? ((tu - pu[a]!) * dx + (tv - pv[a]!) * dy) / l2 : 0;
        s = s < 0 ? 0 : s > 1 ? 1 : s;
        const qu = pu[a]! + s * dx, qv = pv[a]! + s * dy;
        const d2 = (tu - qu) * (tu - qu) + (tv - qv) * (tv - qv);
        if (d2 < best) {
          best = d2;
          su = qu; sv = qv;
          b.fill(0, 0, np);
          b[a] = 1 - s;
          b[c] = s;
        }
      }
      clamped = best > 1e-14;
      if (clamped || h === 2) {
        for (let i = 0; i < np; i++) w[i] = b[i]!;
        if (!clamped) { this.arg2[0] = su; this.arg2[1] = sv; this.blendLeastNorm(np); }
        return;
      }
    } else {
      // barycentric weights of a fan triangle containing the point
      const a0 = hl[0]!;
      let found = false;
      for (let i = 1; i + 1 < h; i++) {
        const a1 = hl[i]!, a2 = hl[i + 1]!;
        const d = (pv[a1]! - pv[a2]!) * (pu[a0]! - pu[a2]!) + (pu[a2]! - pu[a1]!) * (pv[a0]! - pv[a2]!);
        if (!(Math.abs(d) > 1e-18)) continue;
        const l0 = ((pv[a1]! - pv[a2]!) * (tu - pu[a2]!) + (pu[a2]! - pu[a1]!) * (tv - pv[a2]!)) / d;
        const l1 = ((pv[a2]! - pv[a0]!) * (tu - pu[a2]!) + (pu[a0]! - pu[a2]!) * (tv - pv[a2]!)) / d;
        const l2 = 1 - l0 - l1;
        if (l0 >= -1e-9 && l1 >= -1e-9 && l2 >= -1e-9) {
          b[a0] = Math.max(0, l0); b[a1] = Math.max(0, l1); b[a2] = Math.max(0, l2);
          found = true;
          break;
        }
      }
      if (!found) for (let i = 0; i < np; i++) b[i] = 1 / np; // numerically degenerate: safe fallback
    }
    for (let i = 0; i < np; i++) w[i] = b[i]!;
    this.arg2[0] = su; this.arg2[1] = sv;
    this.blendLeastNorm(np);
  }

  /**
   * w holds exact non-negative weights for (su, sv); replace them by the least-norm exact weights
   * where those are non-negative, else by the blend (1 − τ)·leastNorm + τ·w with the smallest τ
   * that keeps every weight >= 0.
   */
  private blendLeastNorm(np: number): void {
    const su = this.arg2[0]!, sv = this.arg2[1]!;
    const pu = this.pu, pv = this.pv, w = this.w, b = this.b;
    let mu = 0, mv = 0;
    for (let i = 0; i < np; i++) { mu += pu[i]!; mv += pv[i]!; }
    mu /= np; mv /= np;
    let suu = 0, suv = 0, svv = 0;
    for (let i = 0; i < np; i++) {
      const du = pu[i]! - mu, dv = pv[i]! - mv;
      suu += du * du; suv += du * dv; svv += dv * dv;
    }
    const tu = su - mu, tv = sv - mv;
    const det = suu * svv - suv * suv;
    let gu = 0, gv = 0;
    if (det > 1e-12 * (suu + svv) * (suu + svv) && det > 0) {
      gu = (svv * tu - suv * tv) / det;
      gv = (-suv * tu + suu * tv) / det;
    } else if (suu + svv > 0) {
      // collinear points: least-norm along the line
      const tr = suu + svv;
      gu = tu / tr;
      gv = tv / tr;
    }
    // least-norm candidate into b (w keeps the exact non-negative weights)
    let tau = 0;
    for (let i = 0; i < np; i++) {
      const li = 1 / np + gu * (pu[i]! - mu) + gv * (pv[i]! - mv);
      b[i] = li;
      if (li < 0) {
        const t = -li / (w[i]! - li);
        if (t > tau) tau = t;
      }
    }
    if (tau >= 1) return;
    let sum = 0;
    for (let i = 0; i < np; i++) {
      const x = Math.max(0, (1 - tau) * b[i]! + tau * w[i]!);
      w[i] = x;
      sum += x;
    }
    if (sum > 0) for (let i = 0; i < np; i++) w[i] = w[i]! / sum;
  }

  /** Convex hull (CCW, collinear points dropped) of pu/pv[0..np) as point indices in this.hull; returns its size. */
  private convexHull(np: number): number {
    const pu = this.pu, pv = this.pv, ord = this.order, hl = this.hull;
    for (let i = 0; i < np; i++) {
      let j = i - 1;
      while (j >= 0 && (pu[ord[j]!]! > pu[i]! || (pu[ord[j]!]! === pu[i]! && pv[ord[j]!]! > pv[i]!))) {
        ord[j + 1] = ord[j]!;
        j--;
      }
      ord[j + 1] = i;
    }
    // drop exact duplicates
    let m = 1;
    for (let i = 1; i < np; i++) {
      const a = ord[m - 1]!, c = ord[i]!;
      if (pu[a] !== pu[c] || pv[a] !== pv[c]) ord[m++] = c;
    }
    if (m === 1) {
      hl[0] = ord[0]!;
      return 1;
    }
    const tol = 1e-12;
    let k = 0;
    for (let i = 0; i < m; i++) {
      const c = ord[i]!;
      while (k >= 2 && cross(pu, pv, hl[k - 2]!, hl[k - 1]!, c) <= tol) k--;
      hl[k++] = c;
    }
    const lo = k + 1;
    for (let i = m - 2; i >= 0; i--) {
      const c = ord[i]!;
      while (k >= lo && cross(pu, pv, hl[k - 2]!, hl[k - 1]!, c) <= tol) k--;
      hl[k++] = c;
    }
    k--; // last point = first
    return k < 1 ? 1 : k;
  }

  private finishFeet(): void {
    for (let s = 0; s < 2; s++) {
      const f = this.feet[s]!;
      this.valid[s] = this.partValid[f]!;
      for (let c = 0; c < 3; c++) {
        this.impulse[3 * s + c] = this.partImpulse[3 * f + c]!;
        this.cop[3 * s + c] = this.partCop[3 * f + c]!;
      }
    }
  }
}

/** @deprecated name kept for older imports; estimates every touching part now. */
export const FootLoadEstimator = GroundLoadEstimator;
export type FootLoadEstimator = GroundLoadEstimator;

function cross(pu: Float64Array, pv: Float64Array, a: number, b: number, c: number): number {
  return (pu[b]! - pu[a]!) * (pv[c]! - pv[a]!) - (pv[b]! - pv[a]!) * (pu[c]! - pu[a]!);
}

function rot(qx: number, qy: number, qz: number, qw: number, vx: number, vy: number, vz: number, out: Float64Array, o: number): void {
  // v' = v + 2w(q×v) + 2 q×(q×v)
  const tx = 2 * (qy * vz - qz * vy), ty = 2 * (qz * vx - qx * vz), tz = 2 * (qx * vy - qy * vx);
  out[o] = vx + qw * tx + (qy * tz - qz * ty);
  out[o + 1] = vy + qw * ty + (qz * tx - qx * tz);
  out[o + 2] = vz + qw * tz + (qx * ty - qy * tx);
}
