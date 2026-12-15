/**
 * Reactions while moving (the animated mode's walk / run): what AnimatedLocomotion layers over the animation for a hit
 * that is not heavy enough for a take-over, for a wounded leg and for bleeding out. Kinematic and additive: the legs stay
 * on the animation (the pose solver keeps planted feet planted), so none of it can fall.
 *
 *  - Stagger (medium hit): the hit's momentum moves the root (heading frame velocity offset Δv = J / M, the body's real
 *    momentum change, spread over a stumble: the animation's next steps land under the displaced body), the trunk bends
 *    toward the push and twists by the hit's moment about the spine (a shoulder hit turns the chest), a head hit snaps the
 *    neck and slows the walk, a leg hit buckles that leg in its next stance (the pelvis drops over the planted foot: the
 *    knee flexes by IK) and the walk slows for a moment and comes back to the commanded speed.
 *  - Limp: a wounded leg spends less time in stance (the animation's clock runs faster while that foot supports and
 *    slower while the other does: the clip played unevenly, its root motion with it, so planted feet stay planted), the
 *    pelvis dips over it, and the speed is capped (a severe leg wound cannot run).
 *  - Bleed-out: as the condition strength falls, staggers come at a rising seeded rate (the speed cap from strength is
 *    AnimatedLocomotion's); below its stopStrength the existing take-over and slow collapse follow.
 * Every channel is a cascade of first-order lags fed an impulse, so overlapping hits add up and nothing steps: velocities
 * (the root's offset, the speed dip) two stages (a smooth rise to a peak at τ and a decay; the velocity starts at 0),
 * displacements (bend, twist, head snap, pelvis drop) three stages (peak at 2τ; the displacement AND its rate start at
 * 0: two stages would start the displacement with a finite rate, a step in the part's velocity, e.g. 1 m/s for a 5 cm
 * buckle at τ 0.13 s). Seeded (xorshift32 on the host's seed): two identical hits do not
 * give identical reactions. Allocation-free per step.
 */
import type { PoseArray } from '../../../../rig/types.js';

export interface MoveReactParams {
  /** Root displacement of a stagger (s): the root moves by Δv × this over the stumble (Δv = J / M). */
  staggerCarry: number;
  /** Time to the peak of the stagger's root velocity offset (s). */
  staggerRise: number;
  /** Cap on the stagger's root velocity offset (m/s): beyond it a planted foot could not stay planted. */
  staggerMaxVel: number;
  /** Speed dip of a stagger: dipBase + dipGrade × grade (fraction of the commanded speed), peak at dipTime s. */
  dipBase: number;
  dipGrade: number;
  dipTime: number;
  /** Extra speed dip of a head hit (the walk slows). */
  dipHead: number;
  /** Largest absolute slow-down of the dip (m/s). Measured at 3 m/s: 0.6 m/s dropped the clip run toward its run-to-walk
   *  switch (feet slipping 0.17-0.25 m/s vs 0.07 running on) and moved the pelvis by 0.65 (procedural) / 1.8 m/s (clip)
   *  in one step in flight, beyond any change of the same run slowed without a hit; 0.3 m/s gave none. */
  dipMaxAbs: number;
  /** Trunk bend toward the push (rad per N·s, cap rad, peak time s). */
  bendGain: number;
  bendMax: number;
  bendTime: number;
  /** Trunk twist from the hit's moment about the vertical spine axis (rad per N·m·s, cap rad). */
  twistGain: number;
  twistMax: number;
  /** Head snap of a head hit (rad per N·s, cap rad, peak time s). */
  headGain: number;
  headMax: number;
  headTime: number;
  /** Leg buckle: pelvis drop (m) = buckleBase + buckleGrade × grade over the hit leg's next stance, peak time s. The peak
   *  time keeps the drop's acceleration near g (a knee giving way, the body falling onto it): the largest acceleration of
   *  the 3-stage cascade (τ = peak / 2) is ~3.5·d/τ², 11 m/s² for the largest drop (0.07 m) at 0.3 s; at 0.13 s it was
   *  ~58 m/s², measured as a 0.49 m/s pelvis velocity change in one 1/60 s step. */
  buckleBase: number;
  buckleGrade: number;
  buckleTime: number;
  /** Seeded spread of every stagger quantity (± this fraction). */
  variation: number;
  /** Limp: clock rate swing per unit favour (1 + limpGain·f·cos(stance phase)), pelvis dip (m per unit favour). */
  limpGain: number;
  limpDrop: number;
  /** Rate at which the limp follows the favour (1/s) and fades in / out with walking (the gait changes over a stride or
   *  so, never in one step). */
  limpRate: number;
  /** Speed cap with a favoured leg f: (1 − w)·maxSpeed + w·(limpSpeed − limpSpeedDrop·f), w = min(1, 3f). */
  limpSpeed: number;
  limpSpeedDrop: number;
  /** Bleed-out staggers: from strength bleedStart down to stopStrength the rate rises to bleedRate (1/s). */
  bleedStart: number;
  bleedRate: number;
  /** Bleed-out stagger size: root velocity offset (m/s) and pelvis drop (m), seeded within ± variation. */
  bleedVel: number;
  bleedDrop: number;
}

export const MOVE_REACT_PARAMS: Readonly<MoveReactParams> = Object.freeze({
  staggerCarry: 0.5,
  staggerRise: 0.22,
  staggerMaxVel: 0.6,
  dipBase: 0.12,
  dipGrade: 0.2,
  dipTime: 0.35,
  dipHead: 0.3,
  dipMaxAbs: 0.3,
  bendGain: 0.012,
  bendMax: 0.4,
  bendTime: 0.12,
  twistGain: 0.09,
  twistMax: 0.35,
  headGain: 0.025,
  headMax: 0.6,
  headTime: 0.08,
  buckleBase: 0.03,
  buckleGrade: 0.04,
  buckleTime: 0.3,
  variation: 0.2,
  limpGain: 0.5,
  limpDrop: 0.035,
  limpRate: 1.0,
  limpSpeed: 1.7,
  limpSpeedDrop: 1.2,
  bleedStart: 0.8,
  bleedRate: 0.5,
  bleedVel: 0.25,
  bleedDrop: 0.035,
});

/** Stagger input: impulse (N·s) in the heading frame (x left, z forward), the hit point relative to the trunk axis
 *  (heading frame, m), the grade 0..1 inside the medium band, and the zone kind. */
export const ZONE_TRUNK = 0, ZONE_HEAD = 1, ZONE_ARM = 2, ZONE_LEG_L = 3, ZONE_LEG_R = 4;

/** Step of a two-stage lag channel stored at c[o] (input), c[o + 1] (output). */
function lag(c: Float64Array, o: number, f: number, k: number): void {
  const a = c[o]!;
  c[o + 1] = (c[o + 1]! + a * k) * f;
  c[o] = a * f;
}
/** Step of a three-stage lag channel stored at c[o], c[o + 1], c[o + 2] (output). */
function lag3(c: Float64Array, o: number, f: number, k: number): void {
  const a = c[o]!, b = c[o + 1]!;
  c[o + 2] = (c[o + 2]! + b * k) * f;
  c[o + 1] = (b + a * k) * f;
  c[o] = a * f;
}
/** Input that gives a three-stage channel a peak of 1 (at 2τ): 1 / (2 e^-2). */
const K3 = 0.5 * Math.E * Math.E;

export class MoveReactions {
  readonly params: MoveReactParams;
  /** Channels: two-stage (input, output) root velocity offset x 0-1, z 2-3 (heading frame, m/s), speed dip 4-5
   *  (fraction); three-stage (output last) trunk bend rotation vector x 6-8, z 9-11 (rad), trunk twist 12-14 (rad),
   *  head snap x 15-17, z 18-20 (rad), pelvis drop 21-23 (m). */
  readonly ch = new Float64Array(24);
  /** Leg waiting to buckle at its next stance (0 left, 1 right, −1 none) and the drop it will get (m). */
  private buckleLeg = -1;
  private buckleAmt = 0;
  private buckleWait = 0;
  /** Favour per leg (0..1) for the limp, and the limp terms of the last step. */
  readonly favour = new Float64Array(2);
  /** Applied favour (follows `favour` at limpRate) and the walking weight of the limp (0..1). */
  readonly favourNow = new Float64Array(2);
  private moveW = 0;
  private limpRate = 1;
  private limpDropNow = 0;
  private rng: number;
  /** Bleed-out: strength and the hazard of the last step (1/s); staggers so far (debug). */
  bleedHazard = 0;
  bleedStaggers = 0;
  /** Staggers so far (all causes) and the time of the last (s, host clock). */
  staggers = 0;

  constructor(seed: number, params: Partial<MoveReactParams> = {}) {
    this.params = { ...MOVE_REACT_PARAMS, ...params };
    let s = (Math.imul((seed | 0) ^ 0x5bd1e995, 0x9e3779b1) >>> 0) || 0x1234567;
    s ^= s >>> 15; s = Math.imul(s, 0x2c1b3c6d) >>> 0; s ^= s >>> 12;
    this.rng = (s >>> 0) || 0x1234567;
  }

  /** Uniform in [0, 1) (xorshift32). */
  rand(): number {
    let x = this.rng;
    x ^= x << 13; x >>>= 0; x ^= x >>> 17; x ^= x << 5; x >>>= 0;
    this.rng = x;
    return x / 4294967296;
  }
  /** 1 ± variation, seeded. */
  private vary(): number { return 1 + this.params.variation * (2 * this.rand() - 1); }

  /** No reaction running, no limp. */
  reset(): void { this.ch.fill(0); this.buckleLeg = -1; this.limpRate = 1; this.limpDropNow = 0; this.favourNow.fill(0); this.moveW = 0; }

  /**
   * A medium hit: lx, lz impulse in the heading frame (N·s), rx, rz the hit point from the trunk axis (heading frame, m),
   * mass the body's (kg), grade 0..1 within the medium band, zone ZONE_*.
   */
  stagger(lx: number, lz: number, rx: number, rz: number, mass: number, grade: number, zone: number): void {
    const p = this.params, c = this.ch, E = Math.E;
    void E;
    const J = Math.hypot(lx, lz);
    if (!(J > 1e-9)) return;
    this.staggers++;
    // root: Δv = J / M along the hit, plus a seeded sideways share (a stumble is never exactly along the push)
    const g = this.vary(), side = p.variation * (2 * this.rand() - 1);
    let vx = (lx - side * lz) / mass * g, vz = (lz + side * lx) / mass * g;
    const vm = Math.hypot(vx, vz), cap = p.staggerMaxVel;
    if (vm > cap) { vx *= cap / vm; vz *= cap / vm; }
    // displacement Δv·carry; the lag's integral is a0·τ
    const kv = p.staggerCarry / p.staggerRise;
    c[0] = c[0]! + vx * kv; c[2] = c[2]! + vz * kv;
    // speed dip
    const dip = (p.dipBase + p.dipGrade * grade + (zone === ZONE_HEAD ? p.dipHead : 0)) * this.vary();
    c[4] = c[4]! + E * dip;
    // trunk bend toward the push: rotate +Y toward d about (dz, 0, −dx)
    const th = Math.min(p.bendMax, p.bendGain * J) * this.vary() * (zone === ZONE_LEG_L || zone === ZONE_LEG_R ? 0.5 : 1);
    c[6] = c[6]! + K3 * th * (lz / J); c[9] = c[9]! + K3 * th * (-lx / J);
    // twist: (r × J)_y about the spine axis
    const my = rz * lx - rx * lz;
    let tw = p.twistGain * my * this.vary();
    if (zone === ZONE_LEG_L || zone === ZONE_LEG_R) tw *= 0.3;
    tw = Math.max(-p.twistMax, Math.min(p.twistMax, tw));
    c[12] = c[12]! + K3 * tw;
    if (zone === ZONE_HEAD) {
      const hh = Math.min(p.headMax, p.headGain * J) * this.vary();
      c[15] = c[15]! + K3 * hh * (lz / J); c[18] = c[18]! + K3 * hh * (-lx / J);
    }
    if (zone === ZONE_LEG_L || zone === ZONE_LEG_R) {
      this.buckleLeg = zone === ZONE_LEG_L ? 0 : 1;
      this.buckleAmt = (p.buckleBase + p.buckleGrade * grade) * this.vary();
      this.buckleWait = 0;
    }
  }

  /** Favour (0..1) per leg from the wounds: the limp. */
  setFavour(left: number, right: number): void { this.favour[0] = left; this.favour[1] = right; }

  /** Speed cap (m/s) of the limp for the full-strength cap maxSpeed. */
  limpCap(maxSpeed: number): number {
    const p = this.params, f = Math.max(this.favour[0]!, this.favour[1]!), w = Math.min(1, 3 * f);
    return (1 - w) * maxSpeed + w * Math.max(0.3, p.limpSpeed - p.limpSpeedDrop * f);
  }

  /**
   * One step. phase: the source's stride phase of the last sample (0 = left touchdown), contact: the solver's planted
   * flags (left, right), moving: the walk is moving (speed > 0.3 m/s), strength / stopStrength: the condition (bleed-out).
   */
  step(dt: number, phase: number, plantedL: boolean, plantedR: boolean, moving: boolean, strength: number, stopStrength: number): void {
    const p = this.params, c = this.ch;
    const fq = Math.exp(-dt / p.staggerRise), kr = dt / p.staggerRise;
    lag(c, 0, fq, kr); lag(c, 2, fq, kr);
    const tb = 0.5 * p.bendTime, fb = Math.exp(-dt / tb), kb = dt / tb;
    lag3(c, 6, fb, kb); lag3(c, 9, fb, kb); lag3(c, 12, fb, kb);
    const th = 0.5 * p.headTime, fh = Math.exp(-dt / th), kh = dt / th;
    lag3(c, 15, fh, kh); lag3(c, 18, fh, kh);
    const fd = Math.exp(-dt / p.dipTime), kd = dt / p.dipTime;
    lag(c, 4, fd, kd);
    const tk = 0.5 * p.buckleTime, fk = Math.exp(-dt / tk), kk = dt / tk;
    lag3(c, 21, fk, kk);
    // buckle at the hit leg's next single stance (at most 0.8 s later: then at once)
    if (this.buckleLeg >= 0) {
      this.buckleWait += dt;
      const own = this.buckleLeg === 0 ? plantedL : plantedR, other = this.buckleLeg === 0 ? plantedR : plantedL;
      if ((own && !other) || this.buckleWait > 0.8) { c[21] = c[21]! + K3 * this.buckleAmt; this.buckleLeg = -1; }
    }
    // limp: the clock runs faster while the favoured foot supports (its stance centred at phase 0.3 left, 0.8 right)
    const fn = this.favourNow, gl = p.limpRate * dt;
    for (let k = 0; k < 2; k++) fn[k] = fn[k]! + Math.max(-gl, Math.min(gl, this.favour[k]! - fn[k]!));
    this.moveW = Math.max(0, Math.min(1, this.moveW + (moving ? 2 * gl : -2 * gl)));
    const mw = this.moveW, fl = fn[0]! * mw, fr = fn[1]! * mw;
    const aL = p.limpGain * fl, aR = p.limpGain * fr;
    const cl = Math.cos(2 * Math.PI * (phase - 0.3)), cr = Math.cos(2 * Math.PI * (phase - 0.8));
    this.limpRate = Math.max(0.5, Math.min(1.6, 1 + aL * cl + aR * cr));
    // (squared: the dip's rate is continuous, no kink in the pelvis' vertical velocity where it starts and ends)
    const pl = Math.max(0, cl), pr = Math.max(0, cr);
    this.limpDropNow = p.limpDrop * (fl * pl * pl + fr * pr * pr);
    // bleed-out staggers: a seeded hazard rising as the strength falls
    const u = (p.bleedStart - strength) / Math.max(1e-6, p.bleedStart - stopStrength);
    this.bleedHazard = moving && u > 0 ? p.bleedRate * Math.min(1, u) : 0;
    if (this.bleedHazard > 0 && this.rand() < this.bleedHazard * dt) {
      this.bleedStaggers++;
      this.staggers++;
      const sgn = this.rand() < 0.5 ? -1 : 1, v = p.bleedVel * this.vary(), kv = p.staggerCarry / p.staggerRise;
      c[0] = c[0]! + sgn * v * kv;
      c[4] = c[4]! + Math.E * (p.dipBase + p.dipGrade * Math.min(1, u)) * this.vary();
      c[6] = c[6]! + K3 * 0.1 * this.vary(); // a forward sag
      // the weaker leg (or a seeded one) gives
      const leg = this.favour[0]! > this.favour[1]! ? 0 : this.favour[1]! > this.favour[0]! ? 1 : this.rand() < 0.5 ? 0 : 1;
      this.buckleLeg = leg; this.buckleAmt = p.bleedDrop * this.vary(); this.buckleWait = 0;
    }
  }

  /** Root velocity offset (heading frame; x left, z forward; m/s). */
  get velX(): number { return this.ch[1]!; }
  get velZ(): number { return this.ch[3]!; }
  /** The commanded speed after the stagger's dip. */
  dipped(speed: number): number { return Math.max(speed * Math.max(0.3, 1 - this.ch[5]!), speed - this.params.dipMaxAbs); }
  /** Rate of the animation clock (the limp). */
  get clockRate(): number { return this.limpRate; }
  /** Pelvis drop (m): the buckle and the limp's dip. */
  get pelvisDrop(): number { return Math.max(0, this.ch[23]!) + this.limpDropNow; }
  /** Something is running (for the host's readout and the judge). */
  get active(): boolean {
    const c = this.ch;
    return Math.abs(c[1]!) + Math.abs(c[3]!) > 0.02 || c[5]! > 0.02 || c[23]! > 0.005 || Math.abs(c[14]!) > 0.02 || Math.abs(c[8]!) + Math.abs(c[11]!) > 0.02 || Math.abs(c[17]!) + Math.abs(c[20]!) > 0.02;
  }

  /** Apply the trunk bend / twist and the head snap to the pose (joint deltas; heading-frame axes, upright trunk). */
  applyAdditive(pose: PoseArray, trunkJ: Int32Array, trunkW: Float32Array, twistW: Float32Array, headJ: Int32Array, headW: Float32Array): void {
    const c = this.ch;
    const bx = c[8]!, bz = c[11]!, tw = c[14]!, hx = c[17]!, hz = c[20]!;
    if (Math.abs(bx) + Math.abs(bz) + Math.abs(tw) > 1e-5) {
      for (let i = 0; i < trunkJ.length; i++) rotPose(pose, 4 * trunkJ[i]!, bx * trunkW[i]!, tw * twistW[i]!, bz * trunkW[i]!);
    }
    if (Math.abs(hx) + Math.abs(hz) > 1e-5) {
      for (let i = 0; i < headJ.length; i++) rotPose(pose, 4 * headJ[i]!, hx * headW[i]!, 0, hz * headW[i]!);
    }
  }
}

/** pose[o..o+3] = q(rotation vector (x, y, z)) · pose[o..o+3]. */
function rotPose(pose: PoseArray, o: number, x: number, y: number, z: number): void {
  const th = Math.sqrt(x * x + y * y + z * z);
  if (th < 1e-9) return;
  const s = Math.sin(0.5 * th) / th, qx = x * s, qy = y * s, qz = z * s, qw = Math.cos(0.5 * th);
  const bx = pose[o]!, by = pose[o + 1]!, bz = pose[o + 2]!, bw = pose[o + 3]!;
  pose[o] = qw * bx + qx * bw + qy * bz - qz * by;
  pose[o + 1] = qw * by - qx * bz + qy * bw + qz * bx;
  pose[o + 2] = qw * bz + qx * by - qy * bx + qz * bw;
  pose[o + 3] = qw * bw - qx * bx - qy * by - qz * bz;
}
