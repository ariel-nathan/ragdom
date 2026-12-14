/**
 * Muscle system: turns the final blended ControlFrame into backend joint targets,
 * drive gains and assist forces. Owned by the core physics layer.
 */
import type { ControlFrame } from '../behaviours/types.js';
import type { PartContacts } from '../sensors/types.js';
import type { GravityCompensationOptions } from './gravityComp.js';
import type { InertiaGainsOptions } from './inertiaGains.js';

export type { GravityCompensationOptions } from './gravityComp.js';
export type { InertiaGainsOptions } from './inertiaGains.js';

/**
 * Default passive joint friction (fraction of each joint's peak torque): 0.1 %, i.e. 0.22 N·m at the
 * hips and knees, 0.2 at the spine, 0.12 at the ankles, 0.09 at the shoulders, 0.05 at the neck.
 *
 * It only acts while a joint's motor is off (tone 0: dead / limp), so it is the tone-0 floor. It must
 * be physically small against gravity: a limp body has to fold from any posture. The spike value 0.02
 * (4.4 N·m at hip and knee, 2.4 per ankle, 4.0 at the spine) holds any posture within about 2° of
 * balance. Once the solver converged (40 velocity iterations) that kept a limp character standing
 * (pelvis 0.98 m after 5 s), standing after a balancer hand-off, or sitting upright on the ground.
 * At 0.001 the hip holds about 0.1° against the trunk above it and an ankle about 0.01° against the
 * whole body. Limp bodies fold from standing, crouch, trunk lean, kneeling, a chair and a ground sit,
 * and come to rest within 6 s. Below about 0.0005 some are still moving at 6 s.
 */
export const DEFAULT_PASSIVE_FRICTION = 0.001;

/**
 * Default passive damping of motor-off joints, as the damping ratio ζ of the limb hanging from each
 * joint: c_j = 2·ζ·sqrt(m_j·g·d_j·I_j) over the distal chain (muscles.ts, passiveDampingCoefficients).
 * At 0.4 (N·m·s/rad): clavicle 2.6, shoulder 2.1, elbow 0.41, wrist 0.04, neck 1.2, head 0.43,
 * hip 10.0, knee 1.8, ankle 0.08; the two spine joints 0 (they carry the trunk, which never hangs from
 * them, and damping them slowed a limp fold by up to 0.3 s).
 *
 * Velocity-proportional, so it cannot hold a posture: Jolt's motor-off friction limit is set each step
 * to DEFAULT_PASSIVE_FRICTION·τmax + c·|ω_rel|. Dry friction alone (0.1 %) leaves a limp limb swinging:
 * an arm released forward over a pinned pelvis was still moving after 10 s (hand path 8.4 m). With
 * 0.4 it is at rest (< 5 cm/s) within 2.0–2.75 s standing and 0.4–1.25 s lying on the back, in about
 * two swings. Limp folds keep their speed (head down 0.3 m: crouch 0.55 s, lean 0.55, kneel 0.45,
 * chair 0.62, ground sit 1.75 -> 1.50, rest stand 1.40 -> 1.43, B hand-off 0.83 -> 0.92) and a limp
 * collapse comes to rest sooner (phase 1: 3.93 -> 2.45 s).
 */
export const DEFAULT_PASSIVE_DAMPING = 0.4;

/**
 * Passive end-range band (degrees): within this distance of a joint limit the end-range tissue
 * torque acts (src/muscles/endRange.ts). Per side it is capped at half the distance from the rest pose
 * to that limit, so limits at the rest pose (knee and elbow extension) keep only the hard stop.
 */
export const DEFAULT_END_RANGE_BAND_DEG = 5;
/**
 * Passive end-range stiffness: the spring torque at the limit, as a multiple of the joint's peak torque
 * (quadratic in the penetration into the band, critically damped while moving into the limit, not
 * limited by maxTorque, acting whether the motor is on or off). 0 (the default) disables it: the whole
 * path is skipped and the simulation is bit-identical to having no end-range code. Opt in per world with
 * MuscleOptions.endRangeStiffness (e.g. 1). Off by default because the stability bound below keeps the
 * static spring too weak to matter against body weight, while at 1 it moves 60 of 1810 ten-seed B
 * verdicts (recovered 965 -> 961) and slows a limp collapse to rest (2.45 -> 3.15 s).
 * Applied as an implicit step on the two links' own inertias, so on a light link (hand, foot) the
 * effective stiffness is capped near I/dt² and the torque stays small; the hard limit is the backstop.
 * A limp character (all motors off, no assist) gets only the damping of fast arrivals (> 0.3 rad/s into
 * the limit), no static spring: any torque applied every step would keep its bodies from sleeping.
 * Effect at 1 (vs 0): max joint-limit violation over the ten-seed B set 4.89° -> 4.29° on the previous
 * worst run (runs above 4°: 13 -> 7; one new single-frame wrist spike of 7.5° from a hand-ground impact);
 * a drive pushing 12° past a limit stops 0.3–0.6° inside it; limp folds unchanged.
 */
export const DEFAULT_END_RANGE_STIFFNESS = 0;

export interface MuscleOptions {
  /**
   * Passive joint friction torque when the motor is off (tone ~ 0), as a fraction of
   * the joint's peak torque. Applied to every joint once (Jolt only uses it while the
   * motor is off, so tone scaling would change nothing). Default DEFAULT_PASSIVE_FRICTION (0.001).
   */
  readonly passiveFriction?: number;
  /**
   * Passive damping of motor-off joints as the damping ratio of the limb hanging from each joint
   * (velocity-proportional, zero at rest). Default DEFAULT_PASSIVE_DAMPING. 0 disables it.
   */
  readonly passiveDamping?: number;
  /** End-range band in degrees. Default DEFAULT_END_RANGE_BAND_DEG. */
  readonly endRangeBandDeg?: number;
  /** End-range torque at the limit as a multiple of peak torque. Default DEFAULT_END_RANGE_STIFFNESS (0: off, path skipped). */
  readonly endRangeStiffness?: number;
  /** Effective tone below which the motor is switched off. Default 1e-3. */
  readonly minTone?: number;
  /**
   * Gravity-compensation feed-forward (src/muscles/gravityComp.ts): every driven joint also gets the torque that
   * holds what it carries, re-rooted at the measured supports, as internal torque pairs. Undefined or scale 0 (the
   * default): off, the path is never built and the step is bit-identical to having no such code.
   */
  readonly gravityCompensation?: GravityCompensationOptions;
  /**
   * Inertia-scaled gains (src/muscles/inertiaGains.ts): stiffness and damping × I(q) / I_rest per joint, so the
   * natural frequency and damping ratio hold in every pose. Undefined (the default): off, never built.
   */
  readonly inertiaGains?: InertiaGainsOptions;
}

export interface MuscleSystem {
  /**
   * Apply one control frame: per joint j
   *   target   q_j = Rp0⁻¹ · D_j · Rc0           (child relative to parent, body space)
   *   tone     t   = clamp(tone_j · toneScale_j, 0, TONE_MAX)
   *   stiffness k = jointStiffness_j · t          (motor off when t < minTone)
   *   damping  c   = 2 · dampingRatio_j · sqrt(k · jointChainInertia_j)
   *   torque   τ   = jointMaxTorque_j · max(0, torqueScale_j)
   * then applies every assist force/torque of the frame and sums their magnitudes.
   * `states` (optional, STATE_STRIDE floats per part, this step's) enables the passive damping of
   * motor-off joints; the world always passes them. With `states` and `dt` it also applies the
   * passive end-range torques (src/muscles/endRange.ts); `contacts` tells it which sides are planted.
   */
  apply(frame: ControlFrame, states?: Float32Array, contacts?: PartContacts, dt?: number): void;
  /** Per joint, the passive end-range torque magnitude (N·m) applied in the last `apply`. */
  readonly endRangeTorque?: Float64Array;
  /** Per joint, the gravity-compensation torque magnitude (N·m) of the last `apply`; undefined when that option is off. */
  readonly gravityTorque?: Float64Array;
  /** Supported share of the body weight the gravity compensation used in the last `apply` (0 when off). */
  gravitySupport?(): number;
  /** Per joint, the inertia-gain ratio of the last `apply`; undefined when that option is off. */
  readonly inertiaRatio?: Float64Array;
  /** Joint targets sent in the last `apply` (4 floats per joint, q = parent⁻¹·child). */
  readonly targets: Float32Array;
  /** Drives sent in the last `apply` (stiffness, damping, maxTorque per joint). */
  readonly drives: Float32Array;
  /** Sum of assist force magnitudes (N) / torque magnitudes (N·m) applied in the last `apply`. */
  readonly assistForce: number;
  readonly assistTorque: number;
  /** Forget cached state (after a reset); the next `apply` re-sends everything. */
  reset(): void;
}
