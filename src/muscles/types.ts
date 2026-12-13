/**
 * Muscle system: turns the final blended ControlFrame into backend joint targets,
 * drive gains and assist forces. Owned by the core physics layer.
 */
import type { ControlFrame } from '../behaviours/types.js';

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

export interface MuscleOptions {
  /**
   * Passive joint friction torque when the motor is off (tone ~ 0), as a fraction of
   * the joint's peak torque. Applied to every joint once (Jolt only uses it while the
   * motor is off, so tone scaling would change nothing). Default DEFAULT_PASSIVE_FRICTION (0.001).
   */
  readonly passiveFriction?: number;
  /** Effective tone below which the motor is switched off. Default 1e-3. */
  readonly minTone?: number;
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
   */
  apply(frame: ControlFrame): void;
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
