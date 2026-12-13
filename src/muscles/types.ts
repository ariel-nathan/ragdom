/**
 * Muscle system: turns the final blended ControlFrame into backend joint targets,
 * drive gains and assist forces. Owned by the core physics layer.
 */
import type { ControlFrame } from '../behaviours/types.js';

export interface MuscleOptions {
  /**
   * Passive joint friction torque when the motor is off (tone ~ 0), as a fraction of
   * the joint's peak torque. Applied to every joint once (Jolt only uses it while the
   * motor is off). Default 0.02 (spike value).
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
