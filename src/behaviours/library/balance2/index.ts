/**
 * bodyBalanceB — second, independent implementation of standing balance,
 * recovery stepping, stagger and give-up, built around FEED-FORWARD INTERNAL
 * JOINT TORQUES (virtual model control) on top of pose tracking.
 *
 * Public face (frozen): export `bodyBalanceB`, id 'bodyBalanceB', runs with
 * default params, events
 *   'step'             { foot: 'l' | 'r', x, z, length }  when the foot really left the ground
 *   'footDown'         { foot, x, z }                       when it is back on the ground
 *   'stepRetarget'     { foot, x, z }                       at most once per step, while it is in the air and
 *                                                           >= 0.10 s before touchdown: the revised landing point
 *   'balanceLost'      { reason }                           gave up; tone ramps down, then the layer fails
 *                      + at the trigger frame: comX/Y/Z, velX/Y/Z (COM, m, m/s), xiX/xiZ (capture point),
 *                        stanceL/R, contactL/R (booleans), swing ('l' | 'r' | '' when no swing was in progress),
 *                        targetX/Y/Z (that swing's target, 0 without a swing). One reused object: copy what you keep.
 *                      reasons include pelvisLow, tooMuchLean, maxSteps, staggerTimeout, footRoll, notCapturable,
 *                      stepBudget (maxRecoverySteps / maxRecoveryTime spent), hipsLow (knees buckled, pelvis low and dropping).
 *   'balanceRecovered' {}                                    stable again after a disturbance
 * `step` / `footDown` are generated from the feet's supporting-contact flags
 * (lift-off = 3 frames without support), so they always match foot reality; the
 * step's x, z is the PREDICTED landing point when the foot was swung on purpose
 * (announced as the swing begins; a stepRetarget revises it once, at commitment).
 * When and with which target the events are sent never changes the motion.
 *
 * DESIGN (controller.ts; helper layer dynamics.ts)
 *  - Torque layer: every step the controller computes desired joint torques and
 *    applies them as momentum-conserving PAIRS (+τ on the child part, −τ on the
 *    parent) through the assist buffer: internal muscle torques, net external
 *    wrench ≈ 0. Each joint is clamped to a fraction of jointMaxTorque·torqueScale
 *    (strength, legStrength, stagger decay and the layers below included).
 *  - Balance = centre-of-pressure control (Pratt/Englsberger capture point):
 *    cop = ξ + k·(ξ − ξref), clamped into the support polygon (standing), or as
 *    close to ξ as the stance sole allows (recovery swing). The COP is split over
 *    the stance feet (clamped into each sole); per foot the virtual force at the
 *    COM is F = w·(m g (c − p)/h, m g) — the linear-inverted-pendulum force that
 *    puts the centre of pressure at p — and is mapped to the stance-leg joints by
 *    the Jacobian transpose τ_j = −(c − p_j) × F (ankle, knee, hip; the leg acts
 *    on its parent side because its ground end is fixed).
 *  - Gravity compensation (subtree mass × lever) for the swing leg, trunk, neck
 *    and head; Jacobian-transpose inertial feed-forward for the swing foot.
 *  - PD pose tracking stays the backbone: stance legs by IK from a pelvis command
 *    (pelvis follows the measured one horizontally — balance comes from the
 *    torques — height from the knee bend and swing reach, orientation upright:
 *    the stance hips hold the trunk), swing leg by IK in the world from the
 *    actual pelvis, with a time lead on the trajectory (compensates the drives'
 *    damping lag, (c/k)·θ̇d + (I/k)·θ̈d for ζ ≈ 0.7) and a damping ratio that
 *    rises toward touchdown.
 *  - Stepping: step when the capture point moves more than `stepTrigger` from its
 *    standing position (while the body moves) or the predicted capture point
 *    nears the edge of the feet. Swing foot: the one on the side of the fall for
 *    lateral falls (unloaded first by a short weight shift when needed), the
 *    trailing / less loaded one for fore-aft falls. Landing point = capture point
 *    at touchdown (COP held on the stance sole) + overshoot, kept beside the stance
 *    foot, within reach; replanned during the first 65 % of the swing
 *    (rate-limited), ground probed by raycast. Swing: lift first, minimum-jerk
 *    travel, sin-like clearance arc, path kept clear of the stance leg, flat
 *    landing; touchdown on contact after 55 % of the swing.
 *  - After landing the COP law brings the body to rest; a closing step restores a
 *    normal stance (weight shifted onto the stance foot first).
 *  - Stagger: landings that do not capture raise a desperation level: shorter,
 *    lower steps, trunk pitched into the travel, leg strength decaying per step.
 *  - Give-up: pelvis low, trunk tilt, too many steps / too long, both feet off the
 *    ground, body contact, capture point out of reach → 'balanceLost', the last
 *    pose is held while tone ramps to failTone (trunk/head gravity support fading),
 *    then 'failed'.
 *  - Weakness: strength × the leg toneScale/torqueScale from below.
 *  - Arms/neck/head: a relaxed hang (upper-body layers blend over it).
 */
import { defineBehaviour } from '../../params.js';
import { createBalanceBController } from './controller.js';
import { BALANCE_B_PARAMS } from './params.js';

export const bodyBalanceB = defineBehaviour({
  id: 'bodyBalanceB',
  doc: 'Balance, recovery stepping, stagger and give-up with feed-forward internal joint torques (virtual model control) on top of pose tracking.',
  params: BALANCE_B_PARAMS,
  create(params, rig) {
    return createBalanceBController(params, rig);
  },
});

export { BALANCE_B_PARAMS } from './params.js';
export {
  BALANCE_B_TUNING, createBalanceBController, SINK_RATE, MODE_FAIL, MODE_SHIFT, MODE_STAND, MODE_SWING,
  type BalanceBController, type BalanceBDebug, type BalanceBParams, type StepRequest,
} from './controller.js';
