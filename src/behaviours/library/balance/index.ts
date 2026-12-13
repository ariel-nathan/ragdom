/**
 * bodyBalance — standing balance, recovery stepping and stagger, driven by
 * physics: every step it computes muscle targets (joint poses, tone, damping)
 * for a simulated body; nothing is played back.
 *
 * Public face (frozen): export `bodyBalance`, id 'bodyBalance', runs with
 * default params (`stack.start(bodyBalance)`), events
 *   'step'             { foot: 'l' | 'r', x, z, length }  at lift-off, world landing target
 *   'footDown'         { foot, x, z }                       at touchdown, where the sole landed
 *   'balanceLost'      { reason }                           it gives up; tone ramps down, then the layer fails
 *   'balanceRecovered' {}                                    stable again after a disturbance
 *
 * DESIGN (details in controller.ts)
 *  - State machine: STAND (double support: ankle + hip strategies, re-centring),
 *    STEP (single support, one foot swinging toward a continuously re-planned
 *    landing point), FAIL (gave up: hold the last pose and ramp tone down).
 *  - Stance control (virtual model through IK): the desired centre of mass
 *    comCmd = ref + kp·(ref − com) − kv·v/ω0 (+ a small integral) is turned into
 *    a pelvis target (pelvis − com offset measured), and the stance legs are
 *    solved with analytic leg IK (ik/leg.ts) from that pelvis target to the
 *    planted feet (flat on the measured ground normal). The PD drives then push
 *    the body toward it (ankle strategy). The pelvis orientation target
 *    (upright + lean) is enforced by the stance hips (hip strategy: the trunk
 *    pitches/rolls toward the fall when the capture point leaves the
 *    comfortable foot area). Planted joints are damped with the inertia they
 *    carry (high damping ratios), which removes the passive sway of the rig.
 *  - Step decision: the capture point ξ = x + ẋ/ω0 is extrapolated
 *    `predictionTime` ahead with the centre of pressure at the reachable edge of
 *    the soles; step when that predicted ξ comes within `stepThreshold` of the
 *    support polygon edge (or a stance foot is knocked off the ground).
 *  - Foot choice and placement: for each candidate swing foot the LIP model
 *    predicts ξ at touchdown with the COP on the other foot; the target is that
 *    point plus an overshoot along the motion (or the normal side-by-side spot
 *    when that already captures), constrained in the heading frame (no crossing
 *    of the stance foot, lateral/longitudinal/total reach limits). Costs: capture
 *    shortfall, travel, load share of the foot, recently landed feet. Ground is
 *    probed with ctx.world.raycast; holes, walls and too-high/low spots are
 *    replaced by shorter or sideways footholds when possible.
 *  - Swing: minimum-jerk horizontal path (with a detour around the stance foot),
 *    sin² clearance arc of `stepHeight`, toes up mid-swing, flat on the target
 *    ground normal at landing, a small trajectory lead for the PD lag; the target
 *    is re-planned every frame during the first 70 % of the swing (rate-limited:
 *    no teleporting), the swing can be aborted when pushed back the other way.
 *    Touchdown on contact; then the next step can follow after 60 ms.
 *  - Stagger: each landing that leaves ξ outside the new support raises a
 *    desperation level: shorter, lower steps, trunk leaning into the travel,
 *    lower pelvis, and leg stiffness decaying per step (staggerDecay).
 *  - Giving up: pelvis below giveUpHeight, trunk tilt beyond giveUpTilt, ξ beyond
 *    giveUpDistance from both feet, more than maxSteps steps or maxStaggerTime,
 *    both feet off the ground, or trunk/leg parts touching the world →
 *    'balanceLost' {reason}, then the last pose is held while leg and trunk tone
 *    ramp to failTone over failRampTime, and the layer returns 'failed'.
 *  - Weakness: `strength` × the leg toneScale/torqueScale of the layers below
 *    scale tone, torque, thresholds and give-up limits.
 *  - Arms/neck/head: a relaxed hang (upper-body layers blend over it).
 */
import { defineBehaviour } from '../../params.js';
import { createBalanceController } from './controller.js';
import { BALANCE_PARAMS } from './params.js';

export const bodyBalance = defineBehaviour({
  id: 'bodyBalance',
  doc: 'Standing balance (ankle/hip strategies), capture-point recovery stepping, stagger and a clean give-up.',
  params: BALANCE_PARAMS,
  create(params, rig) {
    return createBalanceController(params, rig);
  },
});

export { BALANCE_PARAMS } from './params.js';
export { createBalanceController, MODE_FAIL, MODE_STAND, MODE_STEP, type BalanceController, type BalanceDebug, type BalanceParams } from './controller.js';
