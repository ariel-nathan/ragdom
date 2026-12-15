/**
 * armReach — reach one or both hands to a target and hold it there: a world
 * point, a named body site (`site`, see BODY_SITES in bodySurface.ts), or a
 * point on one of the character's own parts (`part` + offset). The core of
 * reaching for a wound: hand to head, face, throat, chest, abdomen, flank, lower
 * back, pelvis, the other arm, thigh, knee, shin or foot, pressing on it.
 *
 * Region: arm_l and/or arm_r (only the reaching arm's joints get weight), plus
 * an additive trunk contribution on the lumbar / thoracic joints (`trunk`), the
 * other arm when it is the target, and for leg targets the target leg's hip, knee
 * and ankle (`cooperate` / `legs`, weighted by `legWeight`).
 * Recommended priority: PRIORITY.upperBody (10)..upperBodyHigh (20).
 *
 * How it works:
 *  - Target surface: the part-attached point (site or offset, in the part's rest
 *    axes from its centre of mass) is projected radially onto the part's
 *    collision shape (capsule / box / sphere); the shape gives the outward normal.
 *    The hand centre aims one hand radius off that surface point.
 *  - Hand choice ('auto'): a target on one arm is reached by the other hand, the
 *    knee, shin and foot by the opposite hand; otherwise the hand on the target's
 *    side of the midline; near the midline, the hand that is closer. If that hand
 *    is still more than 4 cm off 0.8 s after its planned arrival (blocked by the
 *    body, an arm lain on or held), the other hand takes over (once). 'both' sends
 *    both hands, side by side on the surface.
 *  - Contact: the palm centre, or the finger pads (`contact`, or the site's own
 *    choice, BodySite.contact); either way one hand radius off the skin.
 *  - Path: planned in the chest's rest space (bodyFrame.ts), so it rides along
 *    with body motion. From the current hand position, around the trunk when the
 *    straight line would pass through it (waypoints pushed radially out of the
 *    torso, e.g. round the flank for a hand going to the lower back; at head and
 *    neck height up the hand's own side, then round the front of the face), clear
 *    of a drawn-up target leg (in from the site's side), then to a
 *    waypoint `approach` metres off the surface along its normal, then in to the
 *    surface. The hand moves along it with a minimum-jerk profile (bell-shaped
 *    velocity, like human reaching) whose peak speed is `speed` × (0.6 + 0.8 ×
 *    path length, at most 2): longer moves are faster, as people's are. The end
 *    follows the live target (moving body parts, setParams).
 *  - Arm joints: a numerical solver over the whole arm (ik/armSolver.ts: clavicle,
 *    shoulder, elbow, wrist = 10 parameters inside the joint-limit model) puts the
 *    hand's contact point on the target with the palm facing the surface and the
 *    upper arm, forearm and hand out of every other body part (penetration
 *    residuals; the hand may sink into the target part by the press depth). At
 *    planning the final configuration is chosen from several starts, and the arm's
 *    configuration at every path vertex is solved by continuation along the path;
 *    every step the command tracks the path point pulled toward those keyframes
 *    (so the arm stays on the branch that follows the route), restarting from the
 *    keyframe when the local step is stuck. Each arm joint's command is
 *    rate-limited (`maxJointSpeed`) and kept within
 *    35° of its measured rotation, clamped to the joint range: a PD motor driven
 *    toward a target far away can take the long way round through the limits and
 *    stick there (seen on overhead targets).
 *  - The other arm as target: it comes forward to meet the hand (additive, 0.6 s):
 *    for the forearm and hand shoulder flexion 30°, internal rotation 50°, elbow
 *    90°; for the upper arm out to the side (flexion 30°, abduction 30°, elbow 60°: the
 *    forearm points forward, out of the reaching hand's way); for the shoulder and elbow
 *    higher and across (flexion 60°,
 *    adduction 20°, internal rotation 40°, elbow 100°), which opens those faces to
 *    the other hand. The hand plans once the arm is mostly there and rises over it
 *    on its own side (first, for the high pose).
 *  - Leg targets (knee, shin, foot, inner thigh), `cooperate`: when the target
 *    leg bears no weight (its foot sensor: no contact, or a contact force under
 *    15 % of body weight; without a force reading, load share ≤ 25 % or the body
 *    not upright / crouched), or with `legs`, the leg is drawn toward the hand first: the hip
 *    flexion / abduction / rotation and knee flexion are searched (anatomical
 *    ranges; hamstrings limit hip flexion with a straight knee; the leg stays
 *    medial to the arm except to open the inner thigh; the knee and ankle out of
 *    the trunk; least motion), the toes point for the top of the foot, and the arm
 *    plans once the leg is nearly there. Leg joints are written additively with
 *    pose weight `legWeight`, so a balance layer below can keep a share.
 *  - Trunk assistance (`trunk`): when the contact point is further from the
 *    shoulder than a comfortable 85 % of the arm's length (95 % when a leg bears
 *    weight: lean less on the feet), the spine joints between the chest and the
 *    target's part (lumbar and thoracic for the pelvis, legs and world points;
 *    thoracic only for the lower trunk) rotate the shoulder toward it by just the
 *    angle needed. For targets below the shoulder bending forward comes first (the
 *    least flexion that brings the target in, searched), then the remaining
 *    rotation / lateral bend. Additive on the layers below, speed-capped (100°/s),
 *    clamped to the joint limits.
 *  - Standing on the feet (a balance layer below owns the legs): the trunk
 *    contribution is scaled by a stability gain from the sensors' stability margin
 *    (capture point to the support-polygon edge: full above 5.5 cm, none below
 *    2 cm, smoothed), and the hand's path clock slows as the gain drops, so the
 *    reach never pushes the capture point out of the feet. On a weight-bearing leg
 *    (`legs` unset) a target more than 8 cm below the knee joint, or one whose
 *    contact point lies inside the other leg (the inner thigh with the legs
 *    together), is declined at once: 'assistNeeded' with the residual and the
 *    leg posture, the body left as it is.
 *  - Caught on the way (a hand still more than 4 cm off 0.4 s after the planned
 *    arrival, e.g. stopped on the other arm or a leg): the path is replanned once
 *    from where the hand is (once).
 *  - Closed loop: an integral of the measured hand error (from sensors.states)
 *    once the hand is near the end (`correction` 1/s, bounded to 8 cm, frozen and
 *    leaking while the hand is blocked more than 7 cm from its own command)
 *    removes the static sag of the position-controlled arm; for pressing targets
 *    only the outward error along the normal is excluded (a hand held off by the
 *    contact is not sagging; a hand short of the surface is still pulled in).
 *  - Contact press: the hand target is set `press` × 3 cm inside the surface;
 *    the muscles push the hand onto the part (self-collision stops it on the
 *    surface). The push is bounded by stiffness × that depth.
 *  - Legs needed but not allowed (a loaded leg without `legs`, or `cooperate`
 *    off): the arm and trunk get as close as they can; if the hand is still more
 *    than 4 cm off 0.3 s after the planned arrival, 'assistNeeded' reports the
 *    residual and the leg posture (hip / knee flexion) that would bring the target
 *    within reach, for a balance layer to act on.
 * Events: 'reached' {hand, distance} once the hand point is within `tolerance`
 * of the contact point for 0.1 s; 'unreachable' {hand, residual, outOfReach} if the IK
 * cannot get within 4 cm for 0.3 s after the planned arrival (the arm then stays
 * as close as it can get), or at once with outOfReach: true for a point on the back
 * no person reaches (BACK_MID: between the shoulder blades; the hand goes to the
 * nearest point a person gets to toward it, residual = how far that is from it, and
 * reports neither 'reached' nor 'lost' there); 'assistNeeded' {hand, residual, leg, hipFlexion,
 * kneeFlexion} (m, 'left'|'right', degrees) for leg targets beyond arm + trunk
 * reach; 'lost' {hand, distance} when a reached hand is pulled away to more than
 * 3 × tolerance. With `finishOnReach` the behaviour succeeds on reaching (hands
 * go back as the layer fades out); otherwise it holds until stopped.
 * Live params (setParams): changing target / site / part / hand / approach
 * replans from the current hand positions; moving the point or offset just moves
 * the end of the current path (so a target updated every frame is tracked smoothly).
 */
import { writeJointDofs } from '../anatomy.js';
import { HUMANOID } from '../../rig/humanoid.js';
import type { RigInfo } from '../../rig/types.js';
import { partPointToWorld, partRestDirToWorld, partRestRotationDelta, partRestToWorld, worldDirToPartRest, worldToPartRest } from '../bodyFrame.js';
import { BODY_SITE_NAMES, projectToSurface, siteFor, surfaceDistance } from '../bodySurface.js';
import { armChain, createArmIKResult, fingerPadOffset, handContactPoint, solveArmIKInto, type ArmIKOptions } from '../ik/arm.js';
import { ARM_DOFS, ArmSolver } from '../ik/armSolver.js';
import { defineBehaviour } from '../params.js';
import { clampJointInto } from '../poseKernels.js';
import { angleBetween, conjInto, mulInto, slerpInto } from '../quat.js';
import { KIND_HINGE, rigCache, type RigCache } from '../rigCache.js';
import { rigMeasures, stockMeasures } from '../rigScale.js';
import { TONE_MAX, type BehaviourContext, type BehaviourStatus, type ControlFrame } from '../types.js';
import { addJointDofs, hingeD, normalize32, rateLimitJoint, shoulderD, trackDof, upperJoints } from './upperBody.js';

/** Local (not imported): under module runners that wrap imports in getters (vitest), every read
 *  of an imported number is a getter call whose double result is boxed (16 B) on hot paths. */
const DEG = Math.PI / 180;

/** The stock body's 21 parts (a wound on any of them is held by part). */
const PART_NAMES = HUMANOID.parts.map((p) => p.name);
const HAND_RADIUS = 0.035;
/** Torso keep-out in chest rest space (character at rest at the origin): box half-width, depth, height range; head sphere.
 *  The numbers are the stock body's; each rig moves them by how far its own feature lies from the stock one (keepOutOf;
 *  set per character at the top of update), so on the stock body they are these values exactly. */
let TORSO_X = 0.17, TORSO_Z = 0.13, TORSO_Y0 = 0.9, TORSO_Y1 = 1.52, HEAD_Y = 1.68, HEAD_R = 0.1;
/** Neck: vertical capsule on the midline from NECK_Y0 to NECK_Y1, radius NECK_R. Thigh / shin radii (legBlocked). */
let NECK_Y0 = 1.47, NECK_Y1 = 1.6, NECK_R = 0.045, THIGH_R = 0.07, SHIN_R = 0.05;
const STOCK_KEEP_OUT = [TORSO_X, TORSO_Z, TORSO_Y0, TORSO_Y1, HEAD_Y, HEAD_R, NECK_Y0, NECK_Y1, NECK_R, THIGH_R, SHIN_R] as const;
const KEEP_OUT = new WeakMap<RigInfo, Float64Array>();
/** The keep-out numbers for a rig: stock number + (rig feature − stock feature). */
function keepOutOf(rig: RigInfo): Float64Array {
  let k = KEEP_OUT.get(rig);
  if (!k) {
    const m = rigMeasures(rig), s = stockMeasures();
    const d = [m.trunkHalfX - s.trunkHalfX, m.trunkHalfZ - s.trunkHalfZ, m.pelvisBottom - s.pelvisBottom, m.chestTop - s.chestTop, m.headY - s.headY,
      m.headR - s.headR, m.neckY0 - s.neckY0, m.neckY1 - s.neckY1, m.neckR - s.neckR, m.thighR - s.thighR, m.shinR - s.shinR];
    k = Float64Array.from(STOCK_KEEP_OUT, (v, i) => v + d[i]!);
    KEEP_OUT.set(rig, k);
  }
  return k;
}
/** The set now in the module variables: reassigning a double to a module `let` boxes it (an allocation per value), so
 *  they are written only when another rig's set is needed. */
let keepOutNow: Float64Array | null = null;
function useKeepOut(k: Float64Array): void {
  if (k === keepOutNow) return;
  keepOutNow = k;
  TORSO_X = k[0]!; TORSO_Z = k[1]!; TORSO_Y0 = k[2]!; TORSO_Y1 = k[3]!; HEAD_Y = k[4]!; HEAD_R = k[5]!;
  NECK_Y0 = k[6]!; NECK_Y1 = k[7]!; NECK_R = k[8]!; THIGH_R = k[9]!; SHIN_R = k[10]!;
}
/** Radius (from the torso axis) of the waypoints that route the hand round the trunk. */
/** Leg targets more than this far below the knee joint (rest) are declined on a weight-bearing leg. */
const KNEE_BAND = 0.08;
/** Re-plans of a hand caught on the way (more than 4 cm off 0.4 s after its planned arrival), per target. */
const MAX_REPLANS = 1;
/** A held hand knocked or slid off (beyond the contact tolerance for SLIP_TIME s) lays its path out again from where it
 *  is, still held (no 'lost' unless it ends 3 tolerances off), up to MAX_SLIPS times per target. */
const SLIP_TIME = 0.25, MAX_SLIPS = 4;
/** hand: 'both': each hand this far (m) to the side of the contact point. At 5.5 cm the two hands touched
 *  and squeezed each other, bending a wrist up to 2.8° past its limit (stiff solver, 40 iterations). */
const BOTH_HALF_GAP = 0.07;
/** hand: 'both' with `stack`: the top hand's contact centre lies one hand thickness (STACK_LIFT, m: the hand capsule's
 *  diameter) further out along the wound's normal than the bottom hand's, so its palm lies on the back of the bottom
 *  hand and its press goes through it. Not within the tolerance STACK_WAIT (s) after its planned arrival, the top hand
 *  goes beside the bottom one instead (centres STACK_SIDE apart along the surface). */
const STACK_LIFT = 2 * HAND_RADIUS, STACK_WAIT = 0.3, STACK_SIDE = 2 * BOTH_HALF_GAP;
/** releaseHand: the released hand backs off DROP_LIFT (m) along the normal over DROP_LIFT_TIME (s), then its commands
 *  ease into the layers below over DROP_FADE (s). A bottom hand under a stacked one waits DROP_EASE (s) while the top
 *  hand stops pressing and lifts DROP_HOVER (m) off it, then slides out back along its own length (toward the wrist, in
 *  the surface) by that length (the hand capsule's, end to end: 0.19 m on the stock body) over DROP_SLIDE_TIME; then the
 *  top hand comes down onto the wound at DROP_LAY (1/s, of one hand thickness), pressing again as it lands. (Pressed
 *  through a hand that slid away, the top hand fell onto the wound, 5 cm in 0.1 s.) A shorter slide leaves the hands still
 *  crossed: with the shoulder joints 0.38 m apart the hands lie more nearly end to end across the chest, and after a fixed
 *  0.15 m slide (set on 0.46 m shoulders) the bottom hand, easing back to the layers below, came up off the chest into the
 *  top hand and carried it 3.9-4.3 cm off the wound's normal (reach stack, bottom released). */
const DROP_LIFT = 0.1, DROP_LIFT_TIME = 0.4, DROP_FADE = 0.6, DROP_LAY = 2.5;
const DROP_EASE = 0.2, DROP_HOVER = 0.01, DROP_SLIDE_TIME = 0.4;
/** ... and the top hand comes down DROP_LAY_WAIT (s) after the bottom hand is out (as that eases away, its hand passes
 *  under the top one). */
const DROP_LAY_WAIT = 0.3;
/** stack: the top hand's path takes STACK_DELAY (s) longer, so it lands after the bottom one (arriving first, it met the
 *  bottom hand on its way in, 4 mm into it). */
const STACK_DELAY = 0.25;
/** ... and comes in from STACK_APPROACH (m) further out along the normal: from the usual approach point its way in ran
 *  into the fingers of the bottom hand (which point to the top hand's side), and it stayed wedged there, 2.4 cm off. */
const STACK_APPROACH = 0.1;
/** The press of a stack is shared: the top hand presses STACK_PRESS_TOP of `press` through the bottom one, the bottom hand
 *  STACK_PRESS_BOTTOM of it on its own. Two full presses (bottom squeezed between the top hand and the body) sank the
 *  bottom hand's fingers 1.5-2 cm into the chest and the hands 5-8 mm into each other (the physics lets a loaded contact
 *  creep within its penetration slop); a single hand pressed on its own sits 0.2 mm in. The top hand stops STACK_HOVER (m)
 *  off the back of the bottom one and comes down and presses over STACK_LAND (s) after its arrival. */
const STACK_PRESS_TOP = 0.5, STACK_PRESS_BOTTOM = 0.3, STACK_HOVER = 0.015, STACK_LAND = 0.4;
/** stack: the top hand's place follows the bottom hand where it actually is (its offset from its own place, up to
 *  STACK_FOLLOW m, smoothed at STACK_FOLLOW_RATE 1/s): aimed at the bottom hand's ideal place, the top hand pressed on
 *  its edge and pushed it 2-2.5 cm off the wound. */
const STACK_FOLLOW = 0.04, STACK_FOLLOW_RATE = 8;
/** A hand still closing in on its target is not judged yet: every PROGRESS (m) it gains on its best
 *  distance so far restarts the clock of the decisions on a slow hand (replan, other hand, unreachable,
 *  assistNeeded). Without it those decisions flip on a few ms of arrival time (solver noise, the mirror side). */
const PROGRESS = 0.01;
/**
 * No silent miss: every reach ends reached, 'unreachable' or 'assistNeeded'. A hand more than
 * min(tolerance / 2, BLOCK_DIST) off its contact point that comes no BLOCK_PROGRESS closer for BLOCK_TIME
 * (BLOCK_TIME_REACHED after a 'reached' within the tolerance that never got within that distance; a hand that got
 * there and drifts reports only 'lost'), or that is still off BLOCK_DEADLINE after its first planned
 * arrival, reports 'unreachable' with residual = its distance: something the IK does not model stops it (a
 * limb in the way), or the integral took the aim where the arm cannot follow. It keeps trying (a caller may stop it).
 */
/** Contact tolerance (m) for a hand on the other arm (a palm covers it; 'tolerance' when larger). */
const LIMB_TOL = 0.06;
/** ... and while the palm lies on that limb (contact point within LIMB_TOUCH of its surface): the hand covers the wound. */
const LIMB_TOL_TOUCH = 0.09, LIMB_TOUCH = 0.02;
const BLOCK_DIST = 0.02, BLOCK_PROGRESS = 0.003, BLOCK_TIME = 0.6, BLOCK_TIME_REACHED = 1.0, BLOCK_DEADLINE = 1.0;
/** ... and a hand more than `tolerance` off and not reached REACH_DEADLINE (s) after its target was set reports 'unreachable'
 *  (whatever slowed it: the balance gate holding the path clock back while the body steps, a re-plan, a target that
 *  moves away): a hit leg's inner-thigh wound sat 8.5 cm off for 1 s at the end of a 3.2 s run with no event at all.
 *  A hand on its way to the body, the head or the other arm has 1.6 s (a hand to a wound comes in about 1-1.5 s; one that
 *  takes longer is honestly declined, rather than arriving late: the neck behind a hand knocked back by the hit came in
 *  at 2.2 s); one going down to the shin or the foot (a bend) has REACH_DEADLINE_LOW. (It reports; the hand goes on, and
 *  a later arrival still reports 'reached'.) A recovery step taken meanwhile extends it by the time the step takes
 *  (a foot in the air while on its feet), by up to STEP_EXTRA (s): a hand arriving a little late during a step is better
 *  than no hold (with no cap, the neck behind a staggering body came in at 2.2 s again). */
const REACH_DEADLINE = 1.6, REACH_DEADLINE_LOW = 2.5, STEP_EXTRA = 0.3;
/** A hand that has come down on the back more than SLIDE_D (m) off its point (the arm lagged its command on the way and
 *  the palm landed beside the point) is not pressed in while it slides over: its press eases off (and the palm lifts
 *  SLIDE_HOVER, m) at SLIDE_RATE (m/s), and comes back once it is within SLIDE_D_OFF (m). Pressed in, it stuck where it landed (the left
 *  hand on the right kidney, standing: 7.5 cm off, 0.3-0.5 s, then broke free; the right hand on the left kidney a
 *  few frames sooner or later, so the two sides came out on either side of the deadline). Only on the back: a palm
 *  eased off the side of the neck or a knee slid away (ground neck side 21 cm off; the balanced knee lost its
 *  assistNeeded). */
const SLIDE_D = 0.03, SLIDE_D_OFF = 0.015, SLIDE_HOVER = 0.008, SLIDE_RATE = 0.1;
/** Path clock lag (paths routed round the head only): while the hand is more than LAG_GAP0 (m) behind its command the
 *  path clock slows, by up to LAG_SLOW (fraction of real time) at LAG_GAP0 + LAG_GAP1. Run on ahead, the command (going
 *  behind the head) was reached by the shortest way, over the top: the hand landed on the crown, pushed the head down
 *  16 cm and sat there until a re-plan (back of the head 1.6 -> 2.0 s at speed 1.6). On the trunk route the same gate
 *  held hands caught on the hip for good, and a moving target (the other arm) never let the clock run. */
const LAG_GAP0 = 0.08, LAG_GAP1 = 0.12, LAG_SLOW = 0.8;
/** A hand more than CAUGHT_GAP (m) behind its command that moves slower than CAUGHT_V (m/s, chest frame) for CAUGHT_TIME (s)
 *  before its arrival is caught on the way (on the head, the hip): it re-plans from where it is (one of MAX_REPLANS). */
/** Comfort pull (m per rad) toward the hanging arm: shoulder girdle (clavicle), shoulder swing. */
const COMF_CLAV = 0.08, COMF_PROTRACT = 0.08, COMF_SHOULDER = 0.03;
/** Goal position error (m) above which the comfortable goal counts as out of reach: the pull drops to COMF_FAR (girdle and a raised arm allowed). */
const COMF_MISS = 0.012, COMF_FAR = 0.15;
/** Arrived: the palm's gap to the surface (m, from its centre) and the hand's distance from its point (m) over which the
 *  comfort pull gives way (COMF_GIVE per s), and under which it comes back (COMF_BACK per s). */
const COMF_PREC = HAND_RADIUS + 0.009, COMF_PREC_OFF = HAND_RADIUS + 0.004, COMF_PREC_D = 0.018, COMF_PREC_D_OFF = 0.012, COMF_GIVE = 2, COMF_BACK = 0.2;
/** ... or whose palm faces the surface worse than this (cos): the throat with the elbow held down got no palm contact. */
const COMF_FACE = 0.8;
const CAUGHT_GAP = 0.12, CAUGHT_V = 0.25, CAUGHT_TIME = 0.15, CAUGHT_GAIN = 0.01;
/** Most (m) a palm's contact point on the other arm slides along it to clear the body the arm hangs from. */
const CLEAR_MAX = 0.025;
/** A held hand this far (m) off its point is drifting: the correction pulls it back without the dead band, at DRIFT_GAIN
 *  times its gain (a palm on the side of the head, lying on the back, creeps down over it at 0.8 cm/s, more when the
 *  body moves under it), and its press eases to half meanwhile (as SLIDE_D: fully pressed, the palm pulled back dragged
 *  the unsupported head round under it and slid further off, 2.1 cm; with no press left, a palm on a knee slid to
 *  either side, the two sides' ends 1.7 cm apart). */
const HOLD_DRIFT = 0.012, DRIFT_GAIN = 2, DRIFT_GAP = 0.008;
/** ... and DRIFT_AWAY (m) further off than the nearest it has been: a hand that came to rest 1.7 cm short (lying on
 *  the side, a palm on the forehead) is not drifting, and pulled in like one it went across to 1.3 cm on the other side. */
const DRIFT_AWAY = 0.004;
/** A hand reported unreachable whose command is more than BLOCK_GAP (m) past it and that gains nothing (BLOCK_PROGRESS)
 *  for BLOCK_STALL s is stopped by the body (the foot lifted behind, standing, with the shin across the way: the arm
 *  pressed the palm on along the shin, the wrist 3.7° past its limit); from then on its aim stays within BLOCK_LEASH (m)
 *  of the hand (one still closing in is not held back: an inner thigh reported at the deadline got there 0.6 s later). Not on the other arm (that arm moves to meet
 *  the hand and gets there after the report: leashed, eight arm holds ended 2-5 cm off). */
const BLOCK_GAP = 0.07, BLOCK_LEASH = 0.04, BLOCK_STALL = 0.25;
/** Dead band (m) of the closed-loop correction round the contact point. */
const CORR_DEADBAND = 0.01;
/** A cooperating leg stops once the hand is this close (m) to the contact point on it. */
const LEG_HOLD_DIST = 0.012;
/** How deep (m) the pressing hand may sink into the skin before the correction draws it back. */
const SINK = 0.004;
/**
 * Hold on a blocked press: a hand on the skin of its target (within HOLD_BAND of the contact centre along the
 * normal) whose command runs more than HOLD_GAP past it is pressing against a rigid part, not sagging. Winding the
 * correction further in only stores force that later slips (stick-slip round the site); instead the correction
 * stops pulling along the normal, slides the hand along the surface toward the site, and eases its press into
 * the part down to HOLD_PUSH (at HOLD_EASE /s).
 */
/** (3 cm let a hand pressed on the side of the head, relaxed neck, push it away: at 20 solver iterations it
 *  followed the yielding head 0.9 → 2.2 cm in the last 0.5 s of the table run; 2.5 cm holds it at 0.2 cm.) */
const HOLD_GAP = 0.025;
const HOLD_BAND = 0.006;
const HOLD_PUSH = 0.005;
const HOLD_EASE = 3;
/** Stability margin (m) at which a standing reach stops leaning / slows to its minimum, and the band above it where it gives way gradually. */
const STAB_MIN = 0.02, STAB_BAND = 0.035;
/** Leg cooperation: cost (per m) of the contact point or the ankle lying out past the reaching shoulder. */
const LEG_MEDIAL_K = 1;
/** Leg cooperation, foot targets: the forearm needs this clearance (m) from thigh and shin on its way to the foot; cost per m short. */
const FOREARM_CLEAR = 0.09, FOREARM_CLEAR_K = 3;
/** Leg cooperation: cost per degree of hip flexion past what the hamstrings allow at that knee angle
 *  (0.004 left the knee straight on a standing same-hand shin: the hand closed over a taut leg, 3.2 cm). */
const LEG_HAMSTRING_K = 0.008;
const ROUTE_R = 0.3;
/** Straight approach: the approach point is at least this far (m, for approach 0.1; scaled with it) off the surface along its normal. */
const STRAIGHT_LIFT = 0.04;
/** Margin (m) of a trunk waypoint outside the torso keep-out. */
const ROUTE_M = 0.03;
/**
 * Behind the back, as a person can (ordinary anatomy). From below (the arm extended, turned in, the elbow bent: the
 * hand-behind-the-back reach) the thumb comes to about T7-T10, the palm's centre (what presses on a wound) some 6 cm
 * lower, about T11; between the shoulder blades and up the mid-thoracic spine a palm cannot be laid, from below or over
 * the shoulder (over the top the finger tips reach about T3, the palm stays at the base of the neck). A back target above
 * the limit is out of a person's reach: the hand goes to the nearest point a person gets to toward it (up the back from
 * below to the limit, or over the shoulder onto the nape when that is nearer) and 'unreachable' reports it (outOfReach).
 * The limit on the contact centre's height (chest rest) below the shoulder joint, as a fraction of the shoulder joint's
 * height above the lumbar joint (0.386 m on the stock body): BACK_MID at the midline (0.208 m: T11 on the stock body);
 * on the hand's own side it rises by up to BACK_OWN at the trunk's edge (the back of the ribs at the side, reached round
 * the flank), on the far side it falls by up to BACK_FAR (from below, reaching across the back is harder).
 */
const BACK_MID = 0.54, BACK_OWN = 0.18, BACK_FAR = 0.16;
/** A trunk surface point is on the back when its outward normal (rest) points back more than this (z). */
const BACK_FACING = -0.5;
/**
 * Shoulder extension (pure, from the hanging arm) a reach behind the back may use: a person's is about 50-60 degrees;
 * the arm's limit model lets the solver take the upper arm back to 60-90 degrees from the vertical with the elbow raised
 * behind (the hand up the back with the elbow at shoulder height, a pose no one makes). The solver's shoulder box is
 * narrowed to it for a target on the back (the physics limits are the rig's).
 */
const BACK_EXT = 45 * DEG;
/** Continuation step stuck: position error (m) or penetration (m) above which it re-seeds from the analytic solution. */
const CONT_STUCK = 0.02, CONT_STUCK_PEN = 0.01;

/** Torso + head keep-out in chest rest space, inflated by the hand radius. */
function insideKeepOut(x: number, y: number, z: number): boolean {
  const m = HAND_RADIUS + 0.015;
  if (x > -TORSO_X - m && x < TORSO_X + m && y > TORSO_Y0 && y < TORSO_Y1 && z > -TORSO_Z - m && z < TORSO_Z + m) return true;
  const dy = y - HEAD_Y;
  if (x * x + dy * dy + z * z < (HEAD_R + m) * (HEAD_R + m)) return true;
  return y > NECK_Y0 && y < NECK_Y1 && x * x + z * z < (NECK_R + m) * (NECK_R + m);
}

/**
 * Goal aim of hand h into W_4_7 (world): the contact point W[0..2] pressed press · 3 cm along -NR, plus
 * the correction corr[3h..], from chest rest space. At module level (see trunkTargetInto), the press read
 * from params inside: no double argument.
 */
function goalAimInto(rig: RigInfo, st: ArrayLike<number>, chestPart: number, part: number, params: { readonly press: number },
  W: Float64Array, NR: Float64Array, corr: Float64Array, h: number, W_27_30: Float64Array, W_4_7: Float64Array, RT: Float64Array): void {
  const pressDepth = part >= 0 ? 0.03 * params.press - RT[1]! : 0;
  W[27] = W[0]! - pressDepth * NR[0]! + corr[3 * h]!;
  W[28] = W[1]! - pressDepth * NR[1]! + corr[3 * h + 1]!;
  W[29] = W[2]! - pressDepth * NR[2]! + corr[3 * h + 2]!;
  partRestToWorld(rig, st, chestPart, W_27_30, W_4_7);
}

/** Configure a solver for the current target (finger-pad offset, the part it may press into). */
function setupSolverFor(sv: ArmSolver, padOffset: Float64Array, h: number, fingers: boolean, part: number, params: { readonly press: number; readonly clavicle: number }): void {
  const pressDepth = part >= 0 ? 0.03 * params.press : 0;
  sv.fingerOffset = fingers ? padOffset[h]! : 0;
  sv.allowPart = part;
  sv.allowDepth = pressDepth + 0.01;
  sv.setClavicleShare(2 * params.clavicle);
}

/** Squared distance from point p to the segment a → b. */
function pointSegDist2(px: number, py: number, pz: number, ax: number, ay: number, az: number, bx: number, by: number, bz: number): number {
  const ux = bx - ax, uy = by - ay, uz = bz - az, l = ux * ux + uy * uy + uz * uz;
  let t = l > 1e-12 ? ((px - ax) * ux + (py - ay) * uy + (pz - az) * uz) / l : 0;
  t = t < 0 ? 0 : t > 1 ? 1 : t;
  const dx = ax + t * ux - px, dy = ay + t * uy - py, dz = az + t * uz - pz;
  return dx * dx + dy * dy + dz * dz;
}

/** True when the straight segment a → b (chest rest space) passes through the keep-out. */
function segmentBlocked(ax: number, ay: number, az: number, bx: number, by: number, bz: number): boolean {
  for (let k = 1; k < 12; k++) {
    const t = k / 12;
    if (insideKeepOut(ax + (bx - ax) * t, ay + (by - ay) * t, az + (bz - az) * t)) return true;
  }
  return false;
}

/**
 * Trunk assistance target for hand h (the closure 'trunkTarget' in armReach): the rotation (about the lowest pivot
 * pj, in its parent's rest axes; `pv` the pivot points, rest space) that brings the rest shoulder sj within 85 % of the arm's length of the contact
 * centre CW (95 % on the feet, loaded), forward flexion first for targets below the pelvis. Writes the target
 * rotation vector into TR[2], TR[5], TR[8]. At module level, not a per-instance closure: a reach started after an
 * earlier one ran its copy of a closure unoptimized (the first instance's compiled code is tied to its context),
 * boxing every number (~0.6 kB per update) until it tiered up again, ~25k updates later.
 */
function trunkTargetInto(
  rig: RigInfo, states: Float32Array | Float64Array, cache: RigCache, params: { readonly trunk: number }, TR: Float64Array, W: Float64Array,
  W_30_33: Float64Array, CW: Float64Array, armLen: readonly number[], h: number, pivots: number, pivotParent: number, pj: number, sj: number, loaded: boolean,
  pv: Float64Array, gain2: number,
): void {
  TR[2] = 0; TR[5] = 0; TR[8] = 0;
  if (pivots === 0 || params.trunk <= 0 || pivotParent < 0) return;
  const an = cache.anchor;
  // contact centre in the pivot parent's rest space
  worldToPartRest(rig, states, pivotParent, CW, W_30_33);
  const ax = an[3 * sj]! - pv[3 * pj]!, ay = an[3 * sj + 1]! - pv[3 * pj + 1]!, az = an[3 * sj + 2]! - pv[3 * pj + 2]!;
  const bx = W[30]! - pv[3 * pj]!, by = W[31]! - pv[3 * pj + 1]!, bz = W[32]! - pv[3 * pj + 2]!;
  const a = Math.sqrt(ax * ax + ay * ay + az * az), b = Math.sqrt(bx * bx + by * by + bz * bz);
  if (a < 1e-6 || b < 1e-6) return;
  // on the feet the arm extends further before the trunk leans (a forward lean moves the
  // centre of mass toward the edge of the feet): 95 % of the arm's length, else 85 %
  const D = (loaded ? 0.95 : 0.85) * armLen[h]!;
  const d0 = Math.sqrt((ax - bx) ** 2 + (ay - by) ** 2 + (az - bz) ** 2);
  if (d0 <= D) return;
  // the upper pivot turns the shoulder on a shorter radius: a little extra angle
  const gain = (pivots === 2 ? gain2 : 1) * params.trunk;
  let fl = 0, ax2 = ax, ay2 = ay, az2 = az;
  if (pivots === 2 && by < 0) {
    // a target below the pelvis: bend forward first (the spine's large range; a person
    // reaching to the knee folds forward): the flexion (−20..80°) that brings the shoulder
    // within reach for the least bend, 8 cm of shortfall per rad of bend; lateral bend and
    // twist only finish what flexion cannot
    let bestS = d0 - D;
    for (let k = -10; k <= 40; k++) {
      const t = 2 * k * DEG, c = Math.cos(t), sn = Math.sin(t);
      const y2 = ay * c - az * sn, z2 = ay * sn + az * c;
      const dd = Math.sqrt((ax - bx) ** 2 + (y2 - by) ** 2 + (z2 - bz) ** 2);
      const sc = (dd > D ? dd - D : 0) + 0.08 * Math.abs(t);
      if (sc < bestS) { bestS = sc; fl = t; }
    }
    const c = Math.cos(fl), sn = Math.sin(fl);
    ay2 = ay * c - az * sn; az2 = ay * sn + az * c;
    fl *= gain;
    if (fl > 80 * DEG) fl = 80 * DEG;
  }
  TR[2] = fl; TR[5] = 0; TR[8] = 0;
  const d1 = Math.sqrt((ax2 - bx) ** 2 + (ay2 - by) ** 2 + (az2 - bz) ** 2);
  if (d1 <= D) return;
  let cphi = (ax2 * bx + ay2 * by + az2 * bz) / (a * b);
  cphi = cphi > 1 ? 1 : cphi < -1 ? -1 : cphi;
  const phi = Math.acos(cphi);
  let cn = (a * a + b * b - D * D) / (2 * a * b);
  cn = cn > 1 ? 1 : cn < -1 ? -1 : cn;
  let th = phi - Math.acos(cn);
  if (th <= 0) return;
  th *= gain;
  if (th > 80 * DEG - Math.abs(fl)) th = Math.max(0, 80 * DEG - Math.abs(fl));
  let nx = ay2 * bz - az2 * by, ny = az2 * bx - ax2 * bz, nz = ax2 * by - ay2 * bx;
  const nl = Math.sqrt(nx * nx + ny * ny + nz * nz);
  if (nl < 1e-9) return;
  nx /= nl; ny /= nl; nz /= nl;
  TR[2] = fl + nx * th; TR[5] = ny * th; TR[8] = nz * th;
}

/**
 * Release (finishOnReach, or params.release), measured with the reach table's release metrics:
 * 1. a hand on the body lifts off it first: the aim backs REL_LIFT off the surface over REL_LIFT_TIME (eased
 *    straight off the skin, friction held the hand and it slipped free at 4-6 m/s);
 * 2. the layer's commands then ease into the frame below, so that when it succeeds (and the stack fades the
 *    frozen frame out) nothing is left to snap. Driven joints (the tone below is kept) slerp to the pose
 *    below on one minimum-jerk profile whose duration makes each arm's sum of angle × lever (joint centre to
 *    the nearer hand, at rest), plus the trunk's, peak at REL_HAND_SPEED: a bound on the hand speed asked
 *    for. Their tone reaches the tone below by REL_TONE_U of the way (a softer arm caught on the body slides
 *    off slowly), and the arm's leashes shrink to REL_LEASH of the reach's (a lead built up while the body
 *    holds the arm sprang it free at 3.4 m/s, elbow ~460°/s). Done when the arm's commands are within
 *    REL_MET of the frame below, or REL_WAIT after the profile's end.
 * A joint whose tone below is under REL_LIMP of the commanded tone (a limp layer below) keeps its pose and
 * only its tone ramps to the tone below over REL_LETGO: the arm is let go (no drive toward rest).
 */
const REL_LIFT = 0.05, REL_LIFT_TIME = 0.3, REL_MET = 3 * DEG, REL_WAIT = 1, REL_TONE_U = 0.3, REL_LEASH = 0.4;
const REL_HAND_SPEED = 2.2, REL_LETGO = 0.3, REL_MIN = 0.15, REL_LIMP = 0.2;

interface ReleaseState { lever: Float32Array; side: Int8Array; pose: Float32Array; tone: Float32Array; pw: Float32Array; tw: Float32Array; limp: Uint8Array; T: Float64Array }

function createRelease(rig: RigInfo): ReleaseState {
  const n = rig.jointCount, lever = new Float32Array(n), P = rig.partRestPosition;
  for (let j = 0; j < n; j++) {
    const a = rig.def.parts[rig.jointChild[j]!]!.joint!.anchor;
    let best = 1e9;
    for (const hp of [rig.handL, rig.handR]) { const d = Math.hypot(P[3 * hp]! - a[0], P[3 * hp + 1]! - a[1], P[3 * hp + 2]! - a[2]); if (d < best) best = d; }
    lever[j] = best;
  }
  const side = new Int8Array(n);
  for (let j = 0; j < n; j++) side[j] = rig.jointRegion[j] === 'arm_l' ? 1 : rig.jointRegion[j] === 'arm_r' ? 2 : rig.jointRegion[j] === 'leg_l' || rig.jointRegion[j] === 'leg_r' ? 3 : 0;
  return { lever, side, pose: new Float32Array(4 * n), tone: new Float32Array(n), pw: new Float32Array(n), tw: new Float32Array(n), limp: new Uint8Array(n), T: new Float64Array(3) };
}

/** Snapshot this update's output (already written) and plan the release; T = [elapsed, duration, active]. */
function beginRelease(R: ReleaseState, out: ControlFrame, below: ControlFrame): void {
  const n = R.tone.length;
  let dur = REL_MIN, path = 0, pathL = 0, pathR = 0;
  for (let j = 0; j < n; j++) {
    const pw = out.poseWeight[j]!, tw = out.toneWeight[j]!;
    R.pw[j] = pw; R.tw[j] = tw; R.tone[j] = out.tone[j]!;
    for (let k = 0; k < 4; k++) R.pose[4 * j + k] = out.pose[4 * j + k]!;
    const limp = tw > 0 && below.tone[j]! < REL_LIMP * out.tone[j]! ? 1 : 0;
    R.limp[j] = limp;
    if (limp) { if (REL_LETGO > dur) dur = REL_LETGO; }
    else if (pw > 0) {
      const d = angleBetween(R.pose, 4 * j, below.pose, 4 * j) * R.lever[j]!;
      if (R.side[j] === 1) pathL += d; else if (R.side[j] === 2) pathR += d; else if (R.side[j] === 0) path += d; // (a lifted hand is not carried by the legs)
    }
  }
  path += pathL > pathR ? pathL : pathR; // each hand moves by its own arm (and the trunk under both)
  const t = 1.875 * path / REL_HAND_SPEED;
  if (t > dur) dur = t;
  R.T[0] = 0; R.T[1] = dur; R.T[2] = 1;
}

/** One release update: eased commands into out; 'succeeded' when the frame below is reached. */
function releaseStep(R: ReleaseState, out: ControlFrame, below: ControlFrame, dt: number): BehaviourStatus {
  R.T[0] = R.T[0]! + dt;
  let u = R.T[0]! / R.T[1]!;
  if (u > 1) u = 1;
  const sm = u * u * u * (10 + u * (-15 + 6 * u));
  // the tone goes first (by REL_TONE_U of the way): a softer arm caught on the body slides off it slowly
  let ut = u / REL_TONE_U;
  if (ut > 1) ut = 1;
  const st = ut * ut * (3 - 2 * ut);
  const n = R.tone.length;
  for (let j = 0; j < n; j++) {
    const pw = R.pw[j]!, tw = R.tw[j]!;
    if (pw > 0) {
      if (R.limp[j]) { for (let k = 0; k < 4; k++) out.pose[4 * j + k] = R.pose[4 * j + k]!; }
      else slerpInto(out.pose, 4 * j, R.pose, 4 * j, below.pose, 4 * j, sm);
      out.poseWeight[j] = pw;
    }
    if (tw > 0) {
      const t0 = R.tone[j]!;
      out.tone[j] = t0 + (below.tone[j]! - t0) * (R.limp[j] ? sm : st);
      out.toneWeight[j] = tw;
    }
  }
  if (u >= 1) { R.T[2] = 0; return 'succeeded'; }
  return 'running';
}

export const armReach = defineBehaviour({
  id: 'armReach',
  doc: 'Reach a hand (or both) to a world point, a named body site or a point on a body part, along a natural path round the trunk, with trunk assistance, and hold/press it there; release eases the arm back into the layers below. Emits reached / unreachable / assistNeeded / lost / releasing; every reach ends reached, unreachable or assistNeeded.',
  params: {
    target: { default: 'part', options: ['part', 'point'], doc: "'part': a point on the body (`site`, or `part` + offset x,y,z in the part's rest axes: X left, Y up, Z forward, from its centre of mass; projected onto the part's surface); 'point': x,y,z is a world point for the hand centre." },
    site: { default: '', options: ['', ...BODY_SITE_NAMES], doc: "Named body site (target = part), e.g. 'chest_l', 'lower_back', 'thigh_front_r'; overrides part and x,y,z. '' = use part + offset." },
    part: { default: 'spine_upper', options: PART_NAMES, doc: 'Body part for target = part (without site).' },
    x: { default: 0, min: -100, max: 100, unit: 'm', doc: 'Target x (offset or world).' },
    y: { default: 0, min: -100, max: 100, unit: 'm', doc: 'Target y (offset or world).' },
    z: { default: 0.1, min: -100, max: 100, unit: 'm', doc: 'Target z (offset or world).' },
    hand: { default: 'auto', options: ['auto', 'left', 'right', 'both'], doc: 'Which hand reaches.' },
    speed: { default: 1.0, min: 0.1, max: 4, unit: 'm/s', doc: 'Peak hand speed of the minimum-jerk approach.' },
    press: { default: 0.5, min: 0, max: 1, doc: 'Contact press for part targets: the hand aims press × 3 cm inside the surface.' },
    tone: { default: 1.5, min: 0.2, max: TONE_MAX, doc: 'Arm muscle tone while reaching.' },
    swivel: { default: 0, min: -2, max: 2, unit: 'rad', doc: 'Elbow swivel bias (positive = elbow up/out).' },
    clavicle: { default: 0.5, min: 0, max: 1, doc: 'Clavicle (shoulder girdle) contribution.' },
    comfort: { default: 1, min: 0, max: 3, doc: 'Posture economy: the arm solution is pulled toward the hanging arm (shoulder girdle not shrugged, upper arm low and close, the elbow down), so the reach is done by the elbow and the humeral rotation and the girdle moves only when the target is out of reach otherwise. 0 = off (any solution that reaches).' },
    trunk: { default: 1, min: 0, max: 1.5, doc: 'Trunk assistance (spine flexion / rotation / lateral bend toward far targets); 0 = arm only.' },
    legs: { default: false, doc: "Let the legs cooperate even when they bear weight (standing): the leg posture that brings a leg target within reach is applied (with legWeight) instead of only reported by 'assistNeeded'." },
    cooperate: { default: true, doc: "Leg cooperation for targets on the knee, shin, foot or inner thigh: an unloaded leg (its foot not supporting, or the body not on its feet) is drawn toward the hand (hip flexion / abduction / rotation, knee flexion, the toes pointed for the foot), before the arm moves. A loaded leg moves only with 'legs'; otherwise 'assistNeeded' reports the posture. (The target arm presenting itself and the trunk assistance are always on; see 'trunk'.)" },
    legWeight: { default: 1, min: 0, max: 1, doc: 'Pose weight of the leg targets written by leg cooperation (below 1 a balance layer underneath keeps a share of the legs).' },
    approach: { default: 0.1, min: 0, max: 0.4, unit: 'm', doc: 'Final approach distance along the surface normal (part targets).' },
    contact: { default: 'site', options: ['site', 'palm', 'fingers'], doc: "Part of the hand that touches a part target: 'palm' (palm centre), 'fingers' (finger pads, the distal end of the hand), or 'site' (the site's own choice, palm by default)." },
    correction: { default: 2, min: 0, max: 10, unit: '1/s', doc: 'Closed-loop sag correction gain (0 = open loop).' },
    tolerance: { default: 0.04, min: 0.005, max: 0.2, unit: 'm', doc: "Hand-to-target distance counted as 'reached' (about one hand radius)." },
    finishOnReach: { default: false, doc: 'On reaching, release (see release) and then succeed, instead of holding.' },
    stack: { default: false, doc: "hand 'both': one hand on the wound (the one 'auto' would send) and the other palm on the back of it, pressing through it (two hands stacked on a heavy bleed); when the top hand cannot get there it goes beside the first one (side by side)." },
    releaseHand: { default: 'none', options: ['none', 'left', 'right'], doc: 'Live: let one hand go while the other keeps holding. The released hand backs off the surface (from under a stacked hand: slides out to its own side), then eases into the layers below; a stacked hand left alone comes down onto the wound. Emits releasing {hand}.' },
    release: { default: false, doc: 'Live: let the arm go. Its commands ease into the layers below (hand ≤ ~2.5 m/s; over limp the tone just ramps out, no drive toward rest), then the behaviour succeeds. Emits releasing.' },
    maxJointSpeed: { default: 450, min: 50, max: 2000, unit: 'deg/s', doc: 'Cap on the commanded rotation speed of each arm joint (guards against IK branch flips).' },
  },
  create(params, rig: RigInfo) {
    const cache = rigCache(rig);
    const keepOut = keepOutOf(rig);
    const UJ = upperJoints(rig);
    const chestPart = armChain(rig, 'left').chest;
    const cl = armChain(rig, 'left'), cr = armChain(rig, 'right');
    const armLen = [cl.upperLength + cl.reachLength, cr.upperLength + cr.reachLength];
    const JOINTS = Int32Array.of(cl.clavicle, cl.shoulder, cl.elbow, cl.wrist, cr.clavicle, cr.shoulder, cr.elbow, cr.wrist);
    const lumbarChild = UJ.lumbar >= 0 ? rig.jointChild[UJ.lumbar]! : -1;
    const thoracicChild = UJ.thoracic >= 0 ? rig.jointChild[UJ.thoracic]! : -1;
    // trunk pivots (rest space): each spine joint's anchor. On a split spine (rig/variants.ts) the pair under a leader bends
    // as two equal halves, which turns the bodies above like a single joint at the MIDPOINT of the two anchors (exact to
    // first order in the angle), not at the leader's anchor: the pivot is moved there, or the shoulder travels ~27 % (thoracic
    // only) less than planned and the reach falls short. With both pivots the bend about the lumbar point is shared with
    // the thoracic one; gain2 (1.15 on a two-joint spine) keeps the shoulder travel per planned radian of the two leader joints.
    const pivotAt = Float64Array.from(cache.anchor);
    let gain2 = 1.15;
    {
      const mid = (j: number): void => {
        const f = j >= 0 ? cache.splitFollower[j]! : -1;
        if (f >= 0) for (let i = 0; i < 3; i++) pivotAt[3 * j + i] = 0.5 * (cache.anchor[3 * j + i]! + cache.anchor[3 * f + i]!);
      };
      mid(UJ.lumbar); mid(UJ.thoracic);
      if (UJ.lumbar >= 0 && UJ.thoracic >= 0 && (pivotAt[3 * UJ.lumbar + 1] !== cache.anchor[3 * UJ.lumbar + 1] || pivotAt[3 * UJ.thoracic + 1] !== cache.anchor[3 * UJ.thoracic + 1])) {
        const ys = cache.anchor[3 * cl.shoulder + 1]!;
        const lever = (a: Float64Array): number => (0.55 * (ys - a[3 * UJ.lumbar + 1]!) + 0.45 * (ys - a[3 * UJ.thoracic + 1]!)) / (ys - a[3 * UJ.lumbar + 1]!);
        gain2 = 1.15 * lever(cache.anchor) / lever(pivotAt);
      }
    }
    const hipJ = [rig.jointIndex('hip_l'), rig.jointIndex('hip_r')];
    const kneeJ = [rig.jointIndex('knee_l'), rig.jointIndex('knee_r')];
    const ankleJ = [rig.jointIndex('ankle_l'), rig.jointIndex('ankle_r')];
    // target leg (hip, knee, ankle) in chest rest space at planning: the path keeps clear of it
    const LP = new Float64Array(9);
    const inSubtree = (p: number, root: number): boolean => {
      for (let q = p; q >= 0; q = rig.partParent[q]!) if (q === root) return true;
      return false;
    };
    // event payloads: per instance, reused (the stack stores data by reference until the next update)
    const evReached: { hand: string; distance: number }[] = [{ hand: 'left', distance: 0 }, { hand: 'right', distance: 0 }];
    const REL = createRelease(rig);
    let releaseSent = false;
    const evUnreach: { hand: string; residual: number; outOfReach: boolean }[] = [{ hand: 'left', residual: 0, outOfReach: false }, { hand: 'right', residual: 0, outOfReach: false }];
    const evLost: { hand: string; distance: number }[] = [{ hand: 'left', distance: 0 }, { hand: 'right', distance: 0 }];
    const evAssist = { hand: 'left', residual: 0, leg: 'left', hipFlexion: 0, kneeFlexion: 0 };
    const res = createArmIKResult();
    const prevPose = new Float32Array(rig.jointCount * 4);
    const prevInit = new Uint8Array(2);
    const scratch = new Float32Array(rig.jointCount * 4);
    const ikOpts: ArmIKOptions = { swivel: 0, clavicle: 0.5, searchSwivel: true, palmNormal: null, fingers: null, palmOffset: 0, clampToLimits: true };
    const W = new Float64Array(48); // scratch
    // views made once: subarray() allocates a new object per call
    const W_3_6 = W.subarray(3, 6);
    const W_8_11 = W.subarray(8, 11);
    const W_11_14 = W.subarray(11, 14);
    const W_14_17 = W.subarray(14, 17);
    const W_17_20 = W.subarray(17, 20);
    const W_20_23 = W.subarray(20, 23);
    const W_27_30 = W.subarray(27, 30);
    const W_4_7 = W.subarray(4, 7);
    const W_30_33 = W.subarray(30, 33);
    const W_33_36 = W.subarray(33, 36);
    const W_36_39 = W.subarray(36, 39);
    const N = new Float64Array(3); // surface normal (world)
    const NR = new Float64Array(3); // surface normal (chest rest)
    const SP = new Float64Array(3); // projected surface point (part rest axes, from its COM)
    const SN = new Float64Array(3); // its normal (part rest axes)
    const CW = new Float64Array(3); // contact centre (world): hand centre target before the press
    const SD4 = new Float64Array(4);
    const surfaceRest = new Float64Array(3);
    const offset = new Float64Array(3);
    const negN = new Float64Array(3);
    const QR = new Float32Array(4);
    const QM = new Float64Array(12); // measured joint rotation: parent A (0), child A (4), D (8)
    /** Largest commanded-vs-measured joint rotation (rad) the command may lead by: beyond it a
     *  PD motor can take the long way round through the joint limits and stick there. */
    const LEASH = 35 * DEG;
    /** The elbow's lead is shorter: a hinge held back (caught on the way, or a relaxed arm far from the
     *  command) and then released whips at the elbow first (730 deg/s measured with 35 deg, ~505 with 20). */
    const LEASH_EL = 20 * DEG;
    // per hand (0 left, 1 right)
    const active = new Uint8Array(2);
    const path = new Float64Array(2 * 15); // up to 5 points per hand (chest rest space)
    const pathCount = new Int32Array(2);
    const corr = new Float64Array(6); // correction offset (chest rest)
    const reached = new Uint8Array(2);
    const unreachableSent = new Uint8Array(2);
    const nearTime = new Float64Array(2);
    const badTime = new Float64Array(2);
    const bestDist = new Float64Array(2); // closest the hand has come since its clock last restarted
    const offTime = new Float64Array(2), offBest = new Float64Array(2), arriveT = Float64Array.of(-1, -1); // the no-silent-miss clock and its best distance
    // path clock lag: per hand, the command-to-hand gap of the last step and the time the hand has sat still far behind it
    const LAG = new Float64Array(4), PH = new Float64Array(6);
    const lastDist = Float64Array.of(1e9, 1e9); // the hand's distance from its contact point at the last step
    const slideRel = new Float64Array(2), sliding = new Uint8Array(2); // press relief while the hand slides over to its point (SLIDE_D)
    const headRoute = new Uint8Array(2); // the hand's path is routed round the head (up its own side)
    const lateral = new Float64Array(2); // 'both': side-by-side shift along the surface (m)
    // stack: per hand the stack level (0 on the wound, 1 on the back of the other hand; eased) and its target; the top hand
    // (-1 none); the top hand fell back to side by side; set up for the current target
    const lay = new Float64Array(2), layT = new Float64Array(2);
    let stackTop = -1, stackBack = false, stackSet = false;
    const keepPlan = new Uint8Array(2); // re-plan without the approach waypoint (a hand already held where it is)
    // releaseHand: time since the hand's release began (0 = not released), done (faded out), its back-off direction (chest rest)
    const dropT = new Float64Array(2), dropped = new Uint8Array(2), DD = new Float64Array(6);
    // its wait (DROP_EASE from under a stacked hand, else 0) and back-off time; the press relief of a hand (m, this update)
    const dropWait = new Float64Array(2), dropMove = new Float64Array(2), PL = new Float64Array(2), PLH = new Float64Array(2);
    const evReleasing: { hand: string }[] = [{ hand: 'left' }, { hand: 'right' }];
    const handPart = Int32Array.of(rig.handL, rig.handR);
    // releaseHand from under a stacked hand: the slide out is the hand's own length (DROP_SLIDE_TIME doc)
    const handShape = rig.def.parts[rig.handL]!.shape;
    const dropSlide = handShape.kind === 'capsule' ? 2 * (handShape.halfHeight + handShape.radius) : 0.19;
    // a moved approach point (straight way in, leg detour): its offset from the contact centre (chest rest), split into the
    // part along the site normal (AON, it turns with the surface) and the rest (AO); AOS 0 = the usual point, approach out
    // along the live normal (frozen whole, the point lagged a hand or foot that turned under it: the reach table lost 7 rows)
    const AO = new Float64Array(6), AON = new Float64Array(2), AOS = new Uint8Array(2);
    const BO = new Float64Array(3); // the bottom hand's offset from its place (chest rest), smoothed
    // trunk rotation vector (parent rest axes), tracked: 3 × (value, velocity, target)
    const TR = new Float64Array(9);
    // leg cooperation: hip flexion, abduction, rotation, knee flexion, ankle dorsiflexion, tracked (value, velocity, target)
    const LG = new Float64Array(15);
    /** Ankle plantarflexion for a target on the top of the foot: the toes point, so the foot's top
     *  runs on from the shin instead of making a corner with it that traps the hand. */
    const FOOT_POINT = -40 * DEG;
    const A3 = new Float64Array(3);
    let footTarget = false;
    const LQ = new Float64Array(4 * 15 + 12); // knee quaternions of the search grid, scratch
    const LS = new Float32Array(rig.jointCount * 4);
    const H3 = new Float64Array(3), K1 = new Float64Array(1);
    let legHeld = false; // the cooperating leg stopped where it was when the hand arrived
    let legsOn = false; // leg targets applied (cooperation allowed and useful)
    let legsPlanned = false; // leg cooperation decided for the current target
    let declined = false; // a low leg target while that leg bears weight: assistNeeded, no reach
    let slips = 0;
    let deadline = REACH_DEADLINE;
    const gotThere = new Uint8Array(2);
    const STEPT = new Float64Array(1); // time spent stepping since the target started (extends the deadline)
    let trunkFront = false; // plan: the target is on the front of the trunk of a body on its feet
    let upright = true; // the body is on its feet (posture sensor: upright / crouched), set each update
    const CPR = Float64Array.of(1, 1); // comfort scale on arrival (gives way while the palm is held off the surface)
    const lastGap = new Float64Array(2); // the palm's gap to the target part's surface at the last step (arrived part targets)
    const CD = new Float64Array(2); // distance at the start of a caught window
    const SLIP = new Float64Array(2), slipPlan = new Uint8Array(2);
    let replans = 0; // re-plans from where a blocked hand actually is (per target, up to MAX_REPLANS)
    let autoPrefer = -1; // 'auto': the hand switched to after the first one failed (-1 none yet)
    const hipAng = { flexion: 0, abduction: 0, rotation: 0 };
    const kneeAng = { flexion: 0 };
    // scalars: 0 planTime, 1 duration
    // 2 time the target arm started to come forward
    // 3 restart cost scratch, 4 stability gain (1 = free, 0 = the balance margin is used up)
    // 5 lean ramp: the path progress the trunk has reached (kept over a re-plan)
    // 6 time the current target started (the no-silent-miss deadline)
    const SC = Float64Array.of(0, 0, 0, 0, 1, 0, 0);
    /** rateLimitJoint step (rad per update). */
    const RL = new Float64Array(1);
    /** Release lift: RT[0] seconds into the lift-off (0 = not lifting), RT[1] the lift (m) the goal aim backs off the surface. */
    const RT = new Float64Array(2);
    const VT = 100 * DEG, AT = 1200 * DEG, VL = 90 * DEG, AL = 900 * DEG;
    // the other arm, when it is the target, is brought forward to meet the reaching hand
    // (as people do): shoulder flexion, adduction, internal rotation, elbow flexion (rad)
    // (as people do): the upper arm stays against the ribs, turned in, the elbow bent past 90 degrees, so the forearm
    // lies across the belly and the wound comes to the other hand (shoulder flexion, abduction, internal rotation,
    // elbow flexion, rad). (Held further out, 30 degrees of flexion and 50 of rotation, the forearm sat out to the
    // side and the reaching hand, arriving from below, pushed it away.) Re-solved for the shoulder joints 0.38 m apart:
    // 15/0/80/95 (solved on 0.46 m shoulders) put the presented hand 2.5 cm further across and 1.7 cm lower (FK; 3-6 cm
    // in the runs), up against the reaching arm's own shoulder, and the hand on it slipped off every ~2 s (21-part
    // hand holds 3/10 and 7/10); 15/5/80/100 rests the forearm on the belly as before (30.6 vs 30.0 mm into it) with the
    // hand 1.6 cm from where it was (scripts/dev/present-solve.ts).
    const PRESENT_LOW = Float64Array.of(15 * DEG, 5 * DEG, 80 * DEG, 100 * DEG);
    // for the shoulder, upper arm and elbow the arm comes higher, across and the elbow forward,
    // opening those faces to the other hand (solved offline: all three then reachable with the
    // palm square on, inside the limits). Re-solved for the shoulder joints 0.38 m apart (scripts/dev/present-solve.ts:
    // FK clearance to the trunk; the candidates then run on the real-physics reach table of the arm sites, both bodies): 60/-20/40/100, solved on 0.46 m
    // shoulders with the upper arm resting on the chest (0.2 mm in), drove it 21 mm into the chest here and the other
    // hand missed the elbow (arm sites 44/50); 75/-10/50/100 lies on the chest as before (2 mm in) and reaches 50/50, also
    // at 20 velocity iterations (full reach table 220/220; -8 left the right shoulder lying on the side and standing balanced).
    const PRESENT_HIGH = Float64Array.of(75 * DEG, -10 * DEG, 50 * DEG, 100 * DEG);
    // for the upper arm the arm comes out to the side and a little forward with the elbow half bent:
    // the front-outer face opens to the other hand and the forearm points forward, out of the way
    // (held across the chest, as for the shoulder, the forearm and hand caught the reaching hand
    // under them when standing on the feet)
    // a point on the upper arm: the arm comes forward and in across the front, half bent and turned in a little, so
    // the front of the upper arm faces the other hand and the forearm stays below it. (Out to the side, 30/30/0/60,
    // the hand got there in 2.5 s or not at all; with the elbow bent past 90 the forearm lay in front of a wound on
    // the lower front of the upper arm: 0/40 holds.) Adduction -15 (was -20 on 0.46 m shoulders, where it pressed the upper arm
    // 33 mm into the chest box; -20 here is 45 mm in and the self-arm hold on upperarm_l never reached): -15 is 32 mm, as before.
    const PRESENT_UPPER = Float64Array.of(30 * DEG, -15 * DEG, 30 * DEG, 60 * DEG);
    // named arm sites keep the presentations their points were solved offline for (palm square on within 2 cm):
    // forward and turned in less, and for the upper-arm site out to the side and half bent
    // (site-low abduction 5, was 0 on 0.46 m shoulders: the arm sites' mean reach time 2.38 -> 2.09 s here, none lost)
    const PRESENT_SITE_LOW = Float64Array.of(30 * DEG, 5 * DEG, 50 * DEG, 90 * DEG);
    const PRESENT_SITE_UPPER = Float64Array.of(30 * DEG, 30 * DEG, 0, 60 * DEG);
    let PRESENT = PRESENT_LOW;
    // forearm rest frame: height of the elbow above the forearm's centre (m)
    const faL = rig.partIndex('forearm_l');
    const elbowEnd = faL >= 0 && cl.elbow >= 0 ? cache.anchor[3 * cl.elbow + 1]! - rig.partRestPosition[3 * faL + 1]! : 0.12;
    const PV = new Float64Array(3);
    // the other arm comes in this fast (s); the reaching hand plans once it is 60 % there. The upper arm, which the
    // hand clasps from across the chest, waits for more of it (at 0.35 s, reached standing, missed during a step).
    const PRESENT_TIME_LOW = 0.35, PRESENT_TIME_UPPER = 0.6;
    let PRESENT_TIME = PRESENT_TIME_LOW;
    const shJ = [cl.shoulder, cr.shoulder], elJ = [cl.elbow, cr.elbow], clJ = [cl.clavicle, cr.clavicle];
    /** Comfortable reach (m, rest): shoulder joint to the hand's contact centre with the elbow nearly straight. */
    const ARM_REACH = (() => {
      const a = cache.anchor, s3 = 3 * cl.shoulder, e3 = 3 * cl.elbow, w3 = 3 * cl.wrist;
      return 0.9 * (Math.hypot(a[e3]! - a[s3]!, a[e3 + 1]! - a[s3 + 1]!, a[e3 + 2]! - a[s3 + 2]!) + Math.hypot(a[w3]! - a[e3]!, a[w3 + 1]! - a[e3 + 1]!, a[w3 + 2]! - a[e3 + 2]!)) + 0.06;
    })();
    /** Leash per joint (rad): the elbow's is shorter (LEASH_EL). A table, not a branch on the joint. */
    const leashLim = new Float64Array(rig.jointCount).fill(LEASH);
    for (const e of elJ) if (e >= 0) leashLim[e] = LEASH_EL;
    let innerThigh = false;
    let part = -1;
    let armSite = false; // the target is a named site on the other arm
    let ownArm = 0; // +1 when the target part is on the left arm, -1 right
    let pivots = 0; // 0 none, 1 thoracic only, 2 lumbar + thoracic
    let pivotParent = -1;
    let targetLeg = -1; // 0 left, 1 right, -1 none
    let kneeBelow = false; // target below the knee (knee flexion helps)
    let assistSent = false;
    let needPlan = true;
    let finished = false;
    // behind the back (BACK_MID): the target as given (part, offset), and whether the reach goes to it or, out of a
    // person's reach, to the nearest point toward it (part / offset then hold that point); backTarget: on the back at all
    let partGiven = -1;
    const offsetGiven = new Float64Array(3);
    let backTarget = false, outOfReach = false, outOfReachSent = false;
    /** Out of reach: the distance (m, rest) from the given point to the one the hand goes to. Rest-model scratch BR. */
    const OOR = new Float64Array(1), BR = new Float64Array(9);
    const NAPE = Float64Array.of(0, 0, -1); // the back of the neck (neck_back)
    const neckPart = rig.partIndex('neck');
    const isTrunk = new Uint8Array(rig.partCount);
    for (let p = 0; p < rig.partCount; p++) if (rig.partRegion[p] === 'spine' || rig.partRegion[p] === 'pelvis') isTrunk[p] = 1;
    const ySh = cache.anchor[3 * cl.shoulder + 1]!;
    const backD = UJ.lumbar >= 0 ? ySh - cache.anchor[3 * UJ.lumbar + 1]! : 0.386;
    const backHalfX = rigMeasures(rig).trunkHalfX;

    let lastKey = '';
    // numerical arm solver per hand (ik/armSolver.ts) and its configurations (box parameters):
    // current command, goal (final configuration), start (measured at planning), reference, scratch
    const solvers = [new ArmSolver(rig, 'left'), new ArmSolver(rig, 'right')];
    const padOffset = Float64Array.of(fingerPadOffset(rig, 'left'), fingerPadOffset(rig, 'right'));
    // comfort: the hanging arm in solver parameters (the identity pose), and the pull toward it (m per rad) on the
    // clavicle (all three) and the shoulder swing (not the humeral rotation, the elbow or the wrist)
    const QREST = new Float64Array(2 * ARM_DOFS);
    {
      const idp = new Float32Array(rig.jointCount * 4);
      for (let j = 0; j < rig.jointCount; j++) idp[4 * j + 3] = 1;
      solvers[0]!.readPose(idp, QREST.subarray(0, ARM_DOFS));
      solvers[1]!.readPose(idp, QREST.subarray(ARM_DOFS));
    }
    // behind the back: the shoulder's swing parameter that extension drives (box parameter 4, ik/armSolver.ts; it grows
    // with extension on the left arm and falls on the right), its bound, and its value at BACK_EXT of pure extension
    const SH_EXT = 4;
    const extBound = new Float64Array(2), extCap = new Float64Array(2);
    {
      const idp = new Float32Array(rig.jointCount * 4), q = new Float64Array(ARM_DOFS), ext = Float64Array.of(-BACK_EXT, 0, 0);
      for (let h = 0; h < 2; h++) {
        for (let j = 0; j < rig.jointCount; j++) { idp[4 * j] = 0; idp[4 * j + 1] = 0; idp[4 * j + 2] = 0; idp[4 * j + 3] = 1; }
        const sv = solvers[h]!;
        writeJointDofs(rig, idp, shJ[h]!, ext, false);
        sv.readPose(idp, q);
        extCap[h] = q[SH_EXT]!;
        extBound[h] = extCap[h]! > QREST[h * ARM_DOFS + SH_EXT]! ? sv.hi[SH_EXT]! : sv.lo[SH_EXT]!;
      }
    }
    // (clavicle parameter 0 is its elevation, 1 and 2 bring the shoulder forward: a reach across the body protracts
    // the girdle, it does not shrug it)
    const WCOMF = Float64Array.of(COMF_CLAV, COMF_PROTRACT, COMF_PROTRACT, COMF_SHOULDER, COMF_SHOULDER, 0, 0, 0, 0, 0);
    const RMIX = new Float64Array(ARM_DOFS), WMIX = new Float64Array(ARM_DOFS);
    /** Comfort scale per hand, chosen with the goal (1, or COMF_FAR when the comfortable goal misses). */
    const CFH = Float64Array.of(1, 1);
    /** The same for the girdle's elevation (stays 1 for a hand on the other arm, which only frees the shoulder). */
    const CEL = Float64Array.of(1, 1);
    /** (in every solve: with it in planning only, the per-step solves drifted back to the raised elbow, chest 72 deg) sv.solve with the comfort pull added to the reference pull: Σ wₖ²(q−r)² + cₖ²(q−rest)² = (wₖ²+cₖ²)(q−mix)² + const. */
    const solveC = (sv: ArmSolver, h: number, q: Float64Array, ref: Float64Array, w: Float64Array, it: number): void => {
      const cf = params.comfort * CPR[h]!, o = h * ARM_DOFS;
      for (let k = 0; k < ARM_DOFS; k++) {
        // (the girdle's elevation only against a shrug: parameter 0 above its hanging value is a depression, which a
        // low target uses; held at the hang, the knee standing on bodyBalanceB came 2.3 cm short)
        const c = k === 0 && q[0]! > QREST[o]! ? 0 : WCOMF[k]! * cf * (k === 0 ? CEL[h]! : CFH[h]!);
        const a = w[k]! * w[k]!, b = c * c, t = a + b;
        RMIX[k] = t > 0 ? (a * ref[k]! + b * QREST[o + k]!) / t : ref[k]!;
        WMIX[k] = Math.sqrt(t);
      }
      sv.solve(q, RMIX, WMIX, it);
    };
    const QBUF = new Float64Array(2 * 5 * ARM_DOFS);
    const qv = (h: number, k: number): Float64Array => QBUF.subarray((5 * h + k) * ARM_DOFS, (5 * h + k + 1) * ARM_DOFS);
    const qCur = [qv(0, 0), qv(1, 0)], qGoal = [qv(0, 1), qv(1, 1)], qStart = [qv(0, 2), qv(1, 2)], qRef = [qv(0, 3), qv(1, 3)], qTmp = [qv(0, 4), qv(1, 4)];
    const QB = new Float64Array(ARM_DOFS);
    /** Continuation: the restart seed's reference; the accepted step's position error and penetration. */
    const QB2 = new Float64Array(ARM_DOFS), CE = new Float64Array(2);
    const goalInit = new Uint8Array(2);
    /** Reference pull (m per rad): seeds (barely), the goal's continuity, tracking the joint-space interpolation. */
    const WSEED = new Float64Array(ARM_DOFS).fill(0.002);
    const WGOAL = new Float64Array(ARM_DOFS).fill(0.004);
    // the wrist is damped as in tracking: the goal pose of the wrist is weakly determined (palm
    // normal vs hand position) and with goal damping it wandered several degrees per frame, so
    // mirrored reaches split on micrometre differences
    for (let k = 7; k < ARM_DOFS; k++) WGOAL[k] = 0.02;
    const WTRACK = new Float64Array(ARM_DOFS).fill(0.02);
    const WCONT = new Float64Array(ARM_DOFS).fill(0.01);
    // path keyframes: up to 6 configurations per hand, at arc-length fractions KU
    const KF = new Float64Array(2 * 6 * ARM_DOFS);
    const KU = new Float64Array(2 * 6);
    const kfCount = new Int32Array(2);
    const measPose = new Float32Array(rig.jointCount * 4);
    let fingerContact = false;
    let armParent = -1; // a target on an arm: the part it hangs from (contactRest's clearance)
    const SDP = new Float64Array(4);
    const drifting = new Uint8Array(2), DG0 = new Float64Array(2); // a held hand drifting off its point (HOLD_DRIFT); its command gap then
    const emBest = new Float64Array(2); // ... the nearest it has been since the plan (one that stopped short is not drifting)
    const stuck = new Uint8Array(2), stuckT = new Float64Array(2); // ... and the arm not following the pull back; for how long
    const blocked = new Uint8Array(2), HRS = new Float64Array(6); // a hand reported unreachable, stopped by the body; its last place (chest rest)
    const BKS = new Float64Array(4); // per hand: best distance while it may be blocked, time without progress
    /** Spine joints between the chest and the target part (trunk assistance). */
    const setPivots = (): void => {
      if (part >= 0 && thoracicChild >= 0 && inSubtree(part, thoracicChild)) { pivots = 0; pivotParent = -1; }
      else if (part >= 0 && lumbarChild >= 0 && inSubtree(part, lumbarChild)) { pivots = UJ.thoracic >= 0 ? 1 : 0; pivotParent = UJ.thoracic >= 0 ? rig.partParent[thoracicChild]! : lumbarChild; }
      else { pivots = UJ.lumbar >= 0 && UJ.thoracic >= 0 ? 2 : 0; pivotParent = UJ.lumbar >= 0 ? rig.partParent[lumbarChild]! : -1; }
    };
    /** Highest contact-centre height (rest) on the back that hand h reaches from below at rest-model x (BACK_MID). */
    const backLimit = (h: number, x: number): number => {
      let xs = (h === 0 ? x : -x) / backHalfX;
      xs = xs > 1 ? 1 : xs < -1 ? -1 : xs;
      return ySh - backD * (BACK_MID - (xs > 0 ? BACK_OWN * xs : BACK_FAR * xs));
    };
    /** Rest-model surface point of part p at offset `off` into BR[o..o+2]; its outward normal (rest) is left in SN. */
    const restSurface = (p: number, off: ArrayLike<number>, o: number): void => {
      projectToSurface(rig, p, off, SP, SN);
      const P = rig.partRestPosition;
      BR[o] = P[3 * p]! + SP[0]!; BR[o + 1] = P[3 * p + 1]! + SP[1]!; BR[o + 2] = P[3 * p + 2]! + SP[2]!;
    };
    /**
     * Behind the back (BACK_MID): from the given target (partGiven, offsetGiven) set the one the hand goes to (part,
     * offset). On the back above what the reaching hand gets to from below, the nearest point toward it that a person
     * reaches: straight down the back to the limit, or over the shoulder onto the nape when that is nearer (outOfReach,
     * the distance in OOR[0]). `pick` ('auto', at planning): the hand that gets closer reaches (a target out of the first
     * hand's reach that the other hand gets to, or gets nearer).
     */
    const applyReach = (pick: boolean): void => {
      const was = part;
      part = partGiven; offset[0] = offsetGiven[0]!; offset[1] = offsetGiven[1]!; offset[2] = offsetGiven[2]!;
      backTarget = false; outOfReach = false; OOR[0] = 0;
      let h0 = active[0] ? 0 : active[1] ? 1 : -1;
      if (part >= 0 && ownArm === 0 && isTrunk[part] && h0 >= 0) {
        restSurface(part, offset, 0);
        if (SN[2]! < BACK_FACING) {
          backTarget = true;
          const x = BR[0]!, y = BR[1]!;
          if (pick && params.hand === 'auto' && autoPrefer < 0 && !(active[0] && active[1])) {
            const o = 1 - h0;
            if (y - backLimit(o, x) < y - backLimit(h0, x) - 1e-9 && y > backLimit(h0, x)) { active[h0] = 0; active[o] = 1; h0 = o; }
          }
          const lim = backLimit(h0, x);
          if (y > lim) {
            outOfReach = true;
            // up the back from below as far as the hand goes: the trunk body holding that height (rest)
            let best = -1;
            for (let p = 0; p < rig.partCount; p++) {
              if (!isTrunk[p]) continue;
              const s = rig.def.parts[p]!.shape;
              if (s.kind !== 'box' || Math.abs(rig.partRestPosition[3 * p + 1]! - lim) > s.halfExtents[1]) continue;
              best = p; break;
            }
            let dB = Infinity;
            if (best >= 0) {
              const P = rig.partRestPosition, s = rig.def.parts[best]!.shape as { halfExtents: readonly number[] };
              BR[6] = x - P[3 * best]!; BR[7] = lim - P[3 * best + 1]!; BR[8] = -s.halfExtents[2]!;
              dB = y - lim;
            }
            // over the shoulder: the nape
            let dN = Infinity;
            if (neckPart >= 0) {
              restSurface(neckPart, NAPE, 3);
              dN = Math.sqrt((BR[3]! - x) ** 2 + (BR[4]! - y) ** 2 + (BR[5]! - BR[2]!) ** 2);
            }
            if (dN < dB) { part = neckPart; offset[0] = NAPE[0]!; offset[1] = NAPE[1]!; offset[2] = NAPE[2]!; OOR[0] = dN; }
            else if (best >= 0) { part = best; offset[0] = BR[6]!; offset[1] = BR[7]!; offset[2] = BR[8]!; OOR[0] = dB; }
            else outOfReach = false;
          }
        }
      }
      if (part !== was) setPivots();
    };
    const resolveParams = (): void => {
      // only a change of WHAT is reached (target kind, site, part, hand, approach) replans; moving
      // the point / offset just moves the live end of the current path (graceful moving targets)
      const key = params.target + '|' + params.site + '|' + params.part + '|' + params.hand + '|' + params.approach + '|' + params.stack;
      if (key !== lastKey) {
        lastKey = key; SC[6] = -1; needPlan = true; legsPlanned = false; autoPrefer = -1; replans = 0; slips = 0; declined = false; SC[5] = 0; outOfReachSent = false;
        stackSet = false; stackBack = false; stackTop = -1; keepPlan[0] = 0; keepPlan[1] = 0; lay[0] = 0; lay[1] = 0; layT[0] = 0; layT[1] = 0; BO.fill(0);
      }
      const site = params.target === 'part' && params.site !== '' ? siteFor(rig, params.site) : undefined;
      if (params.target === 'part' && params.site !== '' && !site) throw new RangeError(`armReach: unknown site '${params.site}'`);
      const partName = site ? site.part : params.part;
      part = params.target === 'part' ? rig.partIndex(partName) : -1;
      if (params.target === 'part' && part < 0) throw new RangeError(`armReach: unknown part '${partName}'`);
      const region = part >= 0 ? rig.partRegion[part]! : null;
      ownArm = region === 'arm_l' ? 1 : region === 'arm_r' ? -1 : 0;
      armSite = ownArm !== 0 && !!site;
      armParent = ownArm !== 0 ? rig.partParent[part]! : -1;
      deadline = partName.startsWith('shin') || partName.startsWith('foot') ? REACH_DEADLINE_LOW : REACH_DEADLINE;
      // (a point on the upper arm given as part + offset is presented as the upper-arm site: held low with the forearm
      // across the belly, the upper arm turned in, a wound on its front faced the chest behind the forearm: 0 of 40
      // standing wound reaches got there)
      // a point on the forearm near the elbow (its outer half toward the elbow, given as part + offset) is presented
      // as the elbow site: elbow up and forward (held low, the forearm across the belly lay between it and the hand)
      PRESENT = site ? (params.site.startsWith('upperarm') ? PRESENT_SITE_UPPER : params.site.startsWith('shoulder') || params.site.startsWith('elbow') ? PRESENT_HIGH : PRESENT_SITE_LOW)
        : partName.startsWith('upperarm') ? PRESENT_UPPER : partName.startsWith('forearm') && params.y > 0.5 * elbowEnd ? PRESENT_HIGH : PRESENT_LOW;
      PRESENT_TIME = site || PRESENT === PRESENT_UPPER || PRESENT === PRESENT_HIGH ? PRESENT_TIME_UPPER : PRESENT_TIME_LOW;
      if (site) { offset[0] = site.offset[0]; offset[1] = site.offset[1]; offset[2] = site.offset[2]; }
      else { offset[0] = params.x; offset[1] = params.y; offset[2] = params.z; }
      ikOpts.clavicle = params.clavicle;
      setPivots();
      fingerContact = part >= 0 && (params.contact === 'fingers' || (params.contact === 'site' && site?.contact === 'fingers'));
      targetLeg = -1; kneeBelow = false; footTarget = false;
      innerThigh = !!site && params.site.startsWith('thigh_inner');
      for (let s = 0; s < 2; s++) {
        const hj = hipJ[s]!;
        if (part >= 0 && hj >= 0 && inSubtree(part, rig.jointChild[hj]!)) {
          targetLeg = s;
          const kj = kneeJ[s]!;
          kneeBelow = kj >= 0 && inSubtree(part, rig.jointChild[kj]!);
          const aj = ankleJ[s]!;
          footTarget = aj >= 0 && inSubtree(part, rig.jointChild[aj]!);
        }
      }
      partGiven = part; offsetGiven[0] = offset[0]!; offsetGiven[1] = offset[1]!; offsetGiven[2] = offset[2]!;
      // (a new target is judged at its planning, with its hands; a moved point now, with the hands reaching)
      if (!needPlan) applyReach(false); else backTarget = outOfReach = false;
    };
    resolveParams();

    /** Contact centre for hand h (chest rest space) into W[0..2] and world CW; normal (rest) in NR, world N. */
    const contactRest = (ctx: BehaviourContext, h: number): void => {
      const st = ctx.sensors.states;
      if (part >= 0) {
        projectToSurface(rig, part, offset, SP, SN);
        partPointToWorld(rig, st, part, SP, W);
        partRestDirToWorld(rig, st, part, SN, N);
        // hand centre one hand radius off the surface
        CW[0] = W[0]! + HAND_RADIUS * N[0]!; CW[1] = W[1]! + HAND_RADIUS * N[1]!; CW[2] = W[2]! + HAND_RADIUS * N[2]!;
        if (ownArm !== 0 && !fingerContact && armParent >= 0) {
          // a palm on the other arm next to the body it hangs from (the top of the shoulder under the clavicle): the
          // contact centre slides along the arm until the palm clears that body (held against the clavicle the palm
          // sat 0.9-1.03 cm off the upper arm, in contact or not by a hair)
          surfaceDistance(rig, st, armParent, CW, SDP);
          const d = SDP[0]!;
          if (d < HAND_RADIUS && d > -HAND_RADIUS) {
            let tx = CW[0]! - SDP[1]!, ty = CW[1]! - SDP[2]!, tz = CW[2]! - SDP[3]!;
            const tl = Math.sqrt(tx * tx + ty * ty + tz * tz);
            if (tl > 1e-6) {
              tx /= tl; ty /= tl; tz /= tl;
              const tn = tx * N[0]! + ty * N[1]! + tz * N[2]!;
              tx -= tn * N[0]!; ty -= tn * N[1]!; tz -= tn * N[2]!;
              const tt = Math.sqrt(tx * tx + ty * ty + tz * tz);
              if (tt > 0.2) {
                let sh = (HAND_RADIUS - d) / tt;
                sh = sh > CLEAR_MAX ? CLEAR_MAX : sh;
                tx *= sh / tt; ty *= sh / tt; tz *= sh / tt;
                W[0] = W[0]! + tx; W[1] = W[1]! + ty; W[2] = W[2]! + tz;
                CW[0] = CW[0]! + tx; CW[1] = CW[1]! + ty; CW[2] = CW[2]! + tz;
              }
            }
          }
        }
        worldToPartRest(rig, st, chestPart, CW, surfaceRest);
        worldDirToPartRest(rig, st, chestPart, N, NR);
        W[0] = surfaceRest[0]!; W[1] = surfaceRest[1]!; W[2] = surfaceRest[2]!;
        if (lay[h]! > 0) {
          // stacked: one hand thickness further out, on the back of the bottom hand
          const s = lay[h]! * STACK_LIFT, l = lay[h]!;
          W[0] = W[0]! + s * NR[0]! + l * BO[0]!; W[1] = W[1]! + s * NR[1]! + l * BO[1]!; W[2] = W[2]! + s * NR[2]! + l * BO[2]!;
          CW[0] = CW[0]! + s * N[0]!; CW[1] = CW[1]! + s * N[1]!; CW[2] = CW[2]! + s * N[2]!;
        }
        if (dropT[h]! > 0) {
          // releaseHand: backing off (DD, eased in over DROP_LIFT_TIME)
          let v = (dropT[h]! - dropWait[h]!) / dropMove[h]!;
          v = v > 1 ? 1 : v < 0 ? 0 : v;
          const s = v * v * (3 - 2 * v);
          W[0] = W[0]! + s * DD[3 * h]!; W[1] = W[1]! + s * DD[3 * h + 1]!; W[2] = W[2]! + s * DD[3 * h + 2]!;
        }
        if (lateral[h] !== 0) {
          // 'both': shift along the surface (tangent: rest X made perpendicular to the normal)
          const d = NR[0]!;
          let tx = 1 - d * NR[0]!, ty = -d * NR[1]!, tz = -d * NR[2]!;
          const tl = Math.sqrt(tx * tx + ty * ty + tz * tz) || 1;
          tx /= tl; ty /= tl; tz /= tl;
          W[0] = W[0]! + lateral[h]! * tx; W[1] = W[1]! + lateral[h]! * ty; W[2] = W[2]! + lateral[h]! * tz;
        }
      } else {
        CW[0] = params.x; CW[1] = params.y; CW[2] = params.z;
        worldToPartRest(rig, st, chestPart, CW, W);
        NR[0] = 0; NR[1] = 0; NR[2] = 0;
        if (lateral[h] !== 0) W[0] = W[0]! + lateral[h]!;
      }
    };

    /** 'auto' for a body point: the hand on the target's side of the midline, near it the nearer hand (sets active). */
    const nearerHand = (ctx: BehaviourContext): void => {
      contactRest(ctx, 0);
      const x = W[0]!;
      if (x > 0.04) active[0] = 1;
      else if (x < -0.04) active[1] = 1;
      else {
        const st = ctx.sensors.states;
        handContactPoint(rig, 'left', st, 0, W_8_11);
        handContactPoint(rig, 'right', st, 0, W_11_14);
        worldToPartRest(rig, st, chestPart, W_8_11, W_14_17);
        worldToPartRest(rig, st, chestPart, W_11_14, W_17_20);
        const dl = (W[14]! - W[0]!) ** 2 + (W[15]! - W[1]!) ** 2 + (W[16]! - W[2]!) ** 2;
        const dr = (W[17]! - W[0]!) ** 2 + (W[18]! - W[1]!) ** 2 + (W[19]! - W[2]!) ** 2;
        active[dl <= dr ? 0 : 1] = 1;
      }
    };

    const chooseHands = (ctx: BehaviourContext): void => {
      active[0] = 0; active[1] = 0; lateral[0] = 0; lateral[1] = 0;
      const mode = params.hand;
      if (mode === 'left') active[0] = 1;
      else if (mode === 'right') active[1] = 1;
      else if (mode === 'both' && params.stack && part >= 0 && ownArm === 0) {
        // stacked: the bottom hand is the one 'auto' would send, the other lies on it (or, fallen back, beside it)
        active[0] = 1; active[1] = 1;
        if (stackTop < 0) { lateral[0] = 0; lateral[1] = 0; active[0] = 0; active[1] = 0; nearerHand(ctx); stackTop = active[0] ? 1 : 0; active[0] = 1; active[1] = 1; }
        const top = stackTop, bot = 1 - top;
        if (stackBack) { lateral[top] = top === 0 ? STACK_SIDE : -STACK_SIDE; layT[top] = 0; }
        else layT[top] = dropT[bot]! > 0 ? 0 : 1;
        layT[bot] = 0;
        if (!stackSet) { stackSet = true; lay[0] = layT[0]!; lay[1] = layT[1]!; }
      }
      else if (mode === 'both') { active[0] = 1; active[1] = 1; lateral[0] = BOTH_HALF_GAP; lateral[1] = -BOTH_HALF_GAP; }
      else if (autoPrefer >= 0) active[autoPrefer] = 1;
      else {
        if (ownArm !== 0) {
          active[ownArm > 0 ? 1 : 0] = 1;
        } else if (kneeBelow && targetLeg >= 0) {
          // knee, shin, foot: the opposite hand (the leg drawn up across the body meets it; the
          // same-side arm would be trapped outside the folded leg)
          active[targetLeg === 0 ? 1 : 0] = 1;
        } else nearerHand(ctx);
      }
      // a released hand is out of it (still active while it backs off and eases out)
      if (dropped[0]) active[0] = 0;
      if (dropped[1]) active[1] = 0;
    };

    /** The contact centre W is within the arm's reach of the rest shoulder (no trunk bend needed). */
    const withinReach = (h: number): boolean => {
      const a3 = 3 * shJ[h]!, dx = W[0]! - cache.anchor[a3]!, dy = W[1]! - cache.anchor[a3 + 1]!, dz = W[2]! - cache.anchor[a3 + 2]!;
      return dx * dx + dy * dy + dz * dz <= ARM_REACH * ARM_REACH;
    };
    /** Store a moved approach point (offset from the contact centre W, chest rest) for hand h. */
    const setAO = (h: number, x: number, y: number, z: number): void => {
      const an = x * NR[0]! + y * NR[1]! + z * NR[2]!;
      AON[h] = an; AOS[h] = 1;
      AO[3 * h] = x - an * NR[0]!; AO[3 * h + 1] = y - an * NR[1]!; AO[3 * h + 2] = z - an * NR[2]!;
    };
    /** The approach point of hand h into path[o..o+2]: the moved one, or `approach` out along the live normal (further
     *  for a stacked top hand). (No double argument: passed to a call that is not inlined, it is boxed, 16 B a step.) */
    const approachPoint = (o: number, h: number): void => {
      if (AOS[h]) {
        const an = AON[h]!;
        path[o] = W[0]! + AO[3 * h]! + an * NR[0]!; path[o + 1] = W[1]! + AO[3 * h + 1]! + an * NR[1]!; path[o + 2] = W[2]! + AO[3 * h + 2]! + an * NR[2]!;
      } else {
        const d = params.approach + (lay[h]! > 0.5 ? STACK_APPROACH : 0);
        path[o] = W[0]! + d * NR[0]!; path[o + 1] = W[1]! + d * NR[1]!; path[o + 2] = W[2]! + d * NR[2]!; }
    };

    /** Waypoint pushed radially (horizontal, from the torso axis) out of the trunk at height y. */
    const routePoint = (o: number, x: number, y: number, z: number, sideHint: number, margin = ROUTE_M): void => {
      let rx = x, rz = z;
      const l = Math.sqrt(rx * rx + rz * rz);
      if (l < 0.05) { rx = sideHint; rz = 0.3; } else { rx /= l; rz /= l; }
      const k = Math.sqrt(rx * rx + rz * rz);
      rx /= k; rz /= k;
      // just outside the keep-out in that direction (plus ROUTE_M), at most ROUTE_R: a waypoint 30 cm out in front of the
      // belly bowed the hand's path 10 cm off its line
      const m = HAND_RADIUS + 0.015, ex = TORSO_X + m, ez = TORSO_Z + m;
      const ax = Math.abs(rx), az = Math.abs(rz);
      let r = Math.min(ax > 1e-6 ? ex / ax : 1e9, az > 1e-6 ? ez / az : 1e9) + margin;
      // (only on the front of the trunk, on its feet (trunkFront): lying, mirrored reaches on the side parted; to the back,
      // the hand going to the kidney got stuck at the flank)
      if (r > ROUTE_R || !trunkFront) r = ROUTE_R;
      path[o] = rx * r;
      path[o + 1] = y < TORSO_Y0 + 0.05 ? TORSO_Y0 + 0.05 : y > TORSO_Y1 ? TORSO_Y1 : y;
      path[o + 2] = rz * r;
    };

    /** Distance² from (x, y, z) to segment LP[a..a+2] → LP[b..b+2]. */
    const segDist2 = (x: number, y: number, z: number, a: number, b: number): number => {
      const ux = LP[b]! - LP[a]!, uy = LP[b + 1]! - LP[a + 1]!, uz = LP[b + 2]! - LP[a + 2]!;
      const wx = x - LP[a]!, wy = y - LP[a + 1]!, wz = z - LP[a + 2]!;
      const uu = ux * ux + uy * uy + uz * uz;
      let t = uu > 1e-12 ? (wx * ux + wy * uy + wz * uz) / uu : 0;
      t = t < 0 ? 0 : t > 1 ? 1 : t;
      const dx = wx - t * ux, dy = wy - t * uy, dz = wz - t * uz;
      return dx * dx + dy * dy + dz * dz;
    };
    /** True when the segment a → b (chest rest space) passes through the target leg (thigh, shin + hand radius). */
    const legBlocked = (ax: number, ay: number, az: number, bx: number, by: number, bz: number): boolean => {
      const rt = THIGH_R + HAND_RADIUS, rs = SHIN_R + HAND_RADIUS;
      for (let k = 1; k < 16; k++) {
        const t = k / 16;
        const x = ax + (bx - ax) * t, y = ay + (by - ay) * t, z = az + (bz - az) * t;
        if (segDist2(x, y, z, 0, 3) < rt * rt || segDist2(x, y, z, 3, 6) < rs * rs) return true;
      }
      return false;
    };

    /** Plan hand h from its current position. Returns the path length (m). */
    const plan = (ctx: BehaviourContext, h: number): number => {
      const st = ctx.sensors.states;
      const o = 15 * h;
      const sideHint = h === 0 ? 1 : -1;
      handContactPoint(rig, h === 0 ? 'left' : 'right', st, fingerContact ? padOffset[h]! : 0, W_8_11);
      worldToPartRest(rig, st, chestPart, W_8_11, W_20_23);
      path[o] = W[20]!; path[o + 1] = W[21]!; path[o + 2] = W[22]!;
      contactRest(ctx, h);
      let n = 1;
      let detour = false; // the path goes round the head or a leg (its own way in)
      // the straight way in and the near trunk waypoints are for the front of the trunk of a body on its feet (elsewhere,
      // in phase 4, the neck, the lower back and an arm lost holds and reaches with them), one hand to a place: with two
      // hands stacked the near waypoints bring the hands in where the other is or will be (phase 4 chest holds, 10 -> 1)
      trunkFront = stackTop < 0 && upright && part >= 0 && (rig.partRegion[part] === 'spine' || rig.partRegion[part] === 'pelvis') && NR[2]! >= 0;
      headRoute[h] = 0;
      // waypoint off the surface (part targets)
      const hasW1 = part >= 0 && params.approach > 0 && !keepPlan[h];
      const apr = params.approach + (lay[h]! > 0.5 ? STACK_APPROACH : 0);
      const ex = hasW1 ? W[0]! + apr * NR[0]! : W[0]!;
      const ey = hasW1 ? W[1]! + apr * NR[1]! : W[1]!;
      const ez = hasW1 ? W[2]! + apr * NR[2]! : W[2]!;
      const riseFirst = ownArm !== 0 && PRESENT === PRESENT_HIGH;
      if (riseFirst) {
        // the other arm is held high across the front: first rise in front on the own side, above it
        path[o + 3] = 0.5 * path[o]!; path[o + 4] = Math.max(ey, path[o + 1]!) + 0.12; path[o + 5] = Math.max(ez, 0.25);
        n++;
      }
      const bx = path[o + 3 * (n - 1)]!, by = path[o + 3 * (n - 1) + 1]!, bz = path[o + 3 * (n - 1) + 2]!;
      // route round the trunk: up to two radial waypoints (start side, end side)
      if (ey > TORSO_Y1 - 0.05 && segmentBlocked(bx, by, bz, ex, ey, ez)) {
        // head / neck level: up the hand's own side to the target's height (as a hand goes to the
        // back or side of the head), then, for the far side, round the front of the face
        const sx = bx, sy = by, sz = bz;
        detour = true;
        const ax = sideHint * ROUTE_R, az = 0.05;
        // (the path clock waits only for a hand going to the side or the back: on the throat, held back, it came
        // in 2 cm off the front of the neck, out of contact)
        { const on = Math.hypot(offset[0]!, offset[1]!, offset[2]!); headRoute[h] = on > 0 && offset[2]! < 0.7 * on ? 1 : 0; }
        if (segmentBlocked(sx, sy, sz, ax, ey, az)) { routePoint(o + 3 * n, sx, 0.5 * (sy + ey), sz, sideHint); n++; }
        path[o + 3 * n] = ax; path[o + 3 * n + 1] = ey; path[o + 3 * n + 2] = az; n++;
        if (segmentBlocked(ax, ey, az, ex, ey, ez)) { path[o + 3 * n] = 0; path[o + 3 * n + 1] = ey; path[o + 3 * n + 2] = ROUTE_R; n++; }
      } else if (segmentBlocked(bx, by, bz, ex, ey, ez)) {
        const sx = bx, sy = by, sz = bz;
        // the midpoint pushed out just clear of the trunk (further out if its legs still cut a corner)
        for (let mi = 0; mi < 3; mi++) {
          routePoint(o + 3 * n, 0.5 * (sx + ex), 0.5 * (sy + ey), 0.5 * (sz + ez), sideHint, ROUTE_M + 0.05 * mi);
          if (!segmentBlocked(sx, sy, sz, path[o + 3 * n]!, path[o + 3 * n + 1]!, path[o + 3 * n + 2]!)
            && !segmentBlocked(path[o + 3 * n]!, path[o + 3 * n + 1]!, path[o + 3 * n + 2]!, ex, ey, ez)) break;
        }
        // the midpoint direction can still cut a corner: try start-side and end-side points instead
        if (segmentBlocked(sx, sy, sz, path[o + 3 * n]!, path[o + 3 * n + 1]!, path[o + 3 * n + 2]!)
          || segmentBlocked(path[o + 3 * n]!, path[o + 3 * n + 1]!, path[o + 3 * n + 2]!, ex, ey, ez)) {
          routePoint(o + 3 * n, sx, 0.5 * (sy + ey), sz, sideHint);
          n++;
          routePoint(o + 3 * n, ex, 0.5 * (sy + ey), ez, sideHint);
        }
        n++;
      }
      if (targetLeg >= 0 && n < 4) {
        // the target leg (where it is now, after it came up) in chest rest space
        const st2 = ctx.sensors.states, an = cache.anchor;
        const js = [hipJ[targetLeg]!, kneeJ[targetLeg]!, ankleJ[targetLeg]!];
        for (let k = 0; k < 3; k++) {
          const j = js[k]!;
          if (j < 0) continue;
          W[36] = an[3 * j]!; W[37] = an[3 * j + 1]!; W[38] = an[3 * j + 2]!;
          partRestToWorld(rig, st2, rig.jointChild[j]!, W_36_39, W_33_36);
          worldToPartRest(rig, st2, chestPart, W_33_36, W_36_39);
          LP[3 * k] = W[36]!; LP[3 * k + 1] = W[37]!; LP[3 * k + 2] = W[38]!;
        }
        const bx2 = path[o + 3 * (n - 1)]!, by2 = path[o + 3 * (n - 1) + 1]!, bz2 = path[o + 3 * (n - 1) + 2]!;
        if (legBlocked(bx2, by2, bz2, ex, ey, ez)) {
          const n0 = n;
          detour = true;
          // come in from the site's side of the leg: a point well out along the surface normal
          const fx = W[0]! + 0.3 * NR[0]!, fy = W[1]! + 0.3 * NR[1]!, fz = W[2]! + 0.3 * NR[2]!;
          if (legBlocked(bx2, by2, bz2, fx, fy, fz) && n < 3) {
            // still across the leg: lift clear in front of the body first
            path[o + 3 * n] = bx2; path[o + 3 * n + 1] = by2; path[o + 3 * n + 2] = Math.max(bz2, fz, 0.3) + 0.1;
            n++;
          }
          path[o + 3 * n] = fx; path[o + 3 * n + 1] = fy; path[o + 3 * n + 2] = fz;
          n++;
          // these detour points must stay within the arm's reach (rest shoulder): one the hand cannot
          // reach makes the real arm swing out to its limit and drag across the leg
          const a3 = 3 * shJ[h]!, sx0 = cache.anchor[a3]!, sy0 = cache.anchor[a3 + 1]!, sz0 = cache.anchor[a3 + 2]!;
          for (let k = n0; k < n; k++) {
            const q = o + 3 * k, dx = path[q]! - sx0, dy = path[q + 1]! - sy0, dz = path[q + 2]! - sz0;
            const d = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (d > ARM_REACH) {
              // (not into the trunk: a point across the body stays where it is)
              const kk = ARM_REACH / d, nx = sx0 + dx * kk, ny = sy0 + dy * kk, nz = sz0 + dz * kk;
              if (!insideKeepOut(nx, ny, nz)) { path[q] = nx; path[q + 1] = ny; path[q + 2] = nz; }
            }
          }
        }
      }
      if (ownArm !== 0 && !riseFirst && n < 4) {
        // the other arm lies across the front: rise on the own side above it before the approach
        path[o + 3 * n] = 0.5 * path[o]!; path[o + 3 * n + 1] = Math.max(ey, path[o + 1]!) + 0.12; path[o + 3 * n + 2] = Math.max(ez, 0.25);
        n++;
      }
      if (hasW1) {
        // the approach point, as an offset from the contact centre (it rides with the surface)
        AOS[h] = 0;
        if (trunkFront && !detour && ownArm === 0 && !headRoute[h] && lay[h]! <= 0.5 && withinReach(h)) {
          // a free way in (no detour): the approach point on the straight line from the hand, `approach` short of the
          // contact, lifted to at least STRAIGHT_LIFT off the surface along the normal (a hand going to the belly comes
          // in nearly straight; out to the point 10 cm in front of the wound, the path bowed 11-13 cm off the line)
          // (on its feet only: lying on its side, mirrored reaches to the kidneys parted 1.9 cm; and within the arm's reach: a
          // knee, past it (the trunk bends down to it), was never reached)
          const pv = o + 3 * (n - 1);
          let dx = W[0]! - path[pv]!, dy = W[1]! - path[pv + 1]!, dz = W[2]! - path[pv + 2]!;
          const dl = Math.sqrt(dx * dx + dy * dy + dz * dz);
          if (dl > 0.04) {
            // (on a short way, half of it)
            const ap = Math.min(params.approach, 0.5 * dl);
            dx /= dl; dy /= dl; dz /= dl;
            let ax = -ap * dx, ay = -ap * dy, az = -ap * dz;
            const an = ax * NR[0]! + ay * NR[1]! + az * NR[2]!;
            const lift = STRAIGHT_LIFT * ap / 0.1;
            if (an < lift) { ax += (lift - an) * NR[0]!; ay += (lift - an) * NR[1]!; az += (lift - an) * NR[2]!; }
            setAO(h, ax, ay, az);
          }
        }
        if (AOS[h]) approachPoint(o + 3 * n, h); else { path[o + 3 * n] = ex; path[o + 3 * n + 1] = ey; path[o + 3 * n + 2] = ez; }
        n++;
      }
      pathCount[h] = n; // the live end point is appended at evaluation time
      let L = 0;
      let px = path[o]!, py = path[o + 1]!, pz = path[o + 2]!;
      for (let k = 1; k <= n; k++) {
        const qx = k < n ? path[o + 3 * k]! : W[0]!, qy = k < n ? path[o + 3 * k + 1]! : W[1]!, qz = k < n ? path[o + 3 * k + 2]! : W[2]!;
        L += Math.sqrt((qx - px) ** 2 + (qy - py) ** 2 + (qz - pz) ** 2);
        px = qx; py = qy; pz = qz;
      }
      return L;
    };

    /** Point at arc-length fraction u of hand h's path (live end = W[0..2]) → W[24..26]. */
    const evalPath = (h: number, u: number): void => {
      const o = 15 * h, n = pathCount[h]!;
      let L = 0;
      let px = path[o]!, py = path[o + 1]!, pz = path[o + 2]!;
      for (let k = 1; k <= n; k++) {
        const qx = k < n ? path[o + 3 * k]! : W[0]!, qy = k < n ? path[o + 3 * k + 1]! : W[1]!, qz = k < n ? path[o + 3 * k + 2]! : W[2]!;
        L += Math.sqrt((qx - px) ** 2 + (qy - py) ** 2 + (qz - pz) ** 2);
        px = qx; py = qy; pz = qz;
      }
      let s = u * L;
      px = path[o]!; py = path[o + 1]!; pz = path[o + 2]!;
      for (let k = 1; k <= n; k++) {
        const qx = k < n ? path[o + 3 * k]! : W[0]!, qy = k < n ? path[o + 3 * k + 1]! : W[1]!, qz = k < n ? path[o + 3 * k + 2]! : W[2]!;
        const l = Math.sqrt((qx - px) ** 2 + (qy - py) ** 2 + (qz - pz) ** 2);
        if (s <= l || k === n) {
          const t = l > 1e-9 ? Math.min(1, s / l) : 1;
          W[24] = px + (qx - px) * t; W[25] = py + (qy - py) * t; W[26] = pz + (qz - pz) * t;
          return;
        }
        s -= l;
        px = qx; py = qy; pz = qz;
      }
      W[24] = W[0]!; W[25] = W[1]!; W[26] = W[2]!;
    };

    /**
     * Leg s bears weight: its foot is on a support and carries a real share of the body's weight
     * (FootSensor.force ≥ 15 % of the body weight; without a force estimate, a load share above
     * 25 % on the feet). A heel resting on the floor while lying, or a foot dangling, does not.
     */
    const legLoaded = (ctx: BehaviourContext, s: number): boolean => {
      const sn = ctx.sensors, foot = s === 0 ? sn.footL : sn.footR;
      if (!foot.contact) return false;
      if (foot.force !== undefined) return foot.force >= 0.15 * rig.totalMass * 9.81;
      return foot.load > 0.25 && (sn.posture === 'upright' || sn.posture === 'crouched');
    };

    /**
     * Trunk assistance target for hand h: the rotation (about the lowest pivot, in its
     * parent's rest axes) that brings the rest shoulder within 85 % of the arm's length of
     * the contact centre CW (95 % on the feet), forward flexion first for targets below the pelvis. Writes the target rotation vector into TR[2], TR[5], TR[8].
     */
    const trunkTarget = (ctx: BehaviourContext, h: number): void => {
      TR[2] = 0; TR[5] = 0; TR[8] = 0;
      if (pivots === 0 || params.trunk <= 0 || pivotParent < 0) return;
      trunkTargetInto(rig, ctx.sensors.states, cache, params, TR, W, W_30_33, CW, armLen, h, pivots, pivotParent,
        pivots === 2 ? UJ.lumbar : UJ.thoracic, JOINTS[4 * h + 1]!, legLoaded(ctx, 0) || legLoaded(ctx, 1), pivotAt, gain2);
    };

    /** Apply rotation vector (TR values) × share on spine joint j, additive on below, clamped. */
    const applyTrunk = (ctx: BehaviourContext, j: number, share: number): void => {
      const vx = TR[0]! * share, vy = TR[3]! * share, vz = TR[6]! * share;
      const th = Math.sqrt(vx * vx + vy * vy + vz * vz);
      if (th < 1e-6) { QR[0] = 0; QR[1] = 0; QR[2] = 0; QR[3] = 1; }
      else { const s = Math.sin(th / 2) / th; QR[0] = vx * s; QR[1] = vy * s; QR[2] = vz * s; QR[3] = Math.cos(th / 2); }
      const out = ctx.out, o = 4 * j;
      mulInto(out.pose, o, ctx.below.pose, o, QR, 0);
      normalize32(out.pose, o);
      clampJointInto(cache, out.pose, j);
      out.poseWeight[j] = 1;
    };

    /** Rotate vector (x, y, z) by the quaternion at q[qi] → LQ[60..62]. */
    const rotQ = (q: ArrayLike<number>, qi: number, x: number, y: number, z: number): void => {
      const qx = q[qi]!, qy = q[qi + 1]!, qz = q[qi + 2]!, qw = q[qi + 3]!;
      const tx = 2 * (qy * z - qz * y), ty = 2 * (qz * x - qx * z), tz = 2 * (qx * y - qy * x);
      LQ[60] = x + qw * tx + (qy * tz - qz * ty);
      LQ[61] = y + qw * ty + (qz * tx - qx * tz);
      LQ[62] = z + qw * tz + (qx * ty - qy * tx);
    };

    /**
     * Leg posture that brings the target (on the target leg) within reach of hand h: searched
     * over hip flexion / abduction / rotation and knee flexion inside the anatomical ranges, in
     * the pelvis rest space with the measured shoulder (FK: hip + Dh·(knee − hip) + Dh·Dk·(p −
     * knee)). Cost: distance beyond 75 % of the arm's length, the site facing away from the
     * shoulder or too close to it, the knee / ankle inside the trunk, hip flexion beyond what the
     * hamstrings allow at that knee flexion, and 1 cm per rad of motion (the least motion
     * that does it). Writes the LG targets, fills evAssist and returns the cost it saves over
     * the leg as it is (m).
     */
    const legAssist = (ctx: BehaviourContext, h: number): number => {
      const st = ctx.sensors.states, s = targetLeg;
      const hj = hipJ[s]!, kj = kneeJ[s]!;
      const pelvis = rig.partParent[rig.jointChild[hj]!]!;
      const an = cache.anchor;
      // contact centre and its normal in the target part's rest coordinates
      worldToPartRest(rig, st, part, CW, W_30_33);
      const px = W[30]!, py = W[31]!, pz = W[32]!;
      W[36] = CW[0]! + 0.1 * N[0]!; W[37] = CW[1]! + 0.1 * N[1]!; W[38] = CW[2]! + 0.1 * N[2]!;
      worldToPartRest(rig, st, part, W_36_39, W_33_36);
      const nx = (W[33]! - px) * 10, ny = (W[34]! - py) * 10, nz = (W[35]! - pz) * 10;
      // shoulder (pelvis rest space, measured)
      const sj = JOINTS[4 * h + 1]!;
      W[36] = an[3 * sj]!; W[37] = an[3 * sj + 1]!; W[38] = an[3 * sj + 2]!;
      partRestToWorld(rig, st, chestPart, W_36_39, W_33_36);
      worldToPartRest(rig, st, pelvis, W_33_36, W_36_39);
      const shx = W[36]!, shy = W[37]!, shz = W[38]!;
      const D = 0.75 * armLen[h]!;
      const hx = an[3 * hj]!, hy = an[3 * hj + 1]!, hz = an[3 * hj + 2]!;
      const kx = kj >= 0 ? an[3 * kj]! : hx, ky = kj >= 0 ? an[3 * kj + 1]! : hy, kz = kj >= 0 ? an[3 * kj + 2]! : hz;
      const aj = ankleJ[s]!;
      const ay = aj >= 0 ? an[3 * aj + 1]! : kj >= 0 ? 2 * ky - hy : hy;
      const aax = aj >= 0 ? an[3 * aj]! : kx, aaz = aj >= 0 ? an[3 * aj + 2]! : kz;
      if (footTarget) { A3[0] = FOOT_POINT; A3[1] = 0; A3[2] = 0; writeJointDofs(rig, LS, aj, A3); }
      const nK = kj >= 0 ? 14 : 1;
      for (let i = 0; i < nK; i++) {
        if (kj >= 0) {
          K1[0] = i * 10 * DEG;
          writeJointDofs(rig, LS, kj, K1);
          const o = 4 * kj;
          LQ[4 * i] = LS[o]!; LQ[4 * i + 1] = LS[o + 1]!; LQ[4 * i + 2] = LS[o + 2]!; LQ[4 * i + 3] = LS[o + 3]!;
        } else { LQ[4 * i] = 0; LQ[4 * i + 1] = 0; LQ[4 * i + 2] = 0; LQ[4 * i + 3] = 1; }
      }
      let best = Infinity, bF = 0, bA = 0, bR = 0, bK = 0, zero = Infinity;
      for (let fl = -10; fl <= 120; fl += 10) {
        // the leg stays medial to the arm (an abducted leg would come down over the reaching arm,
        // which lies at the side); only the inner thigh is opened outward
        const abMax = innerThigh ? 45 : 15;
        for (let ab = 0; ab <= abMax; ab += 15) {
          for (let ro = -45; ro <= 45; ro += 15) {
            H3[0] = fl * DEG; H3[1] = ab * DEG; H3[2] = ro * DEG;
            writeJointDofs(rig, LS, hj, H3);
            const ho = 4 * hj;
            // knee point: hip + Dh (knee − hip)
            rotQ(LS, ho, kx - hx, ky - hy, kz - hz);
            const kpx = hx + LQ[60]!, kpy = hy + LQ[61]!, kpz = hz + LQ[62]!;
            const kneeIn = kpy > TORSO_Y0 && kpx > -TORSO_X && kpx < TORSO_X && kpz < TORSO_Z + 0.07 && kpz > -TORSO_Z - 0.07;
            for (let i = 0; i < nK; i++) {
              if (!kneeBelow && i > 0) break; // a thigh target: the knee stays as it is
              mulInto(LQ, 64, LS, ho, LQ, 4 * i); // Dh · Dk
              let cx: number, cy: number, cz: number, mx: number, my: number, mz: number;
              if (footTarget) {
                rotQ(LQ, 64, aax - kx, ay - ky, aaz - kz);
                const apx = kpx + LQ[60]!, apy = kpy + LQ[61]!, apz = kpz + LQ[62]!;
                mulInto(LQ, 68, LQ, 64, LS, 4 * aj); // Dh · Dk · Da
                rotQ(LQ, 68, px - aax, py - ay, pz - aaz); cx = apx + LQ[60]!; cy = apy + LQ[61]!; cz = apz + LQ[62]!;
                rotQ(LQ, 68, nx, ny, nz); mx = LQ[60]!; my = LQ[61]!; mz = LQ[62]!;
              } else if (kneeBelow) {
                rotQ(LQ, 64, px - kx, py - ky, pz - kz); cx = kpx + LQ[60]!; cy = kpy + LQ[61]!; cz = kpz + LQ[62]!;
                rotQ(LQ, 64, nx, ny, nz); mx = LQ[60]!; my = LQ[61]!; mz = LQ[62]!;
              } else {
                rotQ(LS, ho, px - hx, py - hy, pz - hz); cx = hx + LQ[60]!; cy = hy + LQ[61]!; cz = hz + LQ[62]!;
                rotQ(LS, ho, nx, ny, nz); mx = LQ[60]!; my = LQ[61]!; mz = LQ[62]!;
              }
              rotQ(LQ, 64, aax - kx, ay - ky, aaz - kz);
              const fx = kpx + LQ[60]!, fy = kpy + LQ[61]!, fz = kpz + LQ[62]!;
              const vx = shx - cx, vy = shy - cy, vz = shz - cz;
              const d = Math.sqrt(vx * vx + vy * vy + vz * vz);
              const facing = d > 1e-6 ? (mx * vx + my * vy + mz * vz) / d : 1;
              let cost = Math.max(0, d - D) + Math.max(0, 0.3 - d) + 0.15 * Math.max(0, 0.3 - facing);
              // hamstrings: a straight knee lets the hip flex to about 70° (straight-leg raise);
              // a bent knee frees it (Norkin & White: hip flexion 120° with the knee flexed)
              const hamstring = fl - 70 - 0.6 * 10 * i;
              if (hamstring > 0) cost += LEG_HAMSTRING_K * hamstring;
              if (kneeIn) cost += 0.2;
              if (fy > TORSO_Y0 && fx > -TORSO_X && fx < TORSO_X && fz < TORSO_Z + 0.06 && fz > -TORSO_Z - 0.06) cost += 0.2;
              {
                // the leg stays medial to the arm: a foot or shin swung out past the shoulder (hip rotation
                // with a bent knee) puts the knee and shin across the arm's way down to it
                const sgn = shx >= 0 ? 1 : -1;
                const ex1 = sgn * (cx - shx), ex2 = sgn * (fx - shx);
                cost += LEG_MEDIAL_K * ((ex1 > 0 ? ex1 : 0) + (ex2 > 0 ? ex2 : 0));
              }
              if (footTarget) {
                // the forearm's way in: from the contact point back toward the shoulder it must not pass
                // between a thigh and shin folded onto each other (or through either): sampled at 8–32 cm
                const ux = shx - cx, uy = shy - cy, uz = shz - cz, ul = Math.sqrt(ux * ux + uy * uy + uz * uz) || 1;
                let clr = 1;
                for (let q = 1; q <= 4; q++) {
                  const r = 0.08 * q / ul, qx = cx + r * ux, qy = cy + r * uy, qz = cz + r * uz;
                  const dT = pointSegDist2(qx, qy, qz, hx, hy, hz, kpx, kpy, kpz), dS = q > 1 ? pointSegDist2(qx, qy, qz, kpx, kpy, kpz, fx, fy, fz) : 1;
                  const d = Math.sqrt(dT < dS ? dT : dS);
                  if (d < clr) clr = d;
                }
                if (clr < FOREARM_CLEAR) cost += FOREARM_CLEAR_K * (FOREARM_CLEAR - clr);
              }
              if (fl === 0 && ab === 0 && ro === 0 && i === 0) zero = cost;
              cost += 0.01 * (Math.abs(fl) + ab + Math.abs(ro) + 10 * i) * DEG;
              if (cost < best) { best = cost; bF = fl; bA = ab; bR = ro; bK = 10 * i; }
            }
          }
        }
      }
      LG[2] = bF * DEG; LG[5] = bA * DEG; LG[8] = bR * DEG; LG[11] = bK * DEG; LG[14] = footTarget ? FOOT_POINT : 0;
      evAssist.hand = h === 0 ? 'left' : 'right';
      evAssist.leg = s === 0 ? 'left' : 'right';
      evAssist.hipFlexion = bF;
      evAssist.kneeFlexion = bK;
      return zero - best;
    };

    /** Track the leg cooperation targets and write them (additive on below, clamped, legWeight). */
    const applyLegs = (ctx: BehaviourContext): void => {
      const dt = ctx.dt, out = ctx.out;
      trackDof(LG, 0, dt, 6, VL, AL); trackDof(LG, 1, dt, 6, VL, AL); trackDof(LG, 2, dt, 6, VL, AL); trackDof(LG, 3, dt, 6, VL, AL); trackDof(LG, 4, dt, 6, VL, AL);
      const hj = hipJ[targetLeg]!, kj = kneeJ[targetLeg]!, aj = ankleJ[targetLeg]!;
      if (aj >= 0 && footTarget) {
        A3[0] = LG[12]!; A3[1] = 0; A3[2] = 0;
        addJointDofs(rig, ctx.below, out, scratch, aj, A3);
        clampJointInto(cache, out.pose, aj);
        out.poseWeight[aj] = params.legWeight;
      }
      if (hj >= 0) {
        hipAng.flexion = LG[0]!; hipAng.abduction = LG[3]!; hipAng.rotation = LG[6]!;
        addJointDofs(rig, ctx.below, out, scratch, hj, shoulderD(hipAng));
        clampJointInto(cache, out.pose, hj);
        out.poseWeight[hj] = params.legWeight;
      }
      if (kj >= 0) {
        kneeAng.flexion = LG[9]!;
        addJointDofs(rig, ctx.below, out, scratch, kj, hingeD(kneeAng));
        clampJointInto(cache, out.pose, kj);
        out.poseWeight[kj] = params.legWeight;
      }
    };

    /** Measured rotation D of joint j (A_parent⁻¹ · A_child) into dst at 4j. */
    const measureJoint = (st: ArrayLike<number>, j: number, dst: Float32Array): void => {
      const c = rig.jointChild[j]!, p = rig.partParent[c]!;
      partRestRotationDelta(rig, st, p, QM, 0);
      partRestRotationDelta(rig, st, c, QM, 4);
      conjInto(QM, 0, QM, 0);
      mulInto(dst, 4 * j, QM, 0, QM, 4);
    };

    const goalAim = (st: ArrayLike<number>, h: number): void => { goalAimInto(rig, st, chestPart, part, params, W, NR, corr, h, W_27_30, W_4_7, RT); };
    // (a stacked hand presses into the back of the bottom hand, not the wound's part)
    const setupSolver = (h: number): void => {
      const sv = solvers[h]!;
      setupSolverFor(sv, padOffset, h, fingerContact, lay[h]! > 0.5 ? handPart[1 - h]! : part, params);
      // behind the back: no more shoulder extension than a person has (BACK_EXT)
      const b = backTarget ? extCap[h]! : extBound[h]!;
      if (extCap[h]! > QREST[h * ARM_DOFS + SH_EXT]!) sv.hi[SH_EXT] = b; else sv.lo[SH_EXT] = b;
    };

    /**
     * Final configuration of hand h (multi-start): seeds are the measured arm, the analytic
     * solution (searched swivel) and the analytic solution at the elbow swivel ± 0.8 rad (and the
     * previous goal); each is refined toward the goal aim (W_4_7, palm normal in negN / null).
     * The best (position error, penetration, palm facing, closeness to the start) goes to qGoal. `measuredOnly`: the
     * measured arm is the only seed (a refinement of where the arm is, no other configuration).
     */
    const solveGoal = (st: ArrayLike<number>, h: number, normal: Float64Array | null, measuredOnly = false): void => {
      const sv = solvers[h]!, side = h === 0 ? 'left' : 'right';
      const qg = qGoal[h]!, qs = qStart[h]!, qt = qTmp[h]!, qr = qRef[h]!;
      let best = Infinity, bestErr = Infinity, bestFace = 1;
      // a hand on the other arm reaches across the presented forearm: elbow out / up over it (the comfortable low
      // elbow put the two forearms in each other's way)
      // (a named site on the other arm keeps the reach its presentation was solved for, girdle included: with the pull
      // the upper-arm and shoulder sites ended 15-20 cm short)
      // (posture economy is for a body on its feet reaching to its front or side: lying, or behind the back (the
      // kidneys), the pull held the hand 2 cm off, out of contact; two hands side by side on one wound: the second, held
      // off its place beside the first, never came within the tolerance (stacked on the chest, neck or head both keep it: the
      // elbows stay low, the hands meet square; on the belly, with it, the top hand lay across the bottom one 12 mm into it); a leg: the arm hangs down to it from a girdle at
      // rest anyway, and the pull's different reach changed how a body on a hit thigh went down)
      const on = Math.hypot(offset[0]!, offset[1]!, offset[2]!);
      const plainBody = ownArm === 0 && ((params.hand === 'both' && !(params.stack && pivots === 0)) || !upright || (part >= 0 && (rig.partRegion[part] === 'leg_l' || rig.partRegion[part] === 'leg_r')) || (part >= 0 && on > 0 && offset[2]! < -0.3 * on));
      CFH[h] = plainBody ? 0 : ownArm === 0 ? 1 : armSite ? 0 : COMF_FAR; CEL[h] = plainBody || (ownArm !== 0 && armSite) ? 0 : 1;
      for (let s = 0; s < 10; s++) {
        if (s === 5) {
          // the comfortable goal misses: the target needs the girdle / a raised arm
          if ((bestErr <= COMF_MISS && bestFace >= COMF_FACE) || params.comfort <= 0 || CFH[h]! < 1) break;
          CFH[h] = COMF_FAR; CEL[h] = COMF_FAR; best = Infinity; bestErr = Infinity; bestFace = 1;
        }
        const sm = s % 5;
        if (measuredOnly && sm !== 0) continue;
        if (sm === 0) { for (let k = 0; k < ARM_DOFS; k++) qt[k] = qs[k]!; }
        else if (sm === 4) { if (!goalInit[h]) continue; for (let k = 0; k < ARM_DOFS; k++) qt[k] = qg[k]!; }
        else {
          ikOpts.palmNormal = normal;
          ikOpts.swivel = params.swivel + (sm === 2 ? 0.8 : sm === 3 ? -0.8 : 0);
          ikOpts.searchSwivel = sm === 1;
          solveArmIKInto(rig, side, st, W_4_7, scratch, ikOpts, res);
          sv.readPose(scratch, qt);
        }
        for (let k = 0; k < ARM_DOFS; k++) qr[k] = qt[k]!;
        sv.setTarget(st, W_4_7, normal);
        solveC(sv, h, qt, qr, WSEED, 25);
        const err = sv.out[0]!, face = sv.out[2]!;
        let dq = 0;
        for (let k = 0; k < ARM_DOFS; k++) dq += Math.abs(qt[k]! - qs[k]!);
        const score = sv.out[0]! + 2 * sv.out[1]! + 0.03 * Math.max(0, 0.8 - sv.out[2]!) + 0.002 * dq;
        if (score < best) {
          best = score; bestErr = err; bestFace = face;
          for (let k = 0; k < ARM_DOFS; k++) QB[k] = qt[k]!;
        }
      }
      for (let k = 0; k < ARM_DOFS; k++) qg[k] = QB[k]!;
      goalInit[h] = 1;
    };

    /**
     * Keyframes of hand h's path: the arm's configuration at every path vertex, solved at planning
     * by continuation along the path (5 cm steps, each warm-started from the last), so the
     * joint-space reference the command is pulled toward stays on the branch that follows the
     * route (up the side, round the trunk) instead of cutting through the body. When the
     * continuation ends on the target (1 cm, no penetration) it replaces the multi-start goal.
     */
    const continuation = (st: ArrayLike<number>, h: number, normal: Float64Array | null): void => {
      const sv = solvers[h]!, o = 15 * h, n = pathCount[h]!, ko = 6 * h, side = h === 0 ? 'left' : 'right';
      CE[0] = 1; CE[1] = 0;
      const q = qTmp[h]!, qr = qRef[h]!, qs = qStart[h]!;
      for (let k = 0; k < ARM_DOFS; k++) { q[k] = qs[k]!; KF[ko * ARM_DOFS + k] = q[k]!; }
      KU[ko] = 0;
      let L = 0;
      let px = path[o]!, py = path[o + 1]!, pz = path[o + 2]!;
      for (let k = 1; k <= n; k++) {
        const qx = k < n ? path[o + 3 * k]! : W[0]!, qy = k < n ? path[o + 3 * k + 1]! : W[1]!, qz = k < n ? path[o + 3 * k + 2]! : W[2]!;
        L += Math.sqrt((qx - px) ** 2 + (qy - py) ** 2 + (qz - pz) ** 2);
        px = qx; py = qy; pz = qz;
      }
      let acc = 0;
      px = path[o]!; py = path[o + 1]!; pz = path[o + 2]!;
      for (let k = 1; k <= n; k++) {
        const qx = k < n ? path[o + 3 * k]! : W[0]!, qy = k < n ? path[o + 3 * k + 1]! : W[1]!, qz = k < n ? path[o + 3 * k + 2]! : W[2]!;
        const l = Math.sqrt((qx - px) ** 2 + (qy - py) ** 2 + (qz - pz) ** 2);
        const m = Math.max(1, Math.ceil(l / 0.05));
        for (let i = 1; i <= m; i++) {
          const t = i / m;
          W[36] = px + (qx - px) * t; W[37] = py + (qy - py) * t; W[38] = pz + (qz - pz) * t;
          partRestToWorld(rig, st, chestPart, W_36_39, W_33_36);
          for (let k2 = 0; k2 < ARM_DOFS; k2++) qr[k2] = q[k2]!;
          sv.setTarget(st, W_33_36, normal);
          solveC(sv, h, q, qr, WCONT, 6);
          CE[0] = sv.out[0]!; CE[1] = sv.out[1]!;
          if (headRoute[h] && (CE[0]! > CONT_STUCK || CE[1]! > CONT_STUCK_PEN)) {
            // stuck (a joint limit pins the local step: on the way up the side to the head the elbow went straight at
            // the hip and the error grew to 40 cm; the keyframes then pulled the command through a 130 deg humeral
            // twist, over the top of the head): re-seed from the analytic solution at this point (searched swivel),
            // refined, kept when it does better. Only on the route round the head: elsewhere the steps run against the
            // body or the presented arm on the way in, whose penetration is expected, and a re-seed there left the hand
            // 2.5-3 cm off the other elbow and 1.3-1.6 cm off the other shoulder (reach table, elbow_l/elbow_r standing
            // and supine, shoulder_l/shoulder_r standing balanced)
            ikOpts.palmNormal = normal; ikOpts.swivel = params.swivel; ikOpts.searchSwivel = true;
            solveArmIKInto(rig, side, st, W_33_36, scratch, ikOpts, res);
            sv.readPose(scratch, QB);
            for (let k2 = 0; k2 < ARM_DOFS; k2++) QB2[k2] = QB[k2]!;
            sv.setTarget(st, W_33_36, normal);
            solveC(sv, h, QB, QB2, WSEED, 12);
            if (sv.out[0]! + 2 * sv.out[1]! < CE[0]! + 2 * CE[1]! - 0.005) {
              for (let k2 = 0; k2 < ARM_DOFS; k2++) q[k2] = QB[k2]!;
              CE[0] = sv.out[0]!; CE[1] = sv.out[1]!;
            }
          }
        }
        acc += l;
        for (let k2 = 0; k2 < ARM_DOFS; k2++) KF[(ko + k) * ARM_DOFS + k2] = q[k2]!;
        KU[ko + k] = L > 1e-9 ? acc / L : 1;
        px = qx; py = qy; pz = qz;
      }
      kfCount[h] = n + 1;
      if (CE[0]! < 0.01 && CE[1]! < 0.005) { for (let k = 0; k < ARM_DOFS; k++) qGoal[h]![k] = q[k]!; }
    };

    /** Joint-space reference at path fraction u: piecewise linear through the keyframes, ending at the (live) goal → qRef[h]. */
    const keyframeRef = (h: number, u: number): void => {
      const ko = 6 * h, n = kfCount[h]!, qr = qRef[h]!, qg = qGoal[h]!;
      let k = 1;
      while (k < n - 1 && u > KU[ko + k]!) k++;
      const u0 = KU[ko + k - 1]!, u1 = KU[ko + k]!;
      let t = u1 - u0 > 1e-9 ? (u - u0) / (u1 - u0) : 1;
      t = t < 0 ? 0 : t > 1 ? 1 : t;
      const a = (ko + k - 1) * ARM_DOFS, b = (ko + k) * ARM_DOFS;
      if (k === n - 1) { for (let i = 0; i < ARM_DOFS; i++) qr[i] = KF[a + i]! + (qg[i]! - KF[a + i]!) * t; }
      else { for (let i = 0; i < ARM_DOFS; i++) qr[i] = KF[a + i]! + (KF[b + i]! - KF[a + i]!) * t; }
    };

    /** Keep the command for joint j within LEASH of its measured rotation (prevPose follows). */
    const leash = (st: ArrayLike<number>, j: number, pose: Float32Array): void => {
      const c = rig.jointChild[j]!, p = rig.partParent[c]!;
      partRestRotationDelta(rig, st, p, QM, 0);
      partRestRotationDelta(rig, st, c, QM, 4);
      conjInto(QM, 0, QM, 0);
      mulInto(QM, 8, QM, 0, QM, 4); // measured D = A_parent⁻¹ · A_child
      const o = 4 * j;
      let dot = QM[8]! * pose[o]! + QM[9]! * pose[o + 1]! + QM[10]! * pose[o + 2]! + QM[11]! * pose[o + 3]!;
      // (doubles only, no number/integer mixes: an optimising tier may box a value merged from both)
      const neg = dot < 0;
      if (neg) dot = -dot;
      const ang = 2 * Math.acos(Math.min(dot, 1));
      const lim = leashLim[j]!;
      if (ang > lim) {
        const t = lim / ang, half = 0.5 * ang, sn = Math.sin(half);
        const a = Math.sin((1 - t) * half) / sn;
        let b = Math.sin(t * half) / sn;
        if (neg) b = -b;
        for (let k = 0; k < 4; k++) pose[o + k] = a * QM[8 + k]! + b * pose[o + k]!;
        normalize32(pose, o);
        // the shortest way from the measured rotation can leave the joint range: keep it inside.
        // A hinge (the elbow, whose shorter lead makes this the steady path) is clamped here: the
        // shared clampJointInto passes the clamped angle as a call argument, which V8 boxes (16 B)
        // whenever that callee is not inlined, as under load.
        if (cache.kind[j] === KIND_HINGE) {
          const b3 = 3 * j, ax = cache.axis[b3]!, ay = cache.axis[b3 + 1]!, az = cache.axis[b3 + 2]!;
          let ha = 2 * Math.atan2(pose[o]! * ax + pose[o + 1]! * ay + pose[o + 2]! * az, pose[o + 3]!);
          if (ha > Math.PI) ha -= 2 * Math.PI; else if (ha < -Math.PI) ha += 2 * Math.PI;
          const lo = cache.lim[6 * j]!, hi = cache.lim[6 * j + 1]!;
          if (ha < lo) ha = lo; else if (ha > hi) ha = hi;
          const hs = Math.sin(0.5 * ha);
          pose[o] = ax * hs; pose[o + 1] = ay * hs; pose[o + 2] = az * hs; pose[o + 3] = Math.cos(0.5 * ha);
        } else clampJointInto(cache, pose, j);
        for (let k = 0; k < 4; k++) prevPose[o + k] = pose[o + k]!;
      }
    };

    return {
      onStart(ctx) {
        TR.fill(0); LG.fill(0); leashLim.fill(LEASH); for (const e of elJ) if (e >= 0) leashLim[e] = LEASH_EL; REL.T[2] = 0; RT[0] = 0; RT[1] = 0; releaseSent = false; assistSent = false; legsPlanned = false; legsOn = false; autoPrefer = -1; replans = 0; slips = 0; declined = false; SC[4] = 1; SC[5] = 0;
        SC[2] = ctx.elapsed;
        dropT[0] = 0; dropT[1] = 0; dropped[0] = 0; dropped[1] = 0; outOfReachSent = false;
      },
      onParams() {
        useKeepOut(keepOut);
        resolveParams();
      },
      update(ctx) {
        useKeepOut(keepOut);
        if (SC[6]! < 0) { SC[6] = ctx.elapsed; STEPT[0] = 0; }
        upright = ctx.sensors.posture === 'upright' || ctx.sensors.posture === 'crouched';
        // a step under way (on its feet, one foot in the air): the deadline waits for it
        if (upright && (!ctx.sensors.footL.contact || !ctx.sensors.footR.contact)) STEPT[0] = STEPT[0]! + ctx.dt;
        if (REL.T[2]! > 0) {
          // release: eased commands, kept on the leash (an arm held up by the body does not wind up and then
          // spring free); done when the arm's commands have met the frame below
          const status = releaseStep(REL, ctx.out, ctx.below, ctx.dt);
          const rst = ctx.sensors.states;
          let met = true;
          for (let i = 0; i < 8; i++) {
            const j = JOINTS[i]!;
            if (j < 0 || REL.pw[j]! <= 0 || REL.limp[j]) continue;
            leash(rst, j, ctx.out.pose);
            if (angleBetween(ctx.out.pose, 4 * j, ctx.below.pose, 4 * j) > REL_MET) met = false;
          }
          if (status === 'succeeded' && !met && REL.T[0]! < REL.T[1]! + REL_WAIT) { REL.T[2] = 1; return 'running'; }
          return status;
        }
        if (RT[0]! > 0) { let u = RT[0]! / REL_LIFT_TIME; if (u > 1) u = 1; RT[1] = REL_LIFT * u * u * (3 - 2 * u); } else RT[1] = 0;
        const out = ctx.out, st = ctx.sensors.states, dt = ctx.dt;
        {
          // releaseHand: one hand lets go, the other holds on
          const hr = params.releaseHand === 'left' ? 0 : params.releaseHand === 'right' ? 1 : -1;
          if (hr >= 0 && dropT[hr] === 0 && !dropped[hr]) {
            const e = evReleasing[hr]!;
            ctx.emit('releasing', e);
            contactRest(ctx, hr);
            const under = stackTop === 1 - hr && !stackBack && dropT[stackTop]! === 0;
            if (under) {
              // from under the stacked hand: back along its own length (toward the wrist) in the surface: lifted, it
              // would carry the top hand
              W[36] = 0; W[37] = 1; W[38] = 0;
              partRestDirToWorld(rig, st, handPart[hr]!, W_36_39, W_33_36);
              worldDirToPartRest(rig, st, chestPart, W_33_36, W_36_39);
              const d = W[36]! * NR[0]! + W[37]! * NR[1]! + W[38]! * NR[2]!;
              let tx = W[36]! - d * NR[0]!, ty = W[37]! - d * NR[1]!, tz = W[38]! - d * NR[2]!;
              const tl = Math.sqrt(tx * tx + ty * ty + tz * tz) || 1;
              DD[3 * hr] = dropSlide * tx / tl; DD[3 * hr + 1] = dropSlide * ty / tl; DD[3 * hr + 2] = dropSlide * tz / tl;
              dropWait[hr] = DROP_EASE; dropMove[hr] = DROP_SLIDE_TIME;
            } else { DD[3 * hr] = DROP_LIFT * NR[0]!; DD[3 * hr + 1] = DROP_LIFT * NR[1]!; DD[3 * hr + 2] = DROP_LIFT * NR[2]!; dropWait[hr] = 0; dropMove[hr] = DROP_LIFT_TIME; }
            if (!active[hr]) dropped[hr] = 1; // not reaching with it (yet): nothing to ease out
            dropT[hr] = 1e-9;
          }
          if (dropT[0]! > 0 && !dropped[0]) dropT[0] = dropT[0]! + dt;
          if (dropT[1]! > 0 && !dropped[1]) dropT[1] = dropT[1]! + dt;
          // a stacked hand whose bottom hand is out from under it comes down onto the wound
          PL[0] = 0; PL[1] = 0;
          if (stackTop >= 0 && !stackBack && dropT[1 - stackTop]! > 0) {
            const b = 1 - stackTop;
            if (dropT[b]! >= dropWait[b]! + dropMove[b]! + DROP_LAY_WAIT - 1e-9) {
              // (its correction was wound up for the place on the back of the other hand: kept, it held the hand laid on the
              // belly 2 cm off the wound)
              if (layT[stackTop]! > 0) { const o3 = 3 * stackTop; corr[o3] = 0; corr[o3 + 1] = 0; corr[o3 + 2] = 0; }
              layT[stackTop] = 0;
            }
            // the top hand stops pressing (and hovers just off the bottom hand) while that slides out; it presses again as it lands
            let v = dropT[b]! / DROP_EASE;
            v = v > 1 ? 1 : v;
            PL[stackTop] = v * v * (3 - 2 * v) * lay[stackTop]! * (0.03 * params.press + DROP_HOVER);
          }
          PLH[0] = PL[0]!; PLH[1] = PL[1]!;
          if (stackTop >= 0 && !stackBack && part >= 0) {
            // stacked: the press is shared (STACK_PRESS_TOP / _BOTTOM of it), and the top hand lands softly: it stops
            // STACK_HOVER off the back of the bottom hand and comes down onto it and presses over STACK_LAND after its arrival
            const pd = 0.03 * params.press, b = 1 - stackTop;
            if (dropT[b]! === 0) {
              let v = arriveT[stackTop]! >= 0 ? (ctx.elapsed - arriveT[stackTop]!) / STACK_LAND : 0;
              v = v > 1 ? 1 : v < 0 ? 0 : v;
              const sm = v * v * (3 - 2 * v);
              PL[stackTop] = PL[stackTop]! + ((1 - STACK_PRESS_TOP * sm) * pd + STACK_HOVER * (1 - sm)) * lay[stackTop]!;
            }
            if (dropT[stackTop]! === 0) PL[b] = PL[b]! + (1 - STACK_PRESS_BOTTOM) * pd;
          }
          for (let h = 0; h < 2; h++) {
            const dl = layT[h]! - lay[h]!, st1 = DROP_LAY * dt;
            const was = lay[h]!;
            lay[h] = dl > st1 ? lay[h]! + st1 : dl < -st1 ? lay[h]! - st1 : layT[h]!;
            if (was > 0 && lay[h] === 0 && h === stackTop && dropT[1 - h]! > 0) {
              // laid down on the wound: the goal configuration is solved again from where the arm is (refined on from the
              // stacked one, the palm kept that tilt and its heel sat 2.3 mm in the neck; a re-plan sent the hand off its place).
              // Only from the measured arm: the multi-start's analytic seeds may win by a hair with another elbow swivel (on the
              // belly, swivel +0.8 rad: 2.7 rad of joint motion for 1.3 mm less error and penetration), and the arm turning
              // into it under a hand on the wound slid the hand 2 cm up the belly (reach stack, abdomen, bottom released)
              const st = ctx.sensors.states;
              for (let k = 0; k < 4; k++) measureJoint(st, JOINTS[4 * h + k]!, measPose);
              solvers[h]!.readPose(measPose, qStart[h]!);
              contactRest(ctx, h);
              if (part >= 0) { negN[0] = -N[0]!; negN[1] = -N[1]!; negN[2] = -N[2]!; }
              setupSolver(h); goalAim(st, h); solveGoal(st, h, part >= 0 ? negN : null, true);
            }
          }
        }
        if (ownArm !== 0) {
          // the target arm comes forward to meet the hand (additive over the layers below); the
          // reaching hand plans once it is there, so its path is laid out round the presented arm
          const a = ownArm > 0 ? 0 : 1;
          let pt = (ctx.elapsed - SC[2]!) / PRESENT_TIME;
          pt = pt > 1 ? 1 : pt < 0 ? 0 : pt;
          const up = pt * pt * pt * (10 + pt * (-15 + 6 * pt));
          PV[0] = PRESENT[0]! * up; PV[1] = PRESENT[1]! * up; PV[2] = PRESENT[2]! * up;
          addJointDofs(rig, ctx.below, out, scratch, shJ[a]!, PV);
          PV[0] = PRESENT[3]! * up;
          addJointDofs(rig, ctx.below, out, scratch, elJ[a]!, PV);
          // held there with the reaching tone (the layers below may hang the arms relaxed): the
          // hand lands on it, it does not give way. For the forearm and hand the clavicle too: left relaxed,
          // a hand holding the forearm ('ground', relax below) pushed the shoulder girdle back, 1.0 -> 2.3 cm
          // in 0.7 s. (Not for the shoulder, upper arm and elbow: a braced girdle under a hand on the shoulder
          // threw it off, 11.8 cm, standing balanced.)
          out.tone[shJ[a]!] = params.tone; out.toneWeight[shJ[a]!] = 1;
          out.tone[elJ[a]!] = params.tone; out.toneWeight[elJ[a]!] = 1;
          const cj = clJ[a]!;
          if (cj >= 0 && (PRESENT === PRESENT_LOW || PRESENT === PRESENT_SITE_LOW)) { out.tone[cj] = params.tone; out.toneWeight[cj] = 1; }
          if (pt < 0.6) { needPlan = true; return 'running'; }
        }
        if (declined) return 'running';
        if (needPlan && !legsPlanned) {
          legsPlanned = true;
          LG[2] = 0; LG[5] = 0; LG[8] = 0; LG[11] = 0; LG[14] = 0;
          legsOn = false; legHeld = false;
          const loaded = targetLeg >= 0 && legLoaded(ctx, targetLeg);
          if (loaded && !params.legs) {
            // a target on a leg that bears weight (standing on it) is declined when it is out of
            // reach without moving that leg, which is the balance layer's business: below the
            // knee (folding down or lifting the foot), or where the hand cannot be because the
            // other leg fills the space (the inner thigh in a narrow stance). assistNeeded
            // reports the leg posture that would free it; the arm does not move.
            chooseHands(ctx);
            const h0 = active[0] ? 0 : 1;
            contactRest(ctx, h0);
            projectToSurface(rig, part, offset, SP, SN);
            // (part-local surface point → rest height: the leg parts' rest frames are unrotated)
            let decline = kneeBelow && rig.partRestPosition[3 * part + 1]! + SP[1]! < cache.anchor[3 * kneeJ[targetLeg]! + 1]! - KNEE_BAND;
            const o = 1 - targetLeg, js = [hipJ[o]!, kneeJ[o]!, ankleJ[o]!];
            for (let i = 0; i < 3 && !decline; i++) {
              if (js[i]! < 0) continue;
              surfaceDistance(rig, ctx.sensors.states, rig.jointChild[js[i]!]!, CW, SD4);
              if (SD4[0]! < HAND_RADIUS - 0.015) decline = true;
            }
            if (decline) {
              declined = true;
              legAssist(ctx, h0);
              LG[2] = 0; LG[5] = 0; LG[8] = 0; LG[11] = 0; LG[14] = 0; // reported, not applied
              handContactPoint(rig, h0 === 0 ? 'left' : 'right', ctx.sensors.states, fingerContact ? padOffset[h0]! : 0, W_8_11);
              worldToPartRest(rig, ctx.sensors.states, chestPart, W_8_11, W_11_14);
              evAssist.residual = Math.sqrt((W[0]! - W[11]!) ** 2 + (W[1]! - W[12]!) ** 2 + (W[2]! - W[13]!) ** 2);
              assistSent = true;
              ctx.emit('assistNeeded', evAssist);
              return 'running';
            }
          }
          if (targetLeg >= 0 && (kneeBelow || innerThigh) && params.cooperate) {
            // leg cooperation: a leg that bears no weight comes toward the hand; a loaded one only
            // with `legs` (else assistNeeded reports the posture)
            if (params.legs || !loaded) {
              chooseHands(ctx);
              const h0 = active[0] ? 0 : 1;
              contactRest(ctx, h0);
              legsOn = legAssist(ctx, h0) > 0.02;
              if (!legsOn) { LG[2] = 0; LG[5] = 0; LG[8] = 0; LG[11] = 0; LG[14] = 0; }
            }
          }
        }
        if (needPlan && legsOn) {
          // the leg comes first (as a person draws the foot up, then reaches): the arm plans once
          // it is nearly there, so the path is laid out round the leg where it will be
          applyLegs(ctx);
          if (Math.abs(LG[0]! - LG[2]!) + Math.abs(LG[3]! - LG[5]!) + Math.abs(LG[6]! - LG[8]!) + Math.abs(LG[9]! - LG[11]!) + Math.abs(LG[12]! - LG[14]!) > 15 * DEG) return 'running';
        }
        if (needPlan) {
          // (the hands are chosen for the target as given, then judged on what they reach of it)
          active[0] = 0; active[1] = 0; applyReach(false);
          chooseHands(ctx);
          applyReach(true);
          let L = 0;
          for (let h = 0; h < 2; h++) {
            if (!active[h]) continue;
            L = Math.max(L, plan(ctx, h));
            corr[3 * h] = 0; corr[3 * h + 1] = 0; corr[3 * h + 2] = 0;
            if (!slipPlan[h]) { reached[h] = 0; if (replans === 0) unreachableSent[h] = 0; nearTime[h] = 0; if (replans === 0) arriveT[h] = -1; }
            if (!slipPlan[h]) gotThere[h] = 0;
            drifting[h] = 0; stuck[h] = 0; stuckT[h] = 0; emBest[h] = Infinity;
            if (!unreachableSent[h]) { blocked[h] = 0; BKS[2 * h] = 1e9; BKS[2 * h + 1] = 0; } // (a re-plan keeps it: laid out again, the arm pushed on into the shin)
            CPR[h] = 1; slideRel[h] = 0; sliding[h] = 0;
            badTime[h] = 0; bestDist[h] = 1e9; offTime[h] = 0; offBest[h] = 1e9; LAG[h] = 0; LAG[2 + h] = 0; slipPlan[h] = 0; SLIP[h] = 0;
            // the arm's configuration: start = measured now; goal = best final configuration
            const st = ctx.sensors.states;
            for (let k = 0; k < 4; k++) measureJoint(st, JOINTS[4 * h + k]!, measPose);
            solvers[h]!.readPose(measPose, qStart[h]!);
            for (let k = 0; k < ARM_DOFS; k++) qCur[h]![k] = qStart[h]![k]!;
            const pd = part >= 0 ? 0.03 * params.press : 0;
            contactRest(ctx, h);
            if (part >= 0) { negN[0] = -N[0]!; negN[1] = -N[1]!; negN[2] = -N[2]!; }
            setupSolver(h);
            goalAim(st, h);
            solveGoal(st, h, part >= 0 ? negN : null);
            continuation(st, h, part >= 0 ? negN : null);
          }
          // longer moves are faster (peak speed grows with the distance, as in human reaching), the joint speed cap still applies
          SC[1] = Math.max(0.3, (1.875 * L) / (params.speed * Math.min(2, 0.6 + 0.8 * L)));
          SC[0] = ctx.elapsed - dt;
          if (replans === 0 && autoPrefer < 0) assistSent = false; // one assistNeeded per target
          if (outOfReach) {
            // out of a person's reach (BACK_MID): said at once, the hand going on to the nearest point toward the target
            for (let h = 0; h < 2; h++) {
              if (!active[h]) continue;
              unreachableSent[h] = 1;
              if (!outOfReachSent) {
                outOfReachSent = true;
                const e = evUnreach[h]!;
                e.residual = OOR[0]!; e.outOfReach = true;
                ctx.emit('unreachable', e);
              }
            }
          }
          needPlan = false;
        }
        // balance: on the feet, the trunk's lean and the arm's pace give way as the stability margin
        // (capture point to the edge of the support) shrinks, so the reach never drives the
        // balance layer below it into a step
        {
          let g = 1;
          if (legLoaded(ctx, 0) || legLoaded(ctx, 1)) {
            g = (ctx.sensors.stabilityMargin - STAB_MIN) / STAB_BAND;
            g = g < 0 ? 0 : g > 1 ? 1 : g;
          }
          const rate = g < SC[4]! ? 6 : 1.5;
          SC[4] = SC[4]! + (g - SC[4]!) * Math.min(1, rate * dt);
          // the path clock runs at 30..100 % speed with the gain
          SC[0] = SC[0]! + dt * 0.7 * (1 - SC[4]!);
          // and waits for a hand that lags its command (the joint speed cap, the arm's own lag): a command run
          // on ahead is reached by the shortest way from where the hand is, which cuts the corners the path
          // routes round the head and trunk and catches the hand on them
          const lg = LAG[0]! > LAG[1]! ? LAG[0]! : LAG[1]!;
          let wl = (lg - LAG_GAP0) / LAG_GAP1;
          wl = wl < 0 ? 0 : wl > 1 ? 1 : wl;
          SC[0] = SC[0]! + dt * LAG_SLOW * wl;
        }
        const duration = SC[1]!;
        const t = ctx.elapsed - SC[0]!;
        const pressDepth = part >= 0 ? 0.03 * params.press : 0;
        let allReached = true;
        let trunkDone = false;
        for (let h = 0; h < 2; h++) {
          if (!active[h]) continue;
          const side = h === 0 ? 'left' : 'right';
          // (the stacked hand's path takes a little longer: it lands after the bottom hand)
          let tau = t / (lay[h]! > 0.5 ? duration + STACK_DELAY : duration);
          tau = tau > 1 ? 1 : tau;
          const u = tau * tau * tau * (10 + tau * (-15 + 6 * tau));
          contactRest(ctx, h);
          // ---- trunk assistance (first active hand), ramped in with the path ----
          if (!trunkDone && (dropT[h]! === 0 || h === 1 || !active[1])) {
            trunkDone = true;
            trunkTarget(ctx, h);
            // the lean ramps in with the path; a re-plan of the same target restarts the hand's path, not
            // the lean (unbending and bending again at the knee threw a standing body off its feet)
            if (u > SC[5]!) SC[5] = u;
            const tg = SC[5]! * SC[4]!;
            TR[2] = TR[2]! * tg; TR[5] = TR[5]! * tg; TR[8] = TR[8]! * tg;
            trackDof(TR, 0, dt, 8, VT, AT); trackDof(TR, 1, dt, 8, VT, AT); trackDof(TR, 2, dt, 8, VT, AT);
            if (pivots === 2) { applyTrunk(ctx, UJ.lumbar, 0.55); applyTrunk(ctx, UJ.thoracic, 0.45); }
            else if (pivots === 1) applyTrunk(ctx, UJ.thoracic, 1);
            // leg cooperation (targets set at planning), tracked smoothly, weighted
            if (targetLeg >= 0 && legsOn) applyLegs(ctx);
            // the trunk moved the chest frame since contactRest: recompute (cheap)
            contactRest(ctx, h);
          }
          if (part >= 0 && params.approach > 0 && !keepPlan[h]) {
            // the approach point follows the (possibly moving) surface
            const o = 15 * h + 3 * (pathCount[h]! - 1);
            approachPoint(o, h);
          }
          evalPath(h, u);
          // aim: path point, pressed into the surface at the end, plus the sag correction
          // sliding over to the point (SLIDE_D), or pulled back to it (HOLD_DRIFT): the press eases off
          if (u < 1 || !backTarget || lastDist[h]! < SLIDE_D_OFF || lastDist[h]! > 1) sliding[h] = 0;
          else if (lastDist[h]! > SLIDE_D) sliding[h] = 1;
          const slideTo = sliding[h] ? pressDepth + SLIDE_HOVER : drifting[h] ? 0.5 * pressDepth : 0;
          const sr = slideRel[h]!, ds = SLIDE_RATE * dt;
          slideRel[h] = slideTo > sr ? Math.min(slideTo, sr + ds) : Math.max(slideTo, sr - ds);
          const pressNow = pressDepth * u - RT[1]! - PL[h]! - slideRel[h]!; // (RT[1]: the release lift-off; PL: press relief)
          W[27] = W[24]! - pressNow * NR[0]! + corr[3 * h]!;
          W[28] = W[25]! - pressNow * NR[1]! + corr[3 * h + 1]!;
          W[29] = W[26]! - pressNow * NR[2]! + corr[3 * h + 2]!;
          if (blocked[h]) {
            // reported unreachable and stopped by the body on the way (the foot lifted behind, the shin across the path):
            // the arm does not go on pushing through it, its aim stays within BLOCK_LEASH of the hand
            const bx = W[27]! - HRS[3 * h]!, by = W[28]! - HRS[3 * h + 1]!, bz = W[29]! - HRS[3 * h + 2]!;
            const bl = Math.sqrt(bx * bx + by * by + bz * bz);
            if (bl > BLOCK_LEASH) { const k = BLOCK_LEASH / bl; W[27] = HRS[3 * h]! + bx * k; W[28] = HRS[3 * h + 1]! + by * k; W[29] = HRS[3 * h + 2]! + bz * k; }
          }
          // tracking aim (path point) → W_30_33 (world); the goal aim (live end) is W_4_7
          partRestToWorld(rig, st, chestPart, W_27_30, W_30_33);
          const normal = part >= 0 ? negN : null;
          if (part >= 0) { negN[0] = -N[0]!; negN[1] = -N[1]!; negN[2] = -N[2]!; }
          const sv = solvers[h]!;
          setupSolver(h);
          // goal: the final configuration, refined every step toward the live end (it moves with the body)
          RT[1] = RT[1]! + PL[h]!;
          goalAim(st, h);
          RT[1] = RT[1]! - PL[h]!;
          const qg = qGoal[h]!, qr = qRef[h]!, qc = qCur[h]!, qs = qStart[h]!;
          for (let k = 0; k < ARM_DOFS; k++) qr[k] = qg[k]!;
          sv.setTarget(st, W_4_7, normal);
          solveC(sv, h, qg, qr, WGOAL, 2);
          // arrived, and the comfort pull holds the palm off the surface (the throat, the groin: 1.3-2.1 cm off, out of
          // contact; the kidney, standing balanced, 2.3 cm to the side): the pull gives way (COMF_GIVE per s) while
          // the palm's gap is over COMF_PREC or the hand is more than COMF_PREC_D off its point, and comes back
          // (COMF_BACK per s) once both are under COMF_PREC_OFF, COMF_PREC_D_OFF; between the two it stays (on the surface the posture
          // stays the comfortable one)
          if (u < 1 || ownArm !== 0) CPR[h] = 1; // (a palm on the other arm keeps the girdle's pull: without it, a shrug)
          else if (lastGap[h]! > COMF_PREC || lastDist[h]! > COMF_PREC_D) { CPR[h] = CPR[h]! - COMF_GIVE * dt; if (CPR[h]! < 0) CPR[h] = 0; }
          else if (lastGap[h]! < COMF_PREC_OFF && lastDist[h]! < COMF_PREC_D_OFF) { CPR[h] = CPR[h]! + COMF_BACK * dt; if (CPR[h]! > 1) CPR[h] = 1; }
          // command: tracks the path point, pulled toward the joint-space interpolation start → goal
          keyframeRef(h, u);
          sv.setTarget(st, W_30_33, normal);
          solveC(sv, h, qc, qr, WTRACK, 3);
          if (sv.out[0]! > 0.03) solveC(sv, h, qc, qr, WTRACK, 5);
          if (sv.out[0]! > 0.03) {
            // stuck (a joint limit or the body in the way of the local step): restart from the
            // reference configuration and keep it if it does better
            SC[3] = sv.out[3]!;
            const qt = qTmp[h]!;
            for (let k = 0; k < ARM_DOFS; k++) qt[k] = qr[k]!;
            solveC(sv, h, qt, qr, WTRACK, 6);
            if (sv.out[3]! < 0.5 * SC[3]!) { for (let k = 0; k < ARM_DOFS; k++) qc[k] = qt[k]!; }
            else solveC(sv, h, qc, qr, WTRACK, 0);
          }
          sv.writePose(qc, out.pose);
          const residual = sv.out[0]!;
          res.hand[0] = sv.hand[0]!; res.hand[1] = sv.hand[1]!; res.hand[2] = sv.hand[2]!;
          RL[0] = params.maxJointSpeed * DEG * dt;
          for (let k = 0; k < 4; k++) {
            const j = JOINTS[4 * h + k]!;
            if (j < 0) continue;
            if (!prevInit[h]) { for (let q = 0; q < 4; q++) prevPose[4 * j + q] = ctx.below.pose[4 * j + q]!; }
            rateLimitJoint(prevPose, out.pose, j, RL);
            leash(st, j, out.pose);
            out.poseWeight[j] = 1;
            out.tone[j] = params.tone;
            out.toneWeight[j] = 1;
          }
          prevInit[h] = 1;
          if (dropT[h]! > dropWait[h]! + dropMove[h]!) {
            // releaseHand, backed off: the arm's commands ease into the frame below, then it is out of the reach
            let v = (dropT[h]! - dropWait[h]! - dropMove[h]!) / DROP_FADE;
            v = v > 1 ? 1 : v;
            const s = v * v * v * (10 + v * (-15 + 6 * v));
            for (let k = 0; k < 4; k++) {
              const j = JOINTS[4 * h + k]!;
              if (j < 0) continue;
              const o = 4 * j;
              for (let q = 0; q < 4; q++) scratch[o + q] = out.pose[o + q]!;
              slerpInto(out.pose, o, scratch, o, ctx.below.pose, o, s);
              out.tone[j] = params.tone + (ctx.below.tone[j]! - params.tone) * s;
            }
            if (v >= 1) { dropped[h] = 1; active[h] = 0; continue; }
          }
          // measured error (chest rest space): contact centre vs actual hand centre
          handContactPoint(rig, side, st, fingerContact ? padOffset[h]! : 0, W_8_11);
          worldToPartRest(rig, st, chestPart, W_8_11, W_11_14);
          let ex = W[0]! - W[11]!, ey = W[1]! - W[12]!, ez = W[2]! - W[13]!;
          const dist = Math.sqrt(ex * ex + ey * ey + ez * ez);
          HRS[3 * h] = W[11]!; HRS[3 * h + 1] = W[12]!; HRS[3 * h + 2] = W[13]!;
          if (stackTop === 1 - h && !stackBack) {
            // the bottom hand of a stack: where it actually is, for the top hand (once it has arrived, and not leaving)
            let ox = 0, oy = 0, oz = 0;
            if (tau >= 1 && dropT[h]! === 0) {
              // (along the surface only: the bottom hand pressed into the skin, followed, drew the top one in after it,
              // pressing harder, 4-6 mm into the bottom hand)
              const en = ex * NR[0]! + ey * NR[1]! + ez * NR[2]!;
              ox = en * NR[0]! - ex; oy = en * NR[1]! - ey; oz = en * NR[2]! - ez;
              const ol = Math.sqrt(ox * ox + oy * oy + oz * oz), k = ol > STACK_FOLLOW ? STACK_FOLLOW / ol : 1;
              ox *= k; oy *= k; oz *= k;
            }
            const a = Math.min(1, STACK_FOLLOW_RATE * dt);
            BO[0] = BO[0]! + (ox - BO[0]!) * a; BO[1] = BO[1]! + (oy - BO[1]!) * a; BO[2] = BO[2]! + (oz - BO[2]!) * a;
          }
          // a hand on the other arm: is the palm on the limb (surface distance of its contact point)?
          let onLimb = false;
          if (ownArm !== 0) { surfaceDistance(rig, st, part, W_8_11, SD4); onLimb = SD4[0]! < LIMB_TOUCH; lastGap[h] = SD4[0]!; }
          else if (part >= 0 && u >= 1 && params.comfort > 0) { surfaceDistance(rig, st, part, W_8_11, SD4); lastGap[h] = SD4[0]!; }
          else lastGap[h] = 0;
          // anti-windup: a hand far from its own command is blocked (contact, collision), not sagging
          const gap = Math.sqrt((res.hand[0]! - W[8]!) ** 2 + (res.hand[1]! - W[9]!) ** 2 + (res.hand[2]! - W[10]!) ** 2);
          LAG[h] = tau < 1 && headRoute[h] ? gap : 0;
          lastDist[h] = dist;
          if (h === stackTop && !stackBack && dropT[h]! === 0 && dropT[1 - h]! === 0 && arriveT[h]! >= 0 && !gotThere[h] && dist > params.tolerance
            && ctx.elapsed - arriveT[h]! >= STACK_WAIT - 1e-9) {
            // the top hand cannot get onto the back of the bottom one: it goes beside it (the bottom hand stays as it is)
            stackBack = true; lay[h] = 0; layT[h] = 0;
            const b = 1 - h;
            slipPlan[b] = 1; keepPlan[b] = 1; arriveT[h] = -1;
            needPlan = true;
          }
          {
            // caught on the way: far behind its command and (in the chest frame) all but still. The path
            // clock waits for it (above), so it would wait for ever: lay the path out again from here, once
            const vx = W[11]! - PH[3 * h]!, vy = W[12]! - PH[3 * h + 1]!, vz = W[13]! - PH[3 * h + 2]!;
            const v = Math.sqrt(vx * vx + vy * vy + vz * vz) / dt;
            PH[3 * h] = W[11]!; PH[3 * h + 1] = W[12]!; PH[3 * h + 2] = W[13]!;
            // (and not still closing in on the target: a slow hand that gains on it is only slow; re-planned, the
            // pelvis front from the left hand arrived 0.9 s later)
            // (only where the clock waits, on a path round the head: elsewhere the path runs on and the hand follows;
            // re-planned there, a presented elbow, supine, came in 0.9 s later)
            if (tau < 1 && headRoute[h] && gap > CAUGHT_GAP && v < CAUGHT_V) { if (LAG[2 + h] === 0) CD[h] = dist; LAG[2 + h] = LAG[2 + h]! + dt; } else LAG[2 + h] = 0;
            if (LAG[2 + h]! >= CAUGHT_TIME - 1e-9 && dist > CD[h]! - CAUGHT_GAIN && replans < MAX_REPLANS) { replans++; needPlan = true; }
          }
          let held = false;
          if (!blocked[h] && unreachableSent[h] && !reached[h] && !outOfReach && ownArm === 0 && gap > BLOCK_GAP) {
            if (dist < BKS[2 * h]! - BLOCK_PROGRESS) { BKS[2 * h] = dist; BKS[2 * h + 1] = 0; }
            else { BKS[2 * h + 1] = BKS[2 * h + 1]! + dt; if (BKS[2 * h + 1]! >= BLOCK_STALL - 1e-9) blocked[h] = 1; }
          } else if (!blocked[h]) { BKS[2 * h] = dist; BKS[2 * h + 1] = 0; }
          if (gap > 0.07) {
            const leak = 1 - 2 * dt;
            corr[3 * h] = corr[3 * h]! * leak; corr[3 * h + 1] = corr[3 * h + 1]! * leak; corr[3 * h + 2] = corr[3 * h + 2]! * leak;
          } else if (tau > 0.7 && params.correction > 0 && dropT[h]! === 0 && PLH[h]! === 0) {
            if (part >= 0 && params.press > 0) {
              // the press sinks the hand a little into the skin (the contact is compliant): that much
              // of the outward error is the press, not sag, and is dropped; a hand short of the
              // surface (outside) is still pulled in, and one sunk deeper is drawn back to it
              const en = ex * NR[0]! + ey * NR[1]! + ez * NR[2]!;
              if (en > 0) { const k = en > SINK ? SINK : en; ex -= k * NR[0]!; ey -= k * NR[1]!; ez -= k * NR[2]!; }
              else if (en > -HOLD_BAND && gap > HOLD_GAP) {
                // on the skin and blocked (the command is well past the hand): pushing harder only winds
                // up and then slips; the hand slides along the surface toward the site instead
                held = true;
                ex -= en * NR[0]!; ey -= en * NR[1]!; ez -= en * NR[2]!;
              }
            }
            // dead band: within CORR_DEADBAND of the site the hand is not pushed on (a pressed hand
            // sticks and then slips; integrating that last bit winds up and hunts round the site)
            const em = Math.sqrt(ex * ex + ey * ey + ez * ez);
            // a hold that got there and drifts off (the palm sliding over the side of a head that rolls under it) is
            // pulled back at DRIFT_GAIN × the gain from HOLD_DRIFT out until it is inside the dead band again (scaled by the
            // band it followed at a third of the gain: 1.7 cm in 0.23 s, ending 2.2 cm off); not one held on the skin
            // and blocked (that only winds up: a hand on the foot wound up 5 cm and stayed 2.5 cm off)
            if (reached[h] && gotThere[h] && em > HOLD_DRIFT && em > emBest[h]! + DRIFT_AWAY && !held) { if (!drifting[h]) DG0[h] = gap; drifting[h] = 1; }
            else if (em < CORR_DEADBAND || held) drifting[h] = 0;
            // (the pull back stops adding once the arm does not follow it, its command DRIFT_GAP further past the hand than
            // when the drift began: a palm on a knee wound up 3.5 cm that way and slipped off; on the side of the head,
            // lying on the back, the hand pushed the head round under it and slid further off)
            if (em < emBest[h]!) emBest[h] = em;
            stuck[h] = drifting[h] && gap > DG0[h]! + DRIFT_GAP ? 1 : 0;
            const db = drifting[h] ? (stuck[h] ? 0 : DRIFT_GAIN) : em > CORR_DEADBAND ? 1 - CORR_DEADBAND / em : 0;
            const k = params.correction * dt * db;
            let cx = corr[3 * h]! + k * ex, cy = corr[3 * h + 1]! + k * ey, cz = corr[3 * h + 2]! + k * ez;
            const cl2 = Math.sqrt(cx * cx + cy * cy + cz * cz);
            if (cl2 > 0.08) { cx *= 0.08 / cl2; cy *= 0.08 / cl2; cz *= 0.08 / cl2; }
            if (held) {
              // hold budget: the press into the target eases back toward HOLD_PUSH
              const cn = cx * NR[0]! + cy * NR[1]! + cz * NR[2]!;
              if (cn < -HOLD_PUSH) { const k = (cn + HOLD_PUSH) * HOLD_EASE * dt; cx -= k * NR[0]!; cy -= k * NR[1]!; cz -= k * NR[2]!; }
            }
            if (lay[h]! > 0 || (stackTop >= 0 && !stackBack && h !== stackTop && !dropped[stackTop])) {
              // stacked hands do not wind up a push into the body: the top hand pressed through the bottom one with it, 7-17
              // mm into the neck (at any press share, even none), and a bottom hand held at its share pushed 5 mm into the
              // chest when the top one let go and its full press came back
              const cn = cx * NR[0]! + cy * NR[1]! + cz * NR[2]!;
              if (cn < 0) { cx -= cn * NR[0]!; cy -= cn * NR[1]!; cz -= cn * NR[2]!; }
            }
            corr[3 * h] = cx; corr[3 * h + 1] = cy; corr[3 * h + 2] = cz;
          }
          if (legsOn && !legHeld && tau >= 1 && dist < LEG_HOLD_DIST) {
            // the hand is on the leg: the leg stops where it is (at its stopping point), so the site
            // the hand holds stops moving under it
            legHeld = true;
            for (let i = 0; i < 5; i++) { const v = LG[3 * i + 1]!; LG[3 * i + 2] = LG[3 * i]! + v * Math.abs(v) / (2 * AL); }
          }
          // a palm on a limb (the other arm) covers a wound a few cm off the exact point: palm-sized tolerance
          const tolH = ownArm === 0 ? params.tolerance : Math.max(params.tolerance, onLimb ? LIMB_TOL_TOUCH : LIMB_TOL);
          // events (not while the hand lifts off for a release)
          if (tau >= 1 && RT[0]! === 0 && dropT[h]! === 0) {
            if (dist < tolH) {
              SLIP[h] = 0;
              nearTime[h] = nearTime[h]! + dt;
              // (declared off at the deadline by the plain tolerance, it reports 'reached' only within that)
              if (!reached[h] && nearTime[h]! >= 0.1 - 1e-9 && !(unreachableSent[h] && ownArm !== 0 && !onLimb && dist > params.tolerance)) {
                reached[h] = 1;
                const e = evReached[h]!;
                e.distance = dist;
                // (out of reach: the hand is at the nearest point toward the target, not on it)
                if (!outOfReach) ctx.emit('reached', e);
              }
            } else {
              nearTime[h] = 0;
              if (reached[h] && dist <= 3 * tolH && slips < MAX_SLIPS) {
                SLIP[h] = SLIP[h]! + dt;
                if (SLIP[h]! >= SLIP_TIME - 1e-9) { slips++; slipPlan[h] = 1; needPlan = true; }
              }
              if (reached[h] && dist > 3 * tolH) {
                reached[h] = 0;
                const e = evLost[h]!;
                e.distance = dist;
                if (!outOfReach) ctx.emit('lost', e);
              }
            }
            // the IK target includes this behaviour's own sag correction and press depth: discount them
            const own = Math.sqrt(corr[3 * h]! * corr[3 * h]! + corr[3 * h + 1]! * corr[3 * h + 1]! + corr[3 * h + 2]! * corr[3 * h + 2]!) + pressDepth;
            if (residual - own > 0.04 || (dist > 0.04 && !reached[h])) {
              // still closing in (only a slow hand; an arm that cannot reach is judged on its own clock)
              if (residual - own <= 0.04 && dist < bestDist[h]! - PROGRESS) { bestDist[h] = dist; badTime[h] = 0; }
              badTime[h] = badTime[h]! + dt;
              if (replans < MAX_REPLANS && badTime[h]! >= 0.4 - 1e-9 && dist > 0.04) {
                // the hand is caught on the way (another part in the way of the real arm, which
                // lags its command): lay the path out again from where the hand actually is, once
                replans++;
                needPlan = true;
              }
              if (params.hand === 'auto' && autoPrefer < 0 && ownArm === 0 && badTime[h]! >= 0.8 - 1e-9) {
                // 'auto': the first hand is blocked (by the body, a limb lain on, a pinned or held
                // arm): the other hand takes over, once
                autoPrefer = 1 - h;
                legsPlanned = false; // the leg posture is searched again for the other hand
                needPlan = true;
              }
              if (badTime[h]! >= 0.3 - 1e-9) {
                if (!unreachableSent[h] && residual - own > 0.04 && !reached[h]) {
                  unreachableSent[h] = 1;
                  const e = evUnreach[h]!;
                  e.residual = residual; e.outOfReach = false;
                  ctx.emit('unreachable', e);
                }
                // the hand's own re-plan comes first: a hand caught or slipped off is laid out again
                // before the legs are asked for (a request that flips on whether it slipped is noise)
                if (!assistSent && targetLeg >= 0 && !legsOn && dist > 0.04 && (residual - own > 0.04 || (replans >= MAX_REPLANS && !needPlan))) {
                  assistSent = true;
                  legAssist(ctx, h);
                  evAssist.residual = dist;
                  ctx.emit('assistNeeded', evAssist);
                  LG[2] = 0; LG[5] = 0; LG[8] = 0; LG[11] = 0; LG[14] = 0; // reported, not applied
                }
              }
            } else {
              badTime[h] = 0;
              bestDist[h] = dist;
            }
          }
          // no silent miss: the hand is judged from its first planned arrival on (a re-plan does not
          // restart this clock); stalled, or still off at the deadline, it reports 'unreachable'
          if (tau >= 1 && arriveT[h]! < 0) arriveT[h] = ctx.elapsed;
          // "got there" = within offLim of the point at some time since the plan (a palm held on the other arm, the
          // injury director's part + offset call: within its palm-sized tolerance; held 4-6 cm off on the limb, the
          // 2 cm rule declared every arm hold unreachable and the director let go). A hand that got there and drifts is held: it reports only 'lost' (and re-plans, see SLIP_TIME);
          // a hand that never got there reports 'unreachable' even after a loose 'reached' (within the tolerance)
          const offLim = ownArm !== 0 && !armSite ? tolH : Math.min(0.5 * tolH, BLOCK_DIST);
          if (dist <= offLim) gotThere[h] = 1;
          if (arriveT[h]! >= 0 && !unreachableSent[h] && !(reached[h] && gotThere[h]) && RT[0]! === 0 && dropT[h]! === 0) {
            if (dist > offLim) {
              if (dist < offBest[h]! - BLOCK_PROGRESS) { offBest[h] = dist; if (!reached[h]) offTime[h] = 0; }
              offTime[h] = offTime[h]! + dt;
              if (offTime[h]! >= (reached[h] ? BLOCK_TIME_REACHED : BLOCK_TIME) - 1e-9 || (!reached[h] && ctx.elapsed - arriveT[h]! >= BLOCK_DEADLINE - 1e-9)) {
                unreachableSent[h] = 1;
                const e = evUnreach[h]!;
                e.residual = dist; e.outOfReach = false;
                ctx.emit('unreachable', e);
              }
            } else { offTime[h] = 0; offBest[h] = dist; }
          }
          // a hand that got there, drifted off and cannot be pulled back (the arm does not follow the pull: a palm on the far
          // knee, lying on the back, held 2.6-2.9 cm off for the last 1.3 s without a word) reports it after BLOCK_TIME
          if (reached[h] && gotThere[h] && stuck[h] && dist > offLim && !unreachableSent[h] && RT[0]! === 0 && dropT[h]! === 0) {
            stuckT[h] = stuckT[h]! + dt;
            if (stuckT[h]! >= BLOCK_TIME - 1e-9) {
              unreachableSent[h] = 1;
              const e = evUnreach[h]!;
              e.residual = dist; e.outOfReach = false;
              ctx.emit('unreachable', e);
            }
          } else stuckT[h] = 0;
          // (at the deadline a hand near the other arm but not on it is judged by the plain tolerance: hovering 5 cm
          // off the back of the shoulder it is not there yet)
          if (!reached[h] && !unreachableSent[h] && RT[0]! === 0 && dropT[h]! === 0 && dist > (ownArm !== 0 && !onLimb ? params.tolerance : tolH) && ctx.elapsed - SC[6]! >= deadline + Math.min(STEPT[0]!, STEP_EXTRA) - 1e-9) {
            // past the deadline from the target's start (the path itself may not have arrived yet)
            unreachableSent[h] = 1;
            const e = evUnreach[h]!;
            e.residual = dist; e.outOfReach = false;
            ctx.emit('unreachable', e);
          }
          if (!reached[h] && dropT[h]! === 0) allReached = false;
        }
        if ((params.finishOnReach && allReached && !finished) || (params.release && !releaseSent)) {
          // release: a hand on the body first lifts off it (REL_LIFT along the surface normal over
          // REL_LIFT_TIME: eased straight from the skin it would be held by friction and then slip free),
          // then this update's commands ease into the frame below and the behaviour succeeds
          finished = true;
          releaseSent = true;
          ctx.emit('releasing');
          if (part >= 0 && (reached[0] || reached[1])) RT[0] = dt; // (a hand that never got there has nothing to lift off)
          else beginRelease(REL, out, ctx.below);
          // shorter leashes while letting go: a lead built up while the arm is held by the body springs it free
          for (let j = 0; j < leashLim.length; j++) leashLim[j] = leashLim[j]! * REL_LEASH;
        } else if (RT[0]! > 0) {
          RT[0] = RT[0]! + dt;
          if (RT[0]! >= REL_LIFT_TIME - 1e-9) { RT[0] = 0; beginRelease(REL, out, ctx.below); }
        }
        return 'running';
      },
    };
  },
});

