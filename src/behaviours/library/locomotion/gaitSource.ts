/**
 * Gait pose source: the kinematic reference a body follows. Two consumers read it once per physics step:
 *  - the tracked gait (tracker.ts), above the physical walker's speed range: the physical body follows the pose with stiff
 *    muscles, its feet re-anchored where they really land (the source's root motion is not applied);
 *  - the animated mode (animated/animatedLocomotion.ts + animated/animPose.ts): the body is kinematic and placed on the
 *    pose exactly, the root moved by the source's root motion (or put where `anchor` says).
 * A source is anything that can be sampled for a full-body pose: the built-in procedural walk / jog cycle
 * (proceduralGait.ts), the stand / start / stop wrapper around it (animated/animatedGait.ts), a blend of clips
 * (animated/clipGait.ts), or the pose a host draws with its own skeleton (animated/externalPose.ts).
 *
 * FRAMES AND UNITS (SI: metres, seconds, radians; quaternions x, y, z, w)
 *  - World: +Y up. Heading h (rad) is a yaw about +Y; h = 0 faces +Z and a positive h turns toward +X.
 *  - Heading frame: the world frame turned by the root's heading, origin at the root on the ground: x = the character's
 *    left, y = up, z = forward. A vector v given in the heading frame is R(h)·v in the world.
 *  - Root: the point on the ground under the character the animated mode moves with the root motion (animPose.ts
 *    `solver.root` = world x, z, heading). It is not a body part; the pelvis is placed relative to it.
 *
 * THE POSE CONVENTION (rig/types.ts): `pose` holds one quaternion D_j per joint j ("joint delta"), identity = the rest
 * pose (standing, arms hanging). Joint j joins part c = rig.jointChild[j] to its parent p = rig.partParent[c]. With world
 * rotations R and rest world rotations R0 (rig.partRestRotation):  R_c = R_p · R0_p⁻¹ · D_j · R0_c,  i.e.
 * D_j = R0_p · R_p⁻¹ · R_c · R0_c⁻¹. Written with rest-relative world rotations W = R · R0⁻¹ (identity for every part in
 * the rest pose at heading 0) this is simply D_j = W_p⁻¹ · W_c.
 *
 * CONTRACT (per step; the implementer allocates nothing):
 *  - `sample(time, out)`: time in seconds, monotonically non-decreasing between resets; it is the consumer's own clock,
 *    not world time (the tracker may run it slower than real time while it waits for a late touchdown, the animated
 *    mode's limp runs it unevenly). A source that follows something outside (externalPose.ts) may ignore it.
 *  - Every field of `out` described below is written on every sample (optional fields: write NaN for "not given").
 * Optional steering (`setCommand`): the consumer passes the commanded forward speed (m/s) and turn rate (rad/s, + toward
 * +X); a clip blend uses them as its blend parameters, a fixed clip or a host-driven source ignores them.
 * `reset(phase, speed)`: start at that stride phase and speed (the animated mode calls reset(0, 0) whenever it enters
 * the animation from a standing body; a host-driven source keeps its history).
 */
import type { PoseArray, RigInfo } from '../../../rig/types.js';

export interface GaitSample {
  /** Joint deltas, 4 floats per joint, pose convention above. The legs included: the tracker reads the foot trajectories
   *  from the pose by forward kinematics, the animated mode the clip's feet. */
  readonly pose: PoseArray;
  /** 0..1 per joint. The tracker: 0 = no opinion (it keeps its own target). The animated mode: > 0 = use the pose's
   *  joint, 0 = the joint at rest (identity). */
  readonly weight: Float32Array;
  /** The source's root motion (m/s), heading frame (x left, y up (ignored), z forward). The animated mode integrates it
   *  into the root unless `anchor` is given; the tracker uses it as the speed the clip walks at. */
  readonly rootVelocity: Float64Array;
  /** The source's turning rate (rad/s, + toward +X), integrated into the heading unless `anchor` is given. */
  yawRate: number;
  /** World rotation of the pelvis (the absolute body rotation, rig.partRestRotation included) relative to the heading
   *  frame: R_pelvis = R(h) · pelvisRotation. Identity = upright, facing +Z in the heading frame. */
  readonly pelvisRotation: Float64Array;
  /** Per foot (left, right): 1 = the source has that foot down, 0 = in the air (values > 0.5 count as down).
   *  The tracker's stance logic follows it. The animated mode PLANTS a foot (locks its sole contact point and yaw in
   *  the world, the leg by IK from the pelvis) when the flag is set AND the clip's lowest sole corner is within 8 mm of
   *  the clip's ground; a foot released while its flag stays set (the leg could not reach) is not re-planted before the
   *  flag drops and rises again. With a source whose `plantFeet` is false nothing is planted; the flags are then only
   *  read as information (the limp's stance tracking, `solver.planted`). */
  readonly contact: Float64Array;
  /** Stride phase 0..1 (0 = left touchdown), informative (the limp times its stance with it). */
  phase: number;
  /**
   * Optional (read by the animated mode only): the pelvis centre of mass (= the pelvis body origin), heading frame,
   * relative to the root: x left and z forward of it, y = height above the root's ground. The root's ground is
   * `anchor[1]` when the anchor gives it, else the animated mode's own ground reference (the filtered ground under the
   * feet). NaN in y = not given: the animated mode then puts the lower stance foot of the clip on the ground (the
   * pelvis follows from the pose).
   */
  readonly pelvisPosition?: Float64Array;
  /**
   * Optional (read by the animated mode only): an absolute root, for a source that knows where the character is in the
   * world (a host's own animation): [world x, ground y, world z, heading]. When x is not NaN the animated mode puts the
   * root there instead of integrating rootVelocity / yawRate (no drift); when y is not NaN as well, it is the ground
   * height pelvisPosition.y is measured from (so pelvisPosition = (0, y_pelvis_world − anchor y, 0) with the anchor at
   * the pelvis' x, z puts the pelvis exactly at a world point). All NaN = not given.
   */
  readonly anchor?: Float64Array;
}

export interface GaitPoseSource {
  sample(time: number, out: GaitSample): void;
  setCommand?(speed: number, turnRate: number): void;
  reset?(phase: number, speed: number): void;
  /**
   * Optional (animated mode): false = the animated mode does not plant feet or solve the legs; every joint is taken
   * from the pose and the pelvis from pelvisPosition / anchor, so the kinematic body is exactly the source's pose
   * (a host's own animation, whose walk already keeps its feet on its ground). Absent or true = planting and leg IK.
   */
  readonly plantFeet?: boolean;
  /**
   * Optional (animated mode): true once after the source jumped (a teleport): the animated mode then places the
   * kinematic bodies at the new pose without moving them there (no one-step velocity across the jump) and shifts its
   * planted feet and ground reference with the root. Reading it clears it.
   */
  takeDiscontinuity?(): boolean;
}

export function createGaitSample(rig: RigInfo): GaitSample {
  const J = rig.jointCount;
  const pose = new Float32Array(4 * J);
  for (let j = 0; j < J; j++) pose[4 * j + 3] = 1;
  // scalar fields start as non-integers so V8 gives them a double representation (no boxing per write)
  const s: GaitSample = {
    pose, weight: new Float32Array(J), rootVelocity: new Float64Array(3), yawRate: 0.5,
    pelvisRotation: Float64Array.of(0, 0, 0, 1), contact: Float64Array.of(1, 1), phase: 0.5,
    pelvisPosition: Float64Array.of(Number.NaN, Number.NaN, Number.NaN),
    anchor: Float64Array.of(Number.NaN, Number.NaN, Number.NaN, Number.NaN),
  };
  s.yawRate = 0; s.phase = 0;
  return s;
}
