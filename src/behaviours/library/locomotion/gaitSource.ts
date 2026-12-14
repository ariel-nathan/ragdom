/**
 * Gait pose source: the kinematic reference the tracked gait (tracker.ts) follows above the physical walker's speed
 * range. A source is anything that can be sampled once per physics step for a full-body pose: the built-in
 * procedural walk / jog cycle (proceduralGait.ts) or a host-supplied animation (a blend of walk / jog clips sampled at
 * the step's time and retargeted to the rig's joints). The tracker never asks a source where the body IS: it only reads
 * what the clip would do, and the physical body follows it with stiff muscles, its feet re-anchored where they really
 * land (the clip's root motion is not applied; the body moves by its own contacts).
 *
 * Contract (per step, allocation-free on the implementer's side):
 *  - `sample(time, out)`: time in seconds, monotonically non-decreasing between resets (the tracker may run it slower
 *    than real time while it waits for a late touchdown).
 *  - `out.pose`: joint deltas for every joint (pose convention of rig/types.ts, 4 floats per joint, identity = rest),
 *    the legs included: the tracker reads the foot trajectories from the pose by forward kinematics.
 *  - `out.weight`: 0..1 per joint (0 = no opinion: the tracker keeps its own target).
 *  - `out.rootVelocity`: the clip's root motion (m/s, heading frame: x = left, y = up, z = forward).
 *  - `out.yawRate`: the clip's turning rate (rad/s, + toward +X).
 *  - `out.pelvisRotation`: pelvis orientation relative to the heading frame (xyzw; identity = upright, facing +Z).
 *  - `out.contact`: 1 when the clip has that foot (left, right) down; the tracker's stance logic follows it.
 *  - `out.phase`: stride phase 0..1 (0 = left touchdown), informative.
 *  - `out.pelvisPosition` (optional, read by the animated mode only, see animated/animatedLocomotion.ts): the clip's pelvis
 *    centre of mass in the heading frame (x left, z forward relative to the root, y = height above the ground under the
 *    root). NaN y = not given: the animated mode then puts the lower stance foot of the clip on the ground.
 * Optional steering (`setCommand`): the tracker passes the commanded speed and turn rate (a clip blend uses them as
 * its blend parameters; a fixed clip ignores them). `reset(phase, speed)`: start at that stride phase and speed.
 */
import type { PoseArray, RigInfo } from '../../../rig/types.js';

export interface GaitSample {
  readonly pose: PoseArray;
  readonly weight: Float32Array;
  /** m/s, heading frame (x left, y up, z forward). */
  readonly rootVelocity: Float64Array;
  yawRate: number;
  /** xyzw, relative to the heading frame. */
  readonly pelvisRotation: Float64Array;
  /** Left, right: 1 = foot down in the clip. */
  readonly contact: Float64Array;
  phase: number;
  /** Optional: pelvis COM position (m, heading frame; y = height above the ground). NaN = not given. */
  readonly pelvisPosition?: Float64Array;
}

export interface GaitPoseSource {
  sample(time: number, out: GaitSample): void;
  setCommand?(speed: number, turnRate: number): void;
  reset?(phase: number, speed: number): void;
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
  };
  s.yawRate = 0; s.phase = 0;
  return s;
}
