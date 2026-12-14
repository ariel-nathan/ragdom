/**
 * Reference-pose plug-in: where the LOOK of the gait comes from.
 *
 * The locomotion controller owns what physics needs: where each foot lands and when (capture-point foot placement),
 * the stance-leg support force, and the swing foot's path to its foothold. Everything else about the pose (trunk lean
 * and twist, arm swing, how much the knee folds in swing, head carriage) is asked of a `LocomotionReference` once per
 * step. The built-in `createProceduralReference` generates it from the gait phase; a host with walk / jog / run clips
 * for the standard skeleton implements the same interface by sampling its blended clip at the controller's phase
 * (retargeted to the rig's joints) and gets the look of its clips while the body stays physically simulated.
 *
 * Contract (per step, allocation-free on the implementer's side):
 *  - input: the controller's gait state (phase, speed, gait, heading, turn rate, lean, which foot is in stance).
 *    `phase` runs 0 → 1 over a STRIDE (two steps): 0 = left touchdown, 0.5 = right touchdown.
 *  - output: `pose` (joint deltas, pose convention of rig/types.ts, 4 floats per joint) and `weight` (0..1 per
 *    joint, 0 = no opinion). The controller blends the reference into the upper body (spine, neck, head, arms) with
 *    the given weights and its own tones (compliant: the arms and trunk still react to the body's motion), uses
 *    the reference's knee and hip flexion of the SWING leg only as a shape bias, and always overrides the stance leg
 *    and the swing foot's position (the foothold is the balance decision).
 *  - optional hints: `rootVelocity` (m/s in the character's heading frame: x = left, z = forward) is what the clip's
 *    root motion would do; the host may feed it back as the desired velocity so feet match the clip's stride.
 *    `contact[0..1]` (left, right; 1 = the clip has that foot down) is informative (the controller's own timing
 *    decides touchdown).
 */
import type { PoseArray, RigInfo } from '../../../rig/types.js';
import { writeJointDofs } from '../../anatomy.js';

export interface ReferenceInput {
  /** Stride phase 0..1 (0 = left touchdown, 0.5 = right touchdown). */
  phase: number;
  /** Actual horizontal speed (m/s) and commanded speed. */
  speed: number;
  commandSpeed: number;
  /** 0 walk, 1 run (GAIT_WALK / GAIT_RUN). */
  gait: number;
  /** Heading (rad, 0 = +Z, positive toward +X) and its rate (rad/s). */
  heading: number;
  turnRate: number;
  /** Trunk forward lean the controller wants (rad). */
  lean: number;
  /** Side lean into a turn (rad, + = toward the character's left). */
  bank: number;
  /** 0 = left foot supports, 1 = right, -1 = both (double support) or none (flight). */
  stance: number;
  /** Fore-aft distance of the right foot ahead of the left foot along the heading (m). */
  footSplit: number;
  /** Seconds. */
  time: number;
  dt: number;
}

export interface ReferenceOutput {
  readonly pose: PoseArray;
  readonly weight: Float32Array;
  /** Optional root-motion hint (m/s, heading frame: x = left, z = forward). */
  readonly rootVelocity: Float64Array;
  /** Optional contact hint per foot (left, right), 0..1. */
  readonly contact: Float64Array;
}

export interface LocomotionReference {
  /** Called once per controller step. Write `out.pose` / `out.weight` for the joints you have an opinion on. */
  sample(input: ReferenceInput, out: ReferenceOutput): void;
}

export function createReferenceOutput(rig: RigInfo): ReferenceOutput {
  const J = rig.jointCount;
  const pose = new Float32Array(4 * J);
  for (let j = 0; j < J; j++) pose[4 * j + 3] = 1;
  return { pose, weight: new Float32Array(J), rootVelocity: new Float64Array(3), contact: new Float64Array(2) };
}

/**
 * The built-in reference: relaxed arms that swing against the legs (amplitude from the fore-aft split of the feet,
 * as in human walking where the arm swing follows the opposite leg), elbows bending more as speed rises (≈ 20° walking,
 * ≈ 90° running), a little thoracic counter-rotation against the pelvis, the head kept level.
 */
export function createProceduralReference(rig: RigInfo, options: { armSwing?: () => number } = {}): LocomotionReference {
  const shL = rig.jointIndex('shoulder_l'), shR = rig.jointIndex('shoulder_r');
  const elL = rig.jointIndex('elbow_l'), elR = rig.jointIndex('elbow_r');
  const clL = rig.jointIndex('clavicle_l'), clR = rig.jointIndex('clavicle_r');
  const wrL = rig.jointIndex('wrist_l'), wrR = rig.jointIndex('wrist_r');
  const lumbar = rig.jointIndex('lumbar'), thoracic = rig.jointIndex('thoracic');
  const neck = rig.jointIndex('neck'), head = rig.jointIndex('head');
  const d3 = new Float64Array(3), d1 = new Float64Array(1);
  const swingScale = options.armSwing;
  return {
    sample(i, out) {
      const p = out.pose, w = out.weight;
      const run = i.gait === 1 ? 1 : 0;
      const amp = (swingScale ? swingScale() : 1) * (run ? 0.9 : 0.75);
      // arm forward with the OPPOSITE leg: left arm forward when the right foot is ahead
      const a = Math.max(-0.6, Math.min(0.6, amp * i.footSplit));
      const elbow = 0.3 + (run ? 1.1 : 0.15 * Math.min(i.speed, 2));
      d3[0] = 0.07 + a; d3[1] = 0.14; d3[2] = 0; writeJointDofs(rig, p, shL, d3);
      d3[0] = 0.07 - a; writeJointDofs(rig, p, shR, d3);
      d1[0] = elbow + Math.max(0, a) * 0.5; writeJointDofs(rig, p, elL, d1);
      d1[0] = elbow + Math.max(0, -a) * 0.5; writeJointDofs(rig, p, elR, d1);
      d3[0] = -0.03; d3[1] = 0; d3[2] = 0; writeJointDofs(rig, p, clL, d3); writeJointDofs(rig, p, clR, d3);
      d3[0] = 0.09; d3[1] = 0; d3[2] = 0; writeJointDofs(rig, p, wrL, d3); writeJointDofs(rig, p, wrR, d3);
      w[shL] = 1; w[shR] = 1; w[elL] = 1; w[elR] = 1; w[clL] = 1; w[clR] = 1; w[wrL] = 1; w[wrR] = 1;
      // trunk: lean shared over lumbar / thoracic is done by the pelvis; the thorax twists against the stride a little
      const tw = Math.max(-0.12, Math.min(0.12, -0.12 * i.footSplit));
      d3[0] = 0.25 * i.lean; d3[1] = 0.5 * i.bank; d3[2] = 0.5 * tw; writeJointDofs(rig, p, lumbar, d3);
      d3[0] = 0.15 * i.lean; d3[1] = 0.5 * i.bank; d3[2] = 0.5 * tw; writeJointDofs(rig, p, thoracic, d3);
      w[lumbar] = 1; w[thoracic] = 1;
      // head level: undo the lean
      d3[0] = -0.6 * i.lean; d3[1] = -0.5 * i.bank; d3[2] = -0.4 * tw; writeJointDofs(rig, p, neck, d3);
      d3[0] = -0.4 * i.lean; d3[1] = -0.3 * i.bank; d3[2] = -0.3 * tw; writeJointDofs(rig, p, head, d3);
      w[neck] = 1; w[head] = 1;
    },
  };
}
