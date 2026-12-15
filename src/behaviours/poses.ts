/**
 * A small library of hand-authored poses in the ANATOMICAL form (degrees; see
 * anatomy.ts for the vocabulary). Symmetric keys such as `hip` set both sides
 * with the same anatomical angles. Joint names follow the reference humanoid
 * (lumbar, thoracic, neck, head, clavicle_*, shoulder_*, elbow_*, wrist_*,
 * hip_*, knee_*, ankle_*). Every pose is inside the PHYSICS limits (checked by
 * definePose, which throws otherwise) and validated on the real simulation in
 * tests/integration/behaviours.
 */
import type { PoseArray, RigInfo } from '../rig/types.js';
import { definePose, type HumanoidPoseSpec, type PoseSpec } from './pose.js';

export const POSE_SPECS = {
  /** Standing rest pose (identity everywhere). */
  rest: {},
  /**
   * Arms straight out to the sides at shoulder height, palms down. Aimed (not `abduction: 90`): the rest arm hangs a few
   * degrees abducted, so a 90 degree abduction from rest would lift the hands above the shoulders.
   */
  tPose: {
    shoulder: { aim: [1, 0, 0] },
  },
  /**
   * Athletic ready crouch with the pelvis level: hips 19° and knees 38° flexed,
   * ankles 19° dorsiflexed so the shins and thighs make equal angles; the
   * ankles stay under the hips and the feet stay flat. Slight forward trunk lean.
   */
  crouch: {
    hip: { flexion: 19 },
    knee: { flexion: 38 },
    ankle: { dorsiflexion: 19 },
    lumbar: { flexion: 8 },
  },
  /** Protective foetal curl: knees to chest, trunk and neck flexed, arms tucked. */
  foetal: {
    hip: { flexion: 110 },
    knee: { flexion: 130 },
    ankle: { dorsiflexion: -30 },
    lumbar: { flexion: 20 },
    thoracic: { flexion: 18 },
    neck: { flexion: 40 },
    head: { flexion: 30 },
    // no adduction: with the shoulder joints 0.38 m apart an adducted upper arm goes into the chest (this keeps ~5 mm)
    shoulder: { flexion: 80, abduction: 0 },
    elbow: { flexion: 130 },
    wrist: { flexion: 40 },
  },
  /**
   * Both arms raised forward and up above the head. The shoulder's physics limit
   * (range-centred swing-twist frame) only reaches ~107° of PURE flexion; going
   * overhead needs internal rotation of the humerus (as in real shoulders), so
   * this pose is flexion 160°, abduction 10°, internal rotation 45°.
   */
  armsOverhead: {
    shoulder: { flexion: 160, abduction: 10, rotation: 45 },
  },
} as const satisfies Readonly<Record<string, HumanoidPoseSpec>>;

export type PoseName = keyof typeof POSE_SPECS;
export const POSE_NAMES = Object.keys(POSE_SPECS) as readonly PoseName[];

/** Build a library pose for a rig (allocates; call at creation time). Unknown names throw. */
export function namedPose(rig: RigInfo, name: PoseName): PoseArray {
  const spec: PoseSpec | undefined = (POSE_SPECS as Readonly<Record<string, PoseSpec>>)[name];
  if (!spec) throw new RangeError(`unknown pose '${String(name)}'. Valid: ${POSE_NAMES.join(', ')}`);
  return definePose(rig, spec);
}
