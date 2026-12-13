/**
 * holdPose — hold a fixed pose at a given tone. Reference behaviour: the
 * smallest complete example of the framework (params, create, update).
 *
 *   stack.start(holdPose, { pose: 'crouch', tone: 1.5 }, { regions: ['leg_l', 'leg_r'] });
 *
 * For a pose that is not in the library, make a dedicated definition:
 *
 *   const holdGuard = createHoldPose({ id: 'holdGuard', pose: definePose(rig, { elbow: 110 }) });
 *   stack.start(holdGuard, { tone: 2 });
 */
import type { PoseArray, RigInfo } from '../../rig/types.js';
import { TONE_MAX, type Behaviour, type BehaviourDef } from '../types.js';
import { defineBehaviour } from '../params.js';
import { definePose, type PoseSpec } from '../pose.js';
import { namedPose, POSE_NAMES, type PoseName } from '../poses.js';

/** Writes `pose` + `tone` with weight 1 on every joint; never finishes. */
function holdBehaviour(pose: PoseArray, tone: number): Behaviour {
  return {
    update(ctx) {
      const out = ctx.out;
      out.pose.set(pose);
      out.poseWeight.fill(1);
      out.tone.fill(tone);
      out.toneWeight.fill(1);
      return 'running';
    },
  };
}

export const holdPose = defineBehaviour({
  id: 'holdPose',
  doc: 'Hold a library pose at a fixed muscle tone (pose and tone weight 1 on every joint in the layer). Runs until stopped.',
  params: {
    pose: { default: 'rest', options: POSE_NAMES as readonly PoseName[], doc: 'Library pose to hold (see poses.ts).' },
    tone: { default: 1, min: 0, max: TONE_MAX, unit: '× nominal stiffness', doc: 'Muscle tone while holding.' },
  },
  create(params, rig) {
    return holdBehaviour(namedPose(rig, params.pose), params.tone);
  },
});

export interface HoldPoseFactoryOptions {
  /** Behaviour id (must be unique among your definitions). Default 'holdPose.custom'. */
  readonly id?: string;
  readonly doc?: string;
  /** The pose: a PoseArray (copied at create time), a PoseSpec in degrees, or a function of the rig. */
  readonly pose: PoseArray | PoseSpec | ((rig: RigInfo) => PoseArray);
}

/** Make a holdPose definition for an externally supplied pose. Its only param is `tone`. */
export function createHoldPose(options: HoldPoseFactoryOptions): BehaviourDef<{ tone: number }> {
  const source = options.pose;
  return defineBehaviour({
    id: options.id ?? 'holdPose.custom',
    doc: options.doc ?? 'Hold an externally supplied pose at a fixed muscle tone.',
    params: {
      tone: { default: 1, min: 0, max: TONE_MAX, unit: '× nominal stiffness', doc: 'Muscle tone while holding.' },
    },
    create(params, rig) {
      let pose: PoseArray;
      if (typeof source === 'function') pose = source(rig);
      else if (source instanceof Float32Array) pose = source;
      else pose = definePose(rig, source);
      if (pose.length !== rig.jointCount * 4) {
        throw new RangeError(`createHoldPose: pose has length ${pose.length}, expected ${rig.jointCount * 4}`);
      }
      return holdBehaviour(Float32Array.from(pose), params.tone);
    },
  });
}
