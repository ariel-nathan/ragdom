/**
 * Behaviour framework public API. Behaviour authors: start with AUTHORING.md.
 */
export * from './types.js';
export {
  createControlFrame, createAssistBuffer, clearToNeutral, setToRest, blendLayer, copyFrame, appendAssists,
  assistDroppedCount, frameJointCount, type CountingAssistBuffer,
} from './controlFrame.js';
export {
  createBehaviourStack, DEFAULT_FADE_IN, DEFAULT_FADE_OUT, type StackOptions, type LiveLayerHandle, type LiveBehaviourStack,
} from './stack.js';
export {
  defineBehaviour, validateParams, describeBehaviour, checkParamSpecs,
  type InferParam, type InferParams, type BehaviourDeclaration, type ParamValue, type ParamClamp,
  type ValidatedParams, type ParamDescription, type BehaviourDescription,
} from './params.js';
export {
  createPose, setPoseIdentity, setIdentity, setQuat, getQuat, setAxisAngle,
  setHingeAngle, getHingeAngle, setSwingTwist, getSwingTwist, aimSegment,
  clampJointToLimits, clampPoseToLimits, mirrorPose, mirrorJointIndex, blendPoses, copyPose, poseDistance,
  definePose, writePose,
  type SwingTwistAngles, type PoseDistance, type SwingTwistDeg, type AimDeg, type JointSpec, type PoseSpec,
  type DefinePoseOptions, type CheckedPoseSpec, type HumanoidPoseSpec, type HumanoidJointKey,
} from './pose.js';
export {
  setJointAngles, setJointDofs, getJointAngles, jointDofs, anatomicalClassOf, describeAnatomy, validateAnatomy, ANATOMY,
  type AnatomicalClass, type AnatomicalDof, type DofsOf, type JointAngles, type JointAnglesOut, type AnatomicalDeg,
  type AnatomyMapping, type SpineJointName,
} from './anatomy.js';
export { POSE_SPECS, POSE_NAMES, namedPose, type PoseName } from './poses.js';
export { forwardKinematics, jointWorldPosition } from './kinematics.js';
export {
  SpringSmoother, SpringSmoother3, LowPass, Envelope, Timer, Hysteresis, SmoothNoise, type EnvelopePhase,
} from './signals.js';
export { holdPose, createHoldPose, relax, limp, armReach, headLook, flinch, armsCounterbalance, breathe, LIBRARY, type HoldPoseFactoryOptions } from './library/index.js';
export { createRng } from '../core/rng.js';

export { partRestRotationDelta, worldToPartRest, partRestToWorld, worldDirToPartRest, partRestDirToWorld, partPointToWorld } from './bodyFrame.js';
export { BODY_SITES, BODY_SITE_NAMES, projectLegacy, projectToSurface, siteFor, surfaceDistance, type BodySite } from './bodySurface.js';
export {
  armChain, solveArmIK, solveArmIKInto, canReach, handPoint, palmNormal, createArmIKResult,
  type ArmSide, type ArmIKOptions, type ArmIKResult, type ArmChain,
} from './ik/arm.js';
