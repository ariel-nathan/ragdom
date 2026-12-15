/** Animated locomotion (kinematic animation with a physical take-over); see animatedLocomotion.ts. */
export { AnimatedLocomotion, ANIM_LAYER_ID, type AnimEvent, type AnimMode, type AnimatedLocomotionOptions, type AnimHitGrade, type ShadowContactPolicy, type TakeoverReason } from './animatedLocomotion.js';
export { createExternalPoseSource, type DeriveRule, type ExternalPoseOptions, type ExternalPoseSource } from './externalPose.js';
export { MoveReactions, MOVE_REACT_PARAMS, type MoveReactParams } from './moveReact.js';
export { createAnimatedGait, type AnimatedGaitOptions, type AnimatedGaitSource } from './animatedGait.js';
export { AnimPoseSolver, type GroundQuery } from './animPose.js';
export { ANIM_PARAMS, type AnimParams } from './params.js';
export { createClipGait, UAL1_NAMES, type ClipGaitNames, type ClipGaitOptions, type ClipGaitSource } from './clipGait.js';
export { ClipSampler, clipDuration, createClip, createClipFrame, decodeClipPack, encodeClipPack, mirrorClipFrame, type ClipData, type ClipFrame, type ClipPackData } from './clip.js';
export { UAL1 } from './clips/ual1.js';
