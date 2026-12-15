/**
 * Guards the documented public surface: every name below must be exported by src/index.ts (and so by dist/ragdom.js).
 * Adding an export is fine and needs no change here unless it should be guaranteed; removing or renaming one fails this
 * test. Names are grouped by what they are (functions, classes, constants and namespaces).
 */
import { describe, expect, it } from 'vitest';
import * as api from '../src/index.js';
import type {
  World, Character, RigInfo, RigDefinition, WorldOptions, SpawnOptions, ControlFrame, Vec3, Quat, BehaviourDef,
  AnimatedLocomotionOptions, AnimMode, GetUpPoseSource, GaitPoseSource, HandsOptions, GrabTarget, HitInput, InjuryDirectorOptions,
  FallParams, RagdomSimOptions, RagdomEventMap, PhysicsBackend,
} from '../src/index.js';

const FUNCTIONS = [
  'autoDrives', 'normalizeBoneName', 'buildMannequin', 'buildBoneMap', 'distributeSpine',
  'aimSegment', 'anatomicalClassOf', 'appendAssists', 'applyTrunkImpulse', 'armChain', 'arteryAt',
  'assistDroppedCount', 'blendLayer', 'blendPoses', 'buildClip', 'buildRig', 'builtinLibrary', 'canReach',
  'checkParamSpecs', 'clampJointToLimits', 'clampPoseToLimits', 'classifyFeatures', 'classifyParts',
  'clearToNeutral', 'clipDuration', 'closestOnEdge', 'copyFrame', 'copyPose', 'createAnimatedGait',
  'createArmIKResult', 'createAssistBuffer', 'createBehaviourStack', 'createBodyFall', 'createClip',
  'createClipFrame', 'createClipGait', 'createControlFrame', 'createGaitParams', 'createGaitSample',
  'createGaitTracker', 'createGetUpSample', 'createHandPoses', 'createHitReactionDef', 'createHoldPose',
  'createHumanoid', 'createInjuryConditionDef', 'createJoltBackend', 'createLocomotionController', 'createPose',
  'createProceduralGait', 'createProceduralReference', 'createReferenceOutput', 'createRigInfo', 'createRng',
  'createWorld', 'createWorldWith', 'decodeClipPack', 'defaultHumanoid', 'defineBehaviour', 'definePose',
  'describeAnatomy', 'describeBehaviour', 'describeRest', 'enableGetUp', 'enableWalking', 'encodeClipPack',
  'forwardKinematics', 'frameJointCount', 'froude', 'gaitAt', 'getHingeAngle', 'getJointAngles', 'getQuat',
  'getSwingTwist', 'gripCurlForRadius', 'handPoint', 'handsOf', 'headingQuat', 'jointDofs', 'jointWorldPosition',
  'lerpPoseFrame', 'libraryOf', 'limbOf', 'makeFeatures', 'measureFeatures', 'measurePose', 'mirrorClipFrame',
  'mirrorGetUpSource', 'mirrorJointIndex', 'mirrorPose', 'namedPose', 'palmNormal', 'partPointToWorld',
  'partRestDirToWorld', 'partRestRotationDelta', 'partRestToWorld', 'poseDistance', 'predictReleaseTime',
  'projectLegacy', 'projectToSurface', 'recoverFromAir', 'restPose', 'selectGait', 'setAxisAngle', 'setHingeAngle',
  'setIdentity', 'setJointAngles', 'setJointDofs', 'setPoseIdentity', 'setQuat', 'setSwingTwist', 'setToRest',
  'siteFor', 'solveArmIK', 'solveArmIKInto', 'spineSplitOf', 'startDescent', 'startFall', 'stopBodyLayers',
  'surfaceDistance', 'sweepClip', 'trunkPartNames', 'tryCatch', 'validateAnatomy', 'validateParams',
  'validateRigDefinition', 'worldDirToPartRest', 'worldToPartRest', 'writePose', 'zoneOf',
];

const CLASSES = [
  'SkeletonFit',
  'AirborneStage', 'AnimPoseSolver', 'AnimatedGetUp', 'AnimatedLocomotion', 'BodyFall', 'CharacterController',
  'ClipSampler', 'EdgeRegistry', 'Envelope', 'FingerPose', 'FixedStepper', 'GetUpPlayer', 'GetUpSelector',
  'GripBudget', 'Hands', 'Hysteresis', 'InjuryBodyState', 'InjuryDirector', 'InjuryModel', 'KeyframeClip',
  'LowPass', 'MoveReactions', 'RagdomCharacter', 'RagdomEmitter', 'RagdomGetUp', 'RagdomSim', 'RagdomWalker',
  'SmoothNoise', 'SpringSmoother', 'SpringSmoother3', 'Timer',
];

const VALUES = [
  'BONE_TABLES',
  'AIR_FLIGHT', 'AIR_LAND', 'ANATOMY', 'ANIMATED_GETUP_PARAMS', 'ANIM_LAYER_ID', 'ANIM_PARAMS', 'ARTERIES',
  'BALANCE_FADE', 'BALANCE_PARAMS', 'BLEED_CLASSES', 'BODY_MASS', 'BODY_SITES', 'BODY_SITE_NAMES', 'BUILTIN_CLIPS',
  'CMD_FACING', 'CMD_GAIT', 'CMD_VX', 'CMD_VZ', 'CONTACT_FOOT_L', 'CONTACT_FOOT_R', 'CONTACT_HAND_L',
  'CONTACT_HAND_R', 'CONTACT_KNEE_L', 'CONTACT_KNEE_R', 'CONTACT_NAMES', 'DAMAGE_TYPES', 'DEFAULT_FADE_IN',
  'DEFAULT_FADE_OUT', 'FALL_CLASSES', 'FALL_FADE_IN', 'FALL_PARAMS', 'FALL_PRIORITY', 'FINGER_COUNT',
  'FINGER_NAMES', 'FINGER_STATES', 'FIXED_DT', 'GAIT_AUTO', 'GAIT_JOG_CMD', 'GAIT_RUN', 'GAIT_RUN_CMD',
  'GAIT_WALK', 'GAIT_WALK_CMD', 'GETUP_PLAYER_PARAMS', 'GETUP_POSES', 'GRAVITY', 'GRIP_DEFAULTS', 'HAND_STATES',
  'HIT_KINDS', 'HUMANOID', 'IMPAIRED_FADE_IN', 'INJURY_DEFAULTS', 'INJURY_REACTION_SLOTS', 'INJURY_STAGES',
  'JOG_TO_RUN_LABEL', 'JOINT_SLOTS', 'JOINT_SLOT_RIG', 'KIND_SPECS', 'LIBRARY', 'LIMB_ARM_L', 'LIMB_ARM_R',
  'LIMB_LEG_L', 'LIMB_LEG_R', 'LIMB_NAMES', 'LOCOMOTION_PARAMS', 'MOVE_REACT_PARAMS', 'PHASE_DOUBLE',
  'PHASE_FLIGHT', 'PHASE_IMPACT', 'PHASE_LOST', 'PHASE_PROTECT', 'PHASE_REST', 'PHASE_ROLL', 'PHASE_SETTLE',
  'PHASE_SWING', 'POSE_NAMES', 'POSE_SPECS', 'POSE_STRIDE', 'PRIORITY', 'RECOVER_FADE', 'RUN_TO_WALK',
  'STAGE_DEAD', 'STAGE_DOWNED', 'STAGE_HEALTHY', 'STAGE_SINKING', 'STAGE_UNCONSCIOUS', 'STAGE_WEAKENING',
  'STAGE_WOUNDED', 'STATE_STRIDE', 'STATURE', 'TONE_MAX', 'TRACK_LAYER_ID', 'TRACK_PARAMS', 'UAL1', 'UAL1_NAMES',
  'WALK_TO_RUN', 'ZONES', 'ZONE_JOINTS', 'ZONE_SPECS', 'armBrace', 'armReach', 'armsCounterbalance', 'bodyBalance',
  'bodyBalanceB', 'bodyFall', 'breathe', 'fallPoses', 'flinch', 'headLook', 'holdPose', 'limp', 'relax',
];

describe('public API (src/index.ts)', () => {
  it.each(FUNCTIONS)('exports the function %s', (name) => {
    expect(typeof (api as Record<string, unknown>)[name]).toBe('function');
  });
  it.each(CLASSES)('exports the class %s', (name) => {
    expect(typeof (api as Record<string, unknown>)[name]).toBe('function');
  });
  it.each(VALUES)('exports %s', (name) => {
    expect((api as Record<string, unknown>)[name]).toBeDefined();
  });

  it('exports what a host that has no bundler used to import by deep path', () => {
    // createWorld, FIXED_DT, POSE_STRIDE, STATE_STRIDE, AnimatedLocomotion, createClipGait, createAnimatedGait, AnimatedGetUp,
    // InjuryDirector, HUMANOID, zoneOf
    for (const name of ['createWorld', 'FIXED_DT', 'POSE_STRIDE', 'STATE_STRIDE', 'AnimatedLocomotion', 'createClipGait',
      'createAnimatedGait', 'AnimatedGetUp', 'InjuryDirector', 'HUMANOID', 'zoneOf']) {
      expect((api as Record<string, unknown>)[name], name).toBeDefined();
    }
  });

  it('exports the falls and hands entries', () => {
    for (const name of ['startFall', 'startDescent', 'recoverFromAir', 'AirborneStage', 'bodyFall', 'Hands', 'handsOf', 'tryCatch', 'EdgeRegistry']) {
      expect((api as Record<string, unknown>)[name], name).toBeDefined();
    }
  });

  it('has the documented numbers', () => {
    expect(api.FIXED_DT).toBeCloseTo(1 / 60, 12);
    expect(api.POSE_STRIDE).toBe(7);
    expect(api.STATE_STRIDE).toBe(13);
    expect(api.HUMANOID.parts.length).toBe(19);
  });

  it('exports the types a host names (compile-time only)', () => {
    // A type import that does not exist fails the typecheck; this only keeps the imports used.
    type Used = [World, Character, RigInfo, RigDefinition, WorldOptions, SpawnOptions, ControlFrame, Vec3, Quat, BehaviourDef<never>,
      AnimatedLocomotionOptions, AnimMode, GetUpPoseSource, GaitPoseSource, HandsOptions, GrabTarget, HitInput,
      InjuryDirectorOptions, FallParams, RagdomSimOptions, RagdomEventMap, PhysicsBackend];
    const probe: Used | undefined = undefined;
    expect(probe).toBeUndefined();
  });
});
