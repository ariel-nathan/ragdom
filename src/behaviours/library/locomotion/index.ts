/**
 * Locomotion (character controller): walk / jog / run on top of the physically simulated humanoid.
 *
 * Host API: `CharacterController` (characterController.ts) — setVelocity / setFacing / setGait each frame, update()
 * after each world step, `state` and `events` (footstep, gaitChanged, modeChanged, balanceLost). The `locomotion`
 * layer (controller.ts) does the walking; the gait model (gait.ts) sets its timing from speed; the reference-pose
 * plug-in (reference.ts) sets the look. See each file's header.
 */
export { CharacterController, GAIT_AUTO, GAIT_WALK_CMD, GAIT_JOG_CMD, GAIT_RUN_CMD, type CharacterControllerOptions, type GaitName, type LocomotionEvent, type LocomotionMode, type LocomotionState } from './characterController.js';
export { createLocomotionController, CMD_FACING, CMD_GAIT, CMD_VX, CMD_VZ, PHASE_DOUBLE, PHASE_FLIGHT, PHASE_LOST, PHASE_SWING, type LocomotionController, type LocomotionDebug, type LocomotionParams } from './controller.js';
export { createGaitParams, froude, gaitAt, selectGait, GAIT_RUN, GAIT_WALK, RUN_TO_WALK, WALK_TO_RUN, JOG_TO_RUN_LABEL, type GaitParams } from './gait.js';
export { LOCOMOTION_PARAMS } from './params.js';
export { createProceduralReference, createReferenceOutput, type LocomotionReference, type ReferenceInput, type ReferenceOutput } from './reference.js';
export { createGaitSample, type GaitPoseSource, type GaitSample } from './gaitSource.js';
export { createProceduralGait, type ProceduralGait, type ProceduralGaitOptions } from './proceduralGait.js';
export { createGaitTracker, TRACK_LAYER_ID, type GaitTracker, type TrackDebug, type TrackParams } from './tracker.js';
export { TRACK_PARAMS } from './trackerParams.js';
export type { TrackedGaitOptions } from './characterController.js';
