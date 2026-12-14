export { holdPose, createHoldPose, type HoldPoseFactoryOptions } from './holdPose.js';
export { relax } from './relax.js';
export { limp } from './limp.js';
export { bodyBalance, BALANCE_PARAMS, type BalanceController, type BalanceDebug } from './balance/index.js';
export { armReach } from './armReach.js';
export { headLook } from './headLook.js';
export { flinch } from './flinch.js';
export { armsCounterbalance } from './armsCounterbalance.js';
export { breathe } from './breathe.js';
export { bodyBalanceB } from './balance2/index.js';
export * from './injury/index.js';
export { bodyFall, startFall, startDescent, describeRest, measurePose, FALL_PARAMS, FALL_PRIORITY, FALL_CLASSES, type FallParams, type FallDebug, type RestDescription } from './falls/index.js';

import type { BehaviourDef } from '../types.js';
import { holdPose as _holdPose } from './holdPose.js';
import { relax as _relax } from './relax.js';
import { limp as _limp } from './limp.js';
import { bodyBalance as _bodyBalance } from './balance/index.js';
import { armReach as _armReach } from './armReach.js';
import { headLook as _headLook } from './headLook.js';
import { flinch as _flinch } from './flinch.js';
import { armsCounterbalance as _armsCounterbalance } from './armsCounterbalance.js';
import { breathe as _breathe } from './breathe.js';
import { bodyBalanceB as _bodyBalanceB } from './balance2/index.js';
import { bodyFall as _bodyFall } from './falls/index.js';

/**
 * Every library behaviour definition, for tools (the sandbox's behaviour panel
 * builds its sliders from describeBehaviour(def)). Order: balance and overrides,
 * then upper body.
 */
// eslint-disable-next-line @typescript-eslint/no-explicit-any
export const LIBRARY: readonly BehaviourDef<any>[] = Object.freeze([
  _bodyBalance, _bodyBalanceB, _bodyFall, _holdPose, _relax, _limp, _breathe, _armsCounterbalance, _headLook, _armReach, _flinch,
]);
// locomotion (character controller): exported for hosts, not in LIBRARY until stage 1 is complete
export {
  CharacterController, GAIT_AUTO, GAIT_WALK_CMD, GAIT_JOG_CMD, GAIT_RUN_CMD, LOCOMOTION_PARAMS,
  createProceduralReference, createReferenceOutput,
  type CharacterControllerOptions, type LocomotionState, type LocomotionEvent, type LocomotionMode, type GaitName,
  type LocomotionReference, type ReferenceInput, type ReferenceOutput, type LocomotionParams,
} from './locomotion/index.js';
