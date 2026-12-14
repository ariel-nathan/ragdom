/**
 * Get-up after a fall (phase 5; off by default: nothing starts a get-up unless a host creates an AnimatedGetUp).
 *
 *   const gu = new AnimatedGetUp(world, character, { anim });   // anim: the host's AnimatedLocomotion (optional)
 *   // each step, after world.step() (and after anim.update()):
 *   gu.update();
 *
 * Animation-driven: the resting body is classified (classify.ts), the nearest clip (clips.ts, baked by author.ts; or the
 * host's GetUpPoseSource clips, clip.ts) is aligned to it (select.ts) and played kinematically by GetUpPlayer (player.ts)
 * through AnimatedLocomotion.playClip, which hands the body back to physics on a hit and to the balancer / animated idle at
 * the end. See animatedGetUp.ts and docs/GETUP-NOTES.md.
 */
export { AnimatedGetUp, ANIMATED_GETUP_PARAMS, type AnimatedGetUpOptions, type AnimatedGetUpParams, type GetUpCondition, type GetUpEvent, type GetUpState } from './animatedGetUp.js';
export { GetUpPlayer, GETUP_PLAYER_PARAMS, type GetUpPlacement, type GetUpPlayerParams, type GetUpPlayerStats } from './player.js';
export { builtinLibrary, libraryOf, GetUpSelector, sweepClip, type GetUpCandidate } from './select.js';
export {
  CONTACT_FOOT_L, CONTACT_FOOT_R, CONTACT_HAND_L, CONTACT_HAND_R, CONTACT_KNEE_L, CONTACT_KNEE_R, CONTACT_NAMES, KeyframeClip,
  createGetUpSample, mirrorGetUpSource, type BakedFrames, type GetUpPoseSource, type GetUpSample, type GetUpStageMark,
} from './clip.js';
export { buildClip, type ClipSpec, type KeySpec } from './author.js';
export { BUILTIN_CLIPS } from './clips.js';
export { classifyFeatures, classifyParts, measureFeatures, makeFeatures, GETUP_POSES, type GetUpPose, type PoseFeatures } from './classify.js';
