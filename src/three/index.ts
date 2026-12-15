/**
 * Three.js binding of ragdom (`ragdom/three`). `three` is a peer dependency; everything else comes with the core.
 *
 *   import { RagdomSim, RagdomSkin, addGround, CharacterPicker, shoot } from 'ragdom/three';
 *
 * Engine-agnostic parts (no Three.js import): RagdomSim, RagdomCharacter, events, interpolation, bone maps, walking.
 * Three.js parts: skins, debug view, input helpers, static world helpers.
 */
// simulation driver
export { RagdomSim, type RagdomSimOptions } from './sim.js';
export {
  RagdomCharacter, type SpawnCharacterOptions, type RagdomHitRequest, type RagdomPlugin, type RagdomView,
} from './character.js';
export { FixedStepper, lerpPoseFrame, type FixedStepperOptions } from './interpolate.js';
export { RagdomEmitter, type RagdomEventMap, type RagdomEventType, type RagdomEventBase, type RagdomListener } from './events.js';
// opt-in features (kept apart so unused ones are not bundled)
export { enableWalking, enableGetUp, RagdomWalker, RagdomGetUp, type WalkingOptions, type GetUpOptions } from './walking.js';
// retargeting
export { buildBoneMap, distributeSpine, BONE_TABLES, type BoneMap, type BoneMapOptions, type BoneNameTable, type BoneTableName } from './boneMap.js';
export {
  RagdomSkin, RagdomSkinSource, type SkinOptions, type SkinSourceOptions, type MannequinOptions,
} from './skin.js';
// debug drawing
export { RagdomDebugView, type DebugViewOptions } from './debug.js';
// input
export {
  CharacterPicker, DragAim, shoot, push, dragImpulse, hitImpulse, distanceToShape,
  CLICK_PUSH_IMPULSE, MAX_DRAG_PUSH_IMPULSE, AIM_SLOP_PX,
  type CharacterHit, type PickerOptions, type ShootOptions,
} from './input.js';
// static world
export {
  addBoxCollider, addPlaneCollider, addTrimeshCollider, addStaticMeshes, addGround,
  type ColliderOptions, type PlaneColliderOptions, type StaticMeshesOptions, type MeshColliderMode,
} from './staticWorld.js';
