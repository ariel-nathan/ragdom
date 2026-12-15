/**
 * Three.js binding of sinew (`ragdom/three`). `three` is a peer dependency; everything else comes with the core.
 *
 *   import { SinewSim, SinewSkin, addGround, CharacterPicker, shoot } from 'ragdom/three';
 *
 * Engine-agnostic parts (no Three.js import): SinewSim, SinewCharacter, events, interpolation, bone maps, walking.
 * Three.js parts: skins, debug view, input helpers, static world helpers.
 */
// simulation driver
export { SinewSim, type SinewSimOptions } from './sim.js';
export {
  SinewCharacter, type SpawnCharacterOptions, type SinewHitRequest, type SinewPlugin, type SinewView,
} from './character.js';
export { FixedStepper, lerpPoseFrame, type FixedStepperOptions } from './interpolate.js';
export { SinewEmitter, type SinewEventMap, type SinewEventType, type SinewEventBase, type SinewListener } from './events.js';
// opt-in features (kept apart so unused ones are not bundled)
export { enableWalking, enableGetUp, SinewWalker, SinewGetUp, type WalkingOptions, type GetUpOptions } from './walking.js';
// retargeting
export { buildBoneMap, distributeSpine, BONE_TABLES, type BoneMap, type BoneMapOptions, type BoneNameTable, type BoneTableName } from './boneMap.js';
export {
  SinewSkin, SinewSkinSource, type SkinOptions, type SkinSourceOptions, type MannequinOptions,
} from './skin.js';
// debug drawing
export { SinewDebugView, type DebugViewOptions } from './debug.js';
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
