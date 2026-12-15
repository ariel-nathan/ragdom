/**
 * Public entry point (working name: active-ragdoll, "sinew").
 *
 * Renderer-free: nothing here imports Three.js, a DOM type or a bundler feature. The Three.js binding is the separate
 * entry `./three` (src/three/index.ts). Hosts without Three.js: docs/HOSTS.md. The prebuilt single-file bundle
 * (`npm run build:lib`, dist/sinew.js) is this file, minified, with the Jolt WASM inlined.
 *
 * Everything a host needs is reachable from here; no deep import path is part of the API. The list is guarded by
 * tests/public-api.test.ts (a name removed from this file fails that test).
 *
 * Sections:
 *   1. contract types, numbers and the seeded RNG
 *   2. world (createWorld) and the physics backend
 *   3. rig (the humanoid body description and the read-only rig data a retargeter needs)
 *   4. behaviours (framework, poses, the library of controllers)
 *   5. balance, falls (incl. free-fall), injury, locomotion (animated and physical), get-up
 *   6. hands (grab, hang, brace, ledge catch)
 *   7. the fixed-step driver (SinewSim, FixedStepper), renderer-free
 *   8. skeleton fitting and bone maps (engine-free)
 */
export * from './core/types.js';
export { createRng } from './core/rng.js';
export { createWorld, createWorldWith } from './world/index.js';
export type * from './world/index.js';
export type * from './backend/types.js';
export type * from './rig/types.js';
export type * from './sensors/types.js';
export * from './behaviours/index.js';
export { HUMANOID, createRigInfo, createHumanoid } from './rig/index.js';
export { createJoltBackend } from './backend/jolt/index.js';

// ---- additive surface (what a host used to import by deep path) -----------------------------------------------------
// rig: the rest data and builders a retargeter or a custom body needs
export { STATURE, BODY_MASS, validateRigDefinition } from './rig/index.js';
export { buildRig, restPose, headingQuat } from './rig/index.js';
export { defaultHumanoid, spineSplitOf, trunkPartNames, applyTrunkImpulse } from './rig/index.js';
export type { BuildOptions, BuiltRig, HumanoidOptions, SpinePair, SpineSplit } from './rig/index.js';
// balance (the standing controllers; `bodyBalanceB` is the one the driver and the sandbox use)
export { bodyBalance, BALANCE_PARAMS, type BalanceController, type BalanceDebug } from './behaviours/library/balance/index.js';
export { bodyBalanceB } from './behaviours/library/balance2/index.js';
// falls: protective fall, controlled descent, and the airborne stage (free-fall) with its hand-back to balance
export * from './behaviours/library/falls/index.js';
// injury: InjuryDirector, InjuryModel, zones (zoneOf), events
export * from './behaviours/library/injury/index.js';
// locomotion: physical walking controller, and animated locomotion (kinematic clips with a physical take-over)
export * from './behaviours/library/locomotion/index.js';
export * from './behaviours/library/locomotion/animated/index.js';
// get-up (animation-driven, off unless a host creates an AnimatedGetUp)
export * from './behaviours/library/getup/index.js';
// hands (off unless a host creates Hands)
export * from './hands/index.js';
// fixed-step driver and character wrapper (no Three.js import)
export { SinewSim, type SinewSimOptions } from './three/sim.js';
export { SinewCharacter, type SpawnCharacterOptions, type SinewHitRequest, type SinewPlugin, type SinewView } from './three/character.js';
export { FixedStepper, lerpPoseFrame, type FixedStepperOptions } from './three/interpolate.js';
export { SinewEmitter, type SinewEventMap, type SinewEventType, type SinewEventBase, type SinewListener } from './three/events.js';
export { enableWalking, enableGetUp, SinewWalker, SinewGetUp, type WalkingOptions, type GetUpOptions } from './three/walking.js';
// skeleton fitting and bone maps (engine-free: flat arrays in, bone matrices out; SinewSkin is the Three.js side of it)
export { SkeletonFit } from './skeleton/fit.js';
export { autoDrives, normalizeBoneName } from './skeleton/humanoidMap.js';
export { buildMannequin, type MannequinPiece, type SkinnedMeshData } from './skeleton/mannequin.js';
export type { BindSkeleton, BoneDrive, FitOptions, SkeletonFitInfo } from './skeleton/types.js';
export { buildBoneMap, distributeSpine, BONE_TABLES, type BoneMap, type BoneMapOptions, type BoneNameTable, type BoneTableName } from './three/boneMap.js';
// rig fitting: scale or fit the humanoid to the landmarks of a character
export { fitHumanoid, scaleHumanoid, humanoidLandmarks, inferLandmarks, landmarksFromSkeleton, restOverlaps, type HumanoidLandmarks, type FullHumanoidLandmarks, type FitOptions as RigFitOptions, type ScaleOptions, type SkeletonBone } from './rig/index.js';
