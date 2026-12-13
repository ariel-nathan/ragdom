/**
 * World construction with the real modules wired in: Jolt backend, humanoid
 * rig, muscle system, sensor system, behaviour stack and seeded RNG.
 */
import { createBehaviourStack } from '../behaviours/index.js';
import { createRng } from '../core/rng.js';
import { createSensorSystem } from '../sensors/index.js';
import { createWorldWith } from './createWorld.js';
import type { CreateWorld } from './types.js';

export const createWorld: CreateWorld = createWorldWith({ createSensorSystem, createBehaviourStack, createRng });

export { createWorldWith } from './createWorld.js';
export type { QualityPolicyOptions, WorldDeps } from './createWorld.js';
export type * from './types.js';
