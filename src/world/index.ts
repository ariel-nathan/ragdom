/**
 * World construction with the real modules wired in: Jolt backend, humanoid
 * rig, muscle system, sensor system, behaviour stack and seeded RNG.
 */
import { createBehaviourStack } from '../behaviours/index.js';
import { createRng } from '../core/rng.js';
import { createSensorSystem } from '../sensors/index.js';
import type { MuscleOptions } from '../muscles/types.js';
import { createWorldWith } from './createWorld.js';
import type { CreateWorld } from './types.js';

/**
 * Experiment switch for the report scripts (Node only): the environment variable SINEW_MUSCLES, a JSON
 * MuscleOptions object (e.g. '{"gravityCompensation":{"scale":1}}'), becomes the default muscle options of every
 * world made by `createWorld` (WorldOptions.muscles still wins). Unset (and always in a browser): no defaults,
 * exactly as before. Worker threads and child processes inherit the variable, so every suite sees it.
 */
function envMuscles(): MuscleOptions | undefined {
  const env = (globalThis as { process?: { env?: Record<string, string | undefined> } }).process?.env;
  const raw = env?.SINEW_MUSCLES;
  if (raw === undefined || raw === '') return undefined;
  return JSON.parse(raw) as MuscleOptions;
}

export const createWorld: CreateWorld = createWorldWith({ createSensorSystem, createBehaviourStack, createRng, muscles: envMuscles() });

export { createWorldWith } from './createWorld.js';
export type { QualityPolicyOptions, WorldDeps } from './createWorld.js';
export type * from './types.js';
