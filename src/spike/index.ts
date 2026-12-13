/**
 * Phase 0 Jolt humanoid spike.
 *
 *  - `createSpikeSim` is the contract entry point (src/contract/phase0.ts).
 *  - `createSpikeSimInternal` returns the same object typed with the extra, NON-contract
 *    "internal" interface (per-joint targets/scales, metrics) used by the report and tests.
 */
import type { CreateSpikeSim } from '../contract/phase0.js';
import { createSpikeSimInternal } from './sim.js';

export const createSpikeSim: CreateSpikeSim = (options) => createSpikeSimInternal(options);

export { createSpikeSimInternal, loadJolt, DEFAULT_OPTIONS } from './sim.js';
export type { SpikeSimInternal, SpikeInternalOptions, JointInfo, JointMetrics, BodyState, DriveMode, ResolvedOptions } from './sim.js';
export { HUMANOID, HUMANOID_TOTAL_MASS, BODY_MASS, STATURE, DE_LEVA_PERCENT } from './humanoid.js';
export type { PartDef, JointDef, SwingTwistJointDef, HingeJointDef, SwingSpec } from './humanoid.js';
export * as spikeMath from './math.js';
