/** Phase 3 falls suite: scenarios (tag `phase3`, one per mode), the judge and the thresholds. */
import type { Scenario } from '../../types.js';
import { buildPhase3Scenarios } from './scenarios.js';

export const PHASE3_SCENARIOS: Scenario[] = buildPhase3Scenarios();

export * from './targets.js';
export * from './judge.js';
export * from './probe.js';
export { buildPhase3Scenarios, setPhase3PushScale, dirVector, fallSpecs, phase3HeightAt, stairsWithLanding, takeOver } from './scenarios.js';
export * from './report.js';
