/** Free-fall suite: scenarios (tag `freefall`, one per mode), the judge, the thresholds and the report tables. */
import type { Scenario } from '../../types.js';
import { buildFreefallScenarios } from './scenarios.js';

export const FREEFALL_SCENARIOS: Scenario[] = buildFreefallScenarios();

export * from './targets.js';
export * from './judge.js';
export * from './report.js';
export { freefallProbe, partGroup } from './probe.js';
export { buildFreefallScenarios, freefallHeightAt, freefallSpecOf, freefallSpecs, release, setupPlatform, type FfSpec } from './scenarios.js';
