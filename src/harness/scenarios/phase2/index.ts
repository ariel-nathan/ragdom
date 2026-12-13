/** Phase 2 balance acceptance suite: scenarios (tag `phase2`), the independent judge and the targets. */
import type { Scenario } from '../../types.js';
import { balanceHasStrength } from './balanceImpl.js';
import { buildPhase2Scenarios } from './scenarios.js';

export const PHASE2_SCENARIOS: Scenario[] = buildPhase2Scenarios();

export * from './targets.js';
export * from './judge.js';
export * from './probe.js';
export * from './balanceImpl.js';
export {
  analyse, centreOfMassXZ, directionVector, doublePushScenario, hitScenario, motionChecks, pushScenario, quietChecks, randomPushParams,
  randomScenario, recoveryChecks, shoveScenario, stanceChecks, startBalance, strengthScenario,
} from './scenarios.js';

/** The scenarios that apply to the active balance implementation (the weakness family needs a `strength` param). */
export function applicableScenarios<T extends { readonly tags: readonly string[] }>(scenarios: readonly T[]): T[] {
  return balanceHasStrength() ? [...scenarios] : scenarios.filter((s) => !s.tags.includes('strength'));
}
export * from './families.js';
export * from './decide.js';
export * from './tuning.js';
