/** Registry of all scenarios, loaded by `npm run scenarios`. Add new scenarios here. */
import type { Scenario } from '../types.js';
import { impactMatrix } from './impactMatrix.js';
import { limpCollapse } from './limpCollapse.js';
import { pinnedHold } from './pinnedHold.js';
import { pushTopple } from './pushTopple.js';
import { standStill } from './standStill.js';
import { twoCharactersCollide } from './twoCharactersCollide.js';
import { PHASE2_SCENARIOS } from './phase2/index.js';

export const ALL_SCENARIOS: Scenario[] = [standStill, limpCollapse, pinnedHold, pushTopple, ...impactMatrix, twoCharactersCollide, ...PHASE2_SCENARIOS];

export { impactMatrix, limpCollapse, pinnedHold, pushTopple, standStill, twoCharactersCollide };
