import { expectAtLeast, expectAtMost, expectPosture, sanityChecks } from '../checks.js';
import { finalPosture, finalValue, maxOf, settleTime } from '../metrics.js';
import { LYING_POSTURES } from '../postures.js';
import type { Scenario } from '../types.js';
import { LIMP_NUDGE, at, flatGround, goLimp, markRigRoles, metaAt0, pushAt, spawnStanding, stepScript } from './kit.js';

/**
 * All muscles off (library `relax`, relaxation 1): the body should crumple, end lying and
 * come to rest within 4 s. A perfectly symmetric limp body would stay balanced on its feet
 * (passive joint friction), so it gets the spike's 2 N·s forward nudge at the chest at t = 0.
 */
export const limpCollapse: Scenario = {
  name: 'limp-collapse',
  description: 'Standing character with all muscles off (plus a 2 N·s chest nudge) collapses, ends lying and at rest within 4 s.',
  tags: ['phase1', 'limp', 'fall', 'sanity'],
  duration: 6,
  setup(world) {
    flatGround(world);
    goLimp(spawnStanding(world));
  },
  onStep: stepScript(at(0, markRigRoles), metaAt0({ tone: 0, nudgeNs: 2 }), pushAt(0, 'spine_upper', LIMP_NUDGE)),
  evaluate(rec) {
    return [
      ...sanityChecks(rec),
      expectPosture('final posture is lying', finalPosture(rec), LYING_POSTURES),
      expectAtMost('time until at rest (part speed < 0.1 m/s)', settleTime(rec, 'maxPartSpeed', 0, 0.1), 4, 's'),
      expectAtMost('final COM height', finalValue(rec, 'comHeight'), 0.35, 'm'),
      expectAtLeast('peak part speed shows a real collapse', maxOf(rec, 'maxPartSpeed'), 0.2, 'm/s'),
    ];
  },
};
