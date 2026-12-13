import { expectAtLeast, expectAtMost, expectPosture, sanityChecks } from '../checks.js';
import { fellAt, finalPosture, finalValue, settleTime } from '../metrics.js';
import { LYING_POSTURES } from '../postures.js';
import type { Scenario } from '../types.js';
import { at, flatGround, markRigRoles, metaAt0, pushAt, spawnStanding, stepScript } from './kit.js';

/** 30 N·s forward at the chest with no balancer: it can only fall. */
export const pushTopple: Scenario = {
  name: 'push-topple',
  description: '30 N·s forward push at the chest at t = 0.5 s, no balancer: falls and ends lying at rest.',
  tags: ['phase1', 'push', 'fall', 'sanity'],
  duration: 7,
  setup(world) {
    flatGround(world);
    spawnStanding(world);
  },
  onStep: stepScript(at(0, markRigRoles), metaAt0({ tone: 1, impulseNs: 30, part: 'spine_upper' }), pushAt(0.5, 'spine_upper', [0, 0, 30])),
  evaluate(rec) {
    return [
      ...sanityChecks(rec),
      expectAtMost('time of fall', fellAt(rec), 5, 's'),
      expectAtLeast('time of fall is after the push', fellAt(rec), 0.5, 's'),
      expectPosture('final posture is lying', finalPosture(rec), LYING_POSTURES),
      expectAtMost('time until at rest (part speed < 0.1 m/s)', settleTime(rec, 'maxPartSpeed', 0, 0.1), 6, 's'),
      expectAtMost('final COM height', finalValue(rec, 'comHeight'), 0.35, 'm'),
    ];
  },
};
