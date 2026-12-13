import { expectAtLeast, expectAtMost, expectPosture, sanityChecks } from '../checks.js';
import { displacement, finalPosture, maxOf, timeUpright } from '../metrics.js';
import type { Scenario } from '../types.js';
import { at, flatGround, markRigRoles, metaAt0, rigRolesOf, spawnStanding, stepScript } from './kit.js';

const DURATION = 5;

/** Rest pose, no push, no balancer: stays upright for 5 s and the feet do not slide. */
export const standStill: Scenario = {
  name: 'stand-still',
  description: 'Character in its rest pose (tone 1, no balancer) with no disturbance stays upright for 5 s; feet slide < 3 cm.',
  tags: ['phase1', 'balance', 'sanity'],
  duration: DURATION,
  setup(world) {
    flatGround(world);
    spawnStanding(world);
  },
  onStep: stepScript(at(0, markRigRoles), metaAt0({ tone: 1 })),
  evaluate(rec) {
    const roles = rigRolesOf(rec);
    const slideOf = (foot: string): number => displacement(rec, foot, 1, DURATION, { horizontal: true });
    return [
      ...sanityChecks(rec),
      expectAtLeast('time upright', timeUpright(rec), DURATION - 0.1, 's'),
      expectPosture('final posture', finalPosture(rec), 'upright'),
      expectAtMost('left foot slide after 1 s', slideOf(roles.footL), 0.03, 'm'),
      expectAtMost('right foot slide after 1 s', slideOf(roles.footR), 0.03, 'm'),
      expectAtMost('peak part speed after 1 s', maxOf(rec, 'maxPartSpeed', { t0: 1 }), 0.5, 'm/s'),
    ];
  },
};
