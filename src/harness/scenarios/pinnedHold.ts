import { expectAtMost, sanityChecks } from '../checks.js';
import { maxOf, pathLength } from '../metrics.js';
import type { Scenario } from '../types.js';
import { flatGround, holdTone, metaAt0, spawnStanding } from './kit.js';

const PIN_HEIGHT = 1.3;

/** Pelvis pinned 1.3 m above the ground, rest pose at tone 1: the muscles must hold the pose against gravity. */
export const pinnedHold: Scenario = {
  name: 'pinned-hold',
  description: 'Pelvis pinned 1.3 m up (setPinned), rest pose at tone 1 for 3 s: joint pose error <= 3 deg.',
  tags: ['phase1', 'muscles', 'sanity'],
  duration: 3,
  setup(world) {
    flatGround(world);
    const c = spawnStanding(world);
    const pelvisRestY = c.rig.partRestPosition[c.rig.pelvis * 3 + 1]!;
    c.reset([0, PIN_HEIGHT - pelvisRestY, 0], 0);
    holdTone(c, 1);
    c.setPinned('pelvis', true);
  },
  onStep: metaAt0({ tone: 1, pinHeight: PIN_HEIGHT }),
  evaluate(rec) {
    return [
      ...sanityChecks(rec),
      expectAtMost('max joint pose error', maxOf(rec, 'maxPoseErrorDeg'), 3, 'deg'),
      expectAtMost('rms joint pose error (max over run)', maxOf(rec, 'rmsPoseErrorDeg'), 3, 'deg'),
      expectAtMost('pinned pelvis path length', pathLength(rec, 'pelvis'), 0.001, 'm'),
    ];
  },
};
