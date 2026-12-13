import { expectAtLeast, sanityChecks } from '../checks.js';
import { maxOf } from '../metrics.js';
import type { Scenario } from '../types.js';
import { at, flatGround, markRigRoles, metaAt0, pushAt, spawnStanding, stepScript, trackOtherCharacters } from './kit.js';

/** Two characters 0.6 m apart; character 0 is shoved into character 1. Sanity must hold for both. */
export const twoCharactersCollide: Scenario = {
  name: 'two-characters-collide',
  description: 'Two characters 0.6 m apart, character 0 shoved (40 N·s forward at the chest) into character 1: sanity for both.',
  tags: ['phase1', 'collision', 'sanity'],
  duration: 5,
  setup(world) {
    flatGround(world);
    spawnStanding(world, { position: [0, 0, 0] });
    spawnStanding(world, { position: [0, 0, 0.6], heading: Math.PI });
  },
  onStep: stepScript(
    at(0, markRigRoles),
    metaAt0({ separation: 0.6, impulseNs: 40 }),
    pushAt(0.5, 'spine_upper', [0, 0, 40]),
    trackOtherCharacters,
  ),
  evaluate(rec) {
    return [
      ...sanityChecks(rec),
      expectAtLeast('character 1 is disturbed by the collision (peak part speed)', maxOf(rec, 'c1.maxPartSpeed'), 0.3, 'm/s'),
    ];
  },
};
