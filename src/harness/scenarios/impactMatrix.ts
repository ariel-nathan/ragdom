import { expectAtMost, sanityChecks } from '../checks.js';
import { maxOf, settleTime } from '../metrics.js';
import type { Scenario } from '../types.js';
import type { Vec3 } from '../../core/types.js';
import { at, flatGround, holdTone, markRigRoles, metaAt0, pushAt, spawnStanding, stepScript } from './kit.js';

export interface ImpactCase {
  /** Short label used in the scenario name. */
  readonly label: string;
  /** Rig part name receiving the impulse. */
  readonly part: string;
  /** Unit direction of the impulse. */
  readonly direction: Vec3;
}

export const IMPACT_PARTS: readonly ImpactCase[] = [
  { label: 'chest', part: 'spine_upper', direction: [0, 0, 1] },
  { label: 'head', part: 'head', direction: [0, 0, 1] },
  { label: 'hand_l', part: 'hand_l', direction: [-1, 0, 0] },
  { label: 'foot_l', part: 'foot_l', direction: [-1, 0, 0] },
];
export const IMPACT_IMPULSES: readonly number[] = [20, 60];
export const IMPACT_TONES: readonly number[] = [1, 0.3];
const DURATION = 8;
const HIT_TIME = 0.5;

function make(c: ImpactCase, impulse: number, tone: number): Scenario {
  const vec: Vec3 = [c.direction[0] * impulse, c.direction[1] * impulse, c.direction[2] * impulse];
  return {
    name: `impact-${c.label}-${impulse}Ns-tone${tone}`,
    description: `${impulse} N·s on ${c.part} (direction ${c.direction.join(',')}) at t = ${HIT_TIME} s, muscle tone ${tone}: numerically healthy and at rest by the end.`,
    tags: ['phase1', 'impact', 'sanity'],
    duration: DURATION,
    setup(world) {
      flatGround(world);
      holdTone(spawnStanding(world), tone);
    },
    onStep: stepScript(at(0, markRigRoles), metaAt0({ tone, impulseNs: impulse, part: c.part }), pushAt(HIT_TIME, c.part, vec)),
    evaluate(rec) {
      // The speed bound exists to catch numerical explosions. A raw impulse J on a
      // free part of mass m legitimately produces J/m (60 N·s on a 0.46 kg hand is
      // 130 m/s), so the bound is the larger of 50 m/s and 1.15·J/m. Realistic hits
      // go through the hit model (later phase), which caps the velocity change.
      const hit = rec.bodies.find((b) => b.character === 0 && (b.name === c.part || b.name.endsWith(`.${c.part}`)));
      const maxPartSpeed = Math.max(50, hit && hit.mass > 0 ? (1.15 * impulse) / hit.mass : 50);
      return [
        ...sanityChecks(rec, { maxPartSpeed }),
        expectAtMost('final part speed (last 0.5 s)', maxOf(rec, 'maxPartSpeed', { t0: DURATION - 0.5 }), 0.1, 'm/s'),
        expectAtMost('time until at rest (part speed < 0.1 m/s)', settleTime(rec, 'maxPartSpeed', 0, 0.1), DURATION - 0.5, 's'),
      ];
    },
  };
}

/** One scenario per part x impulse x tone (16 in total). */
export const impactMatrix: Scenario[] = IMPACT_PARTS.flatMap((c) => IMPACT_IMPULSES.flatMap((j) => IMPACT_TONES.map((t) => make(c, j, t))));
