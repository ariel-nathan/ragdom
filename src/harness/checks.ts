/** Check builders and the standard physical-sanity checks. */
import type { Posture } from '../sensors/types.js';
import { postureIndex } from './postures.js';
import { countNonFinite, countNonFinitePoses, lowestBodyHeight, maxOf, meanOf } from './metrics.js';
import type { Check, Recording } from './types.js';

function make(name: string, pass: boolean, value: number, limit: number, unit: string, op: Check['op']): Check {
  return { name, pass, value, limit, unit, op };
}

/** value <= limit (NaN fails). */
export function expectAtMost(name: string, value: number, limit: number, unit = ''): Check {
  return make(name, value <= limit, value, limit, unit, '<=');
}

/** value >= limit (NaN fails). */
export function expectAtLeast(name: string, value: number, limit: number, unit = ''): Check {
  return make(name, value >= limit, value, limit, unit, '>=');
}

export function expectLessThan(name: string, value: number, limit: number, unit = ''): Check {
  return make(name, value < limit, value, limit, unit, '<');
}

export function expectGreaterThan(name: string, value: number, limit: number, unit = ''): Check {
  return make(name, value > limit, value, limit, unit, '>');
}

/** |value - expected| <= tolerance (default 0: exact). */
export function expectEqual(name: string, value: number, expected: number, unit = '', tolerance = 0): Check {
  const pass = value === expected || Math.abs(value - expected) <= tolerance;
  return make(tolerance > 0 ? `${name} (±${tolerance}${unit ? ' ' + unit : ''})` : name, pass, value, expected, unit, '==');
}

export function expectTrue(name: string, condition: boolean): Check {
  return make(name, condition, condition ? 1 : 0, 1, '', '==');
}

/**
 * Posture check. `value`/`limit` are posture indices (see `POSTURES`); the names are in the check name.
 * With several accepted postures `limit` is the actual one when it matches, else the first accepted.
 */
export function expectPosture(name: string, actual: Posture, expected: Posture | readonly Posture[]): Check {
  const list: readonly Posture[] = typeof expected === 'string' ? [expected] : expected;
  const pass = list.includes(actual);
  const limit = pass ? postureIndex(actual) : postureIndex(list[0] ?? 'other');
  return make(`${name}: ${actual} (expected ${list.join(' | ')})`, pass, postureIndex(actual), limit, '', '==');
}


export interface SanityLimits {
  /** Max distance between joint anchors (m). Default 0.03. */
  readonly maxJointSeparation?: number;
  /** Max joint-limit exceedance (deg). Default 5. */
  readonly maxLimitViolationDeg?: number;
  /** Max linear speed of any part (m/s). Default 50. */
  readonly maxPartSpeed?: number;
  /** Lowest allowed body-origin height of any non-static body (m). Default -0.05. */
  readonly floorY?: number;
  /**
   * Mean per-step wall time budget (ms). Default 2. Calibrated on the real world in Node:
   * one character costs about 0.1-0.3 ms/step (a push or fall up to 0.3), two characters
   * about 0.55 ms, so 2 ms leaves 3-8x headroom for slower machines. Infinity disables.
   */
  readonly meanStepMs?: number;
}

export const DEFAULT_SANITY_LIMITS: Required<SanityLimits> = {
  maxJointSeparation: 0.03,
  maxLimitViolationDeg: 5,
  maxPartSpeed: 50,
  floorY: -0.05,
  meanStepMs: 2,
};

/**
 * The physical-sanity checks every scenario should include. Character 0 uses the standard
 * tracks; any further characters are checked through `c<k>.*` extra tracks (see
 * `trackOtherCharacters` in the scenario kit). NaNs and the floor check cover every body.
 */
export function sanityChecks(rec: Recording, limits: SanityLimits = {}): Check[] {
  const l = { ...DEFAULT_SANITY_LIMITS, ...limits };
  const nan = countNonFinitePoses(rec) + countNonFinite(rec, 'maxPartSpeed');
  const checks = [
    expectAtMost('sanity: non-finite values in poses/tracks', nan, 0, 'values'),
    expectAtMost('sanity: max joint separation', maxOf(rec, 'maxJointSeparation'), l.maxJointSeparation, 'm'),
    expectAtMost('sanity: max joint limit violation', maxOf(rec, 'maxLimitViolationDeg'), l.maxLimitViolationDeg, 'deg'),
    expectAtMost('sanity: max part speed', maxOf(rec, 'maxPartSpeed'), l.maxPartSpeed, 'm/s'),
    expectAtLeast('sanity: lowest body origin above floor', lowestBodyHeight(rec), l.floorY, 'm'),
    expectAtMost('sanity: mean step time', meanOf(rec, 'stepMs'), l.meanStepMs, 'ms'),
  ];
  const others = Object.keys(rec.tracks.extra)
    .map((n) => /^c(\d+)\.maxJointSeparation$/.exec(n)?.[1])
    .filter((k): k is string => k !== undefined);
  for (const k of others) {
    const p = `c${k}.`;
    checks.push(
      expectAtMost(`sanity[c${k}]: max joint separation`, maxOf(rec, p + 'maxJointSeparation'), l.maxJointSeparation, 'm'),
      expectAtMost(`sanity[c${k}]: max joint limit violation`, maxOf(rec, p + 'maxLimitViolationDeg'), l.maxLimitViolationDeg, 'deg'),
      expectAtMost(`sanity[c${k}]: max part speed`, maxOf(rec, p + 'maxPartSpeed'), l.maxPartSpeed, 'm/s'),
    );
  }
  return checks;
}
