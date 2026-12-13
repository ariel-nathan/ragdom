/**
 * INTERNAL — not part of the bodyBalance public API (index.ts does not re-export this).
 * Tuning gains and debug hooks for tests, scripts and experiments. The values are module-wide
 * (shared by every bodyBalance instance) and may change without notice.
 */
import { BALANCE_TUNING } from './controller.js';

export { BALANCE_TUNING };

const DEFAULTS = { ...BALANCE_TUNING };

/** Restore every internal gain and debug hook to its default. */
export function resetBalanceTuning(): void {
  Object.assign(BALANCE_TUNING, DEFAULTS);
}

export interface VoluntaryStep {
  /** Swing foot: 0 = left, 1 = right. */
  readonly side: 0 | 1;
  /** Landing point relative to the stance foot in the heading frame (m): lateral (outward positive; negative = crossover), forward. */
  readonly lat: number;
  readonly lon: number;
  /** Swing duration (s). */
  readonly duration: number;
  /** Controller time (s) at which the step starts. */
  readonly at: number;
  /** Keep the foot where it lands (no automatic re-centring step afterwards). Default true. */
  readonly stay?: boolean;
  /** Hold the foot at full clearance this long (s) mid-swing: single-leg stance test. Default 0. */
  readonly hold?: number;
  /** Skip the weight shift (only for a pinned pelvis). Default false. */
  readonly noShift?: boolean;
}

/**
 * Debug hook (stage S3): make the next bodyBalance instance take one voluntary step at `at`.
 * The step goes through the normal weight shift, swing and touchdown, with truthful events.
 */
export function requestVoluntaryStep(step: VoluntaryStep): void {
  BALANCE_TUNING.forceStepAt = step.at;
  BALANCE_TUNING.forceSide = step.side;
  BALANCE_TUNING.forceLat = step.lat;
  BALANCE_TUNING.forceLon = step.lon;
  BALANCE_TUNING.forceT = step.duration;
  BALANCE_TUNING.noRecentre = step.stay ?? true;
  BALANCE_TUNING.liftHold = step.hold ?? 0;
  BALANCE_TUNING.noShift = step.noShift ?? false;
}
