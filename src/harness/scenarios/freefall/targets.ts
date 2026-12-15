/**
 * Free-fall (airborne) suite constants and the judge's thresholds. The thresholds were set from physics and from the phase 3
 * judge before the suite was first run, and are not loosened to make numbers pass (docs/FREEFALL-NOTES.md has the results).
 */
export const FF_MODES = ['protective', 'limp', 'rigid', 'today'] as const;
export type FfMode = (typeof FF_MODES)[number];

export const FF_SEEDS: readonly number[] = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10];
/** Release time (s): the platform under the feet is removed (and the launch velocity set) at this time. */
export const RELEASE_TIME = 1.0;
/** Run length (s): release at 1 s, at most ~1.3 s of flight, then the 4 s rest limit and the 1 s rest window. */
export const FF_DURATION = 8;
/** Drop heights (m, sole to ground). */
export const DROP_HEIGHTS: readonly number[] = [0.3, 0.6, 1, 1.5, 2, 3, 5];
/** Slope (deg) of the sloped-ground drop family. */
export const FF_SLOPE = 15;

export const FF = {
  /** Contact load (N) that counts as "took load" (as phase 3: 50 N is a real brace, a resting forearm is ~18 N). */
  loadN: 50,
  // ---- pass thresholds (every mode is measured against the same numbers; only protective is expected to pass) ----
  /** Head impact (contact approach) speed, m/s. The phase 3 limit: a protective fall from standing lowers the head onto the
   * ground below 3 m/s (unprotected falls from standing measured 4-5 m/s, the limp baseline). Whatever the height, once the
   * body has landed and broken the fall with its feet, hands and hips, the head should meet the ground no faster than in a
   * protected fall from standing: a head arriving faster took the impact itself. Not scaled with the drop height. */
  headImpactSpeed: 3.0,
  /** Head contact impulse in any 0.1 s window, N·s (phase 3; a resting head adds ~3 N·s). */
  headImpulse: 8,
  /** Peak joint-limit violation, deg (phase 2 / phase 3 sanity limit). */
  limitViolationDeg: 5,
  /** From the first ground contact (landing) until every part stays below restSpeed (m/s), s: phase 3's time to rest. */
  timeToRest: 4,
  restSpeed: 0.1,
  /** Max part speed over the last restWindow (s), m/s (phase 3: no jitter, no endless rolling; a standing body sways at
   * ~0.01 m/s). */
  residualSpeed: 0.1,
  restWindow: 1.0,
  /** Feet-first: the first part to touch the ground after the release is a foot (per run, on the drop families up to
   * feetFirstMaxH with no spin: an upright body released with no rotation has no reason to land on anything else). */
  feetFirstMaxH: 1.0,
  /** Stands: drops up to standMaxH end standing (sensor posture upright or crouched, COM above standComHeight over the
   * whole last restWindow; standing ~0.97, crouched ~0.75) and never fell (COM never below fellComHeight). A 0.6 m drop
   * lands at 3.4 m/s, which a person absorbs with the legs and stands from. */
  standMaxH: 0.6,
  standComHeight: 0.7,
  /** Phase 3: COM height (m above the ground under it) below which the body has fallen. */
  fellComHeight: 0.55,
  /** No hidden external forces: the net external force of the assist buffer (|Σ F|, the assists are internal torque pairs
   * otherwise) during the flight and the landing, N. 1 N is numerical noise next to the ~700 N body weight. */
  maxNetAssistN: 1,
  /** Sanity (phase 3): joint separation (m), part speed (m/s; a 5 m drop lands at 9.9 m/s), penetration (m, body origins). */
  maxJointSeparation: 0.03,
  maxPartSpeed: 30,
  floorY: -0.05,
} as const;
