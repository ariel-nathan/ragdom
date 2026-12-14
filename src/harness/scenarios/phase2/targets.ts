/**
 * Phase 2 acceptance targets. ALL numbers the balance suite judges against live in this file
 * (coordinator-owned; adjust here, nothing else needs to change). Units: metres, seconds,
 * newton-seconds, degrees, newtons.
 *
 * Conventions used by the whole suite:
 *  - The test character is the standard humanoid (about 75 kg; 15 N·s is about 0.2 m/s of COM speed).
 *  - Pushes are impulses on `spine_upper` at `PUSH_TIME` unless a scenario says otherwise.
 *  - Direction angle (deg) is in the character's frame: 0 = pushed forward (the push comes from
 *    behind), 90 = pushed toward the character's left, 180 = pushed backward, 270 = toward its right.
 *  - Seeds 1..3 for every scenario except `random-*` (seed 1 only; they vary by index instead).
 */

/** Seeds of the regular scenarios. */
export const SEEDS: readonly number[] = [1, 2, 3];

/** Standing mass (kg) the weight-relative targets are quoted for. The judge uses the recorded body masses. */
export const BODY_MASS_KG = 75;
/** Body weight (N) used by the assist-budget targets: 75 kg * 9.81. */
export const BODY_WEIGHT_N = 736;

/** The 8 push directions (deg, character frame, every 45 degrees). */
export const DIRECTIONS: readonly number[] = [0, 45, 90, 135, 180, 225, 270, 315];
/** The 4 cardinal directions used by the secondary scenario families. */
export const CARDINAL_DIRECTIONS: readonly number[] = [0, 90, 180, 270];

/** Simulation time of the (first) push (s). */
export const PUSH_TIME = 1;

/**
 * "Recovered" = for `RECOVERY_HOLD` seconds in a row: posture upright, stability margin > 0,
 * COM speed < `RECOVERY_COM_SPEED`, and both feet in contact; then judged on the final stance.
 */
export const RECOVERY_HOLD = 0.5;
/** COM speed (m/s) below which the character counts as still. */
export const RECOVERY_COM_SPEED = 0.05;

/** Normal final stance (measured over the recovery window, in the character's frame). */
export const STANCE = {
  /** Left foot must still be on the character's left (signed lateral offset > 0), and the stance width within: */
  widthMin: 0.1,
  widthMax: 0.45,
  /** Largest fore-aft distance between the feet (m). */
  foreAftMax: 0.35,
} as const;

/** One row of the push-strength ladder. */
export interface PushBand {
  /** Impulses (N·s) in this band. */
  readonly impulses: readonly number[];
  /** Required: recovered within this many seconds of the last push (s), or the fall rule for `fallAllowed`. */
  readonly recoverWithin: number;
  /** Allowed number of steps (inclusive). */
  readonly steps: readonly [min: number, max: number];
  /** True for the strongest band: "recovered, OR fell cleanly" passes. */
  readonly fallAllowed: boolean;
}

/** Chest pushes in 8 directions: the recovery envelope. */
export const PUSH_BANDS: readonly PushBand[] = [
  { impulses: [10, 15], recoverWithin: 2, steps: [0, 0], fallAllowed: false },
  { impulses: [30, 45], recoverWithin: 3, steps: [1, 3], fallAllowed: false },
  { impulses: [60, 75], recoverWithin: 4.5, steps: [0, 6], fallAllowed: false },
  { impulses: [100, 150], recoverWithin: 4.5, steps: [0, 99], fallAllowed: true },
];

/** Band for an impulse (N·s). */
export function bandOf(impulse: number): PushBand {
  const b = PUSH_BANDS.find((x) => x.impulses.includes(impulse));
  if (!b) throw new Error(`no push band for ${impulse} N·s`);
  return b;
}

/**
 * "Fell cleanly" (allowed for the strongest pushes): at least `minStepsAttempted` steps were
 * attempted, `balanceLost` was emitted BEFORE the pelvis dropped below `pelvisFraction` of its
 * standing height (measured above the lower foot), and the sanity limits below hold.
 */
export const CLEAN_FALL = {
  minStepsAttempted: 1,
  pelvisFraction: 0.6,
  /** A fall is real when the pelvis is below `pelvisFraction` within this long (s) of `balanceLost` (data: 0.05-0.38 s over 160 push 100/150 runs). */
  fallAfterLost: 1.0,
  /** Max joint separation (m), joint limit violation (deg) and part speed (m/s). */
  maxJointSeparation: 0.03,
  maxLimitViolationDeg: 5,
  maxPartSpeed: 15,
} as const;

/** Sanity limits for every scenario (the speed bound is raised for impulses on light parts: see `speedBound`). */
export const SANITY = {
  maxJointSeparation: 0.03,
  maxLimitViolationDeg: 5,
  maxPartSpeed: 50,
  /** Impulse-aware speed bound: max(maxPartSpeed, speedFactor * J / part mass), for the STRUCK part only. */
  speedFactor: 1.15,
  /** The raised bound applies from the first push to this long (s) after the last one; every other part and later frames use the normal limit. */
  impulseWindow: 0.25,
  /**
   * Bodies jointed to the struck one (its hand, foot, ...) get their raised, impulse-based bound only this long (s) after the first and after the last
   * push: measured over the ten-seed hit/random/shove/double-push set, 17 of the 19 exceedances those bounds excuse are at the impulse frame itself
   * (the sensor reads the velocity right after the impulse; the joints take it out within a step), the other two at the LAST push's frame of a
   * two-push run (0.3 s and 0.57 s after the first). 0.1 s (6 frames) covers the whip with margin; later frames keep the raw limit.
   */
  whipWindow: 0.1,
  /** Lowest allowed body origin relative to the LOCAL terrain surface under it (m): penetration below the surface, not below y = 0. */
  floorY: -0.05,
} as const;

/**
 * Spawn settling: foot activity before the character's first settled double support (both feet touching and COM speed below
 * `comSpeed`), or at the latest `SPAWN_SETTLE` s, is the character landing / settling, not stepping. It is excluded from steps, shuffles,
 * drag and slide and reported separately. No phase 2 scenario disturbs before t = 1 s, so nothing else is affected.
 */
export const SPAWN_SETTLE = 0.5;
export const SPAWN_SETTLED_COM_SPEED = 0.1;

/** A sole corner counts as supporting when it is within this height (m) of the lowest corner of the same foot. */
export const SOLE_CONTACT_TOL = 0.01;

/** Quiet standing for 30 s (`stand-quiet-30s`). Measured after `settle` seconds unless noted. */
export const QUIET = {
  duration: 30,
  settle: 1,
  steps: 0,
  /** Feet slide (m, per foot, whole run after settle). */
  footSlide: 0.01,
  /** Horizontal COM drift (m): max distance from the COM at `settle`. */
  comDrift: 0.03,
  /** Pelvis height standard deviation (m). */
  pelvisHeightStd: 0.005,
  /** Peak part speed after `settle` (m/s). */
  peakPartSpeed: 0.15,
  /** Mean assist force as a fraction of body weight (whole run). */
  meanAssistFraction: 0.01,
} as const;

/** Hit locations: pushes on other parts. 30 N·s judged like the chest at 30; 60 N·s reported against the same band as the chest at 60. */
export const HIT_PARTS: readonly string[] = ['head', 'pelvis', 'upperarm_l', 'thigh_l', 'shin_l'];
export const HIT_IMPULSES: readonly number[] = [30, 60];

/** `shove-<dir>`: constant force on the chest for a while (impulse F*dt each step). */
export const SHOVE = { force: 150, duration: 0.6, recoverWithin: 4, maxSteps: 10 } as const;

/** `double-push`: two impulses `gap` seconds apart, in the same or the opposite direction. */
export const DOUBLE_PUSH = { first: 40, second: 40, gap: 0.35, recoverWithin: 4.5, maxSteps: 10 } as const;

/** Terrain families. Quiet standing is judged like `QUIET` with these relaxations (measured after `settle`). */
export const TERRAIN = {
  slopeDegrees: 10,
  quiet: { duration: 10, settle: 3, steps: 0, footSlide: 0.02, comDrift: 0.05, peakPartSpeed: 0.3 },
  push: { impulse: 30, recoverWithin: 4, maxSteps: 5 },
  boxHeight: 0.1,
  /** `drop-box`: spawned level so the low foot floats 10 cm and lands: recovery within `recoverWithin` s, up to `maxSteps` steps. */
  drop: { recoverWithin: 4, maxSteps: 3 },
  ledge: { impulse: 45, distance: 0.4, drop: 0.15, recoverWithin: 5 },
  rough: { amplitude: 0.03, wavelength: 0.7, push: 30, recoverWithin: 4, maxSteps: 5 },
} as const;

/** Weakness envelope: the impulse ladder run at strength 1 and `strength` (only when the behaviour has a `strength` param). */
export const STRENGTH = {
  weak: 0.5,
  impulses: [15, 30, 45, 60, 75, 100, 150],
  directions: [0, 90, 180],
} as const;

/** `random-pushes`: 200 seeded random pushes. */
export const RANDOM = {
  count: 200,
  impulseMin: 10,
  impulseMax: 90,
  timeMin: 1,
  timeMax: 3,
  /** Chance of a second push during recovery, and its delay (s) after the first. */
  secondPushChance: 0.5,
  secondDelayMin: 0.2,
  secondDelayMax: 0.8,
  /** Time allowed after the last push to either recover or have fallen (s); run length = last push + this. */
  settleWithin: 6,
  /** Impulse bins (N·s) for the recovery-rate report. */
  bins: [10, 30, 50, 70, 90],
} as const;

/**
 * What counts as a step, measured from the RAW foot contact (`foot.touching`: any real contact this step) and the
 * sole clearance (`foot.clearance`), never from the supporting-contact flag (it has a proximity rule and a hold time
 * that hide short low steps).
 *  - A foot is "active" while it is off the ground or moving faster than `moveSpeed` horizontally; active frames
 *    closer than `mergeFrames` frames form one span.
 *  - COUNTED as a step: longest air time >= `airTime` AND peak clearance >= `clearance`.
 *  - SHUFFLE: not counted, but the foot moved more than `shuffleDistance` horizontally (reported separately).
 *  - MEETS THE QUALITY TARGET (the coordinator's recovery-step target): air time >= `target.airTime` AND clearance >= `target.clearance`.
 */
export const STEP_CLASS = {
  airTime: 0.1,
  clearance: 0.02,
  shuffleDistance: 0.03,
  moveSpeed: 0.1,
  mergeFrames: 2,
  target: { airTime: 0.25, clearance: 0.04 },
} as const;

/** Motion quality, judged on every run that takes at least one step (measured from foot contacts and poses). */
export const MOTION = {
  /**
   * LOADED-support slide: horizontal travel (m) of a sole while it carries load (`foot.load` share >= `LOAD.loaded` and touching),
   * per stance phase (contiguous loaded frames, after `slideSettle`); 95th percentile over the run's stance phases.
   */
  supportSlideP95: 0.02,
  /** The slide is measured at the SOLE (best-planted supporting corner), see judge.ts; the foot-origin number is reported next to it. */
  /**
   * DRAG: distance (m) a foot travels while touching with a load share below `LOAD.light` and horizontal speed above
   * `LOAD.dragSpeed` (toe/heel drag during lift-off or swing), summed per step/shuffle span, measured at the SOLE CONTACT point (only while the lowest corner is within 1 cm of the ground; best-planted corner near it; a toe-off roll about a fixed toe is 0; the foot-origin number is reported next to it); 95th percentile over the run's spans.
   */
  dragP95: 0.05,
  /** Ignore this long after each touchdown (s) while the foot settles. */
  slideSettle: 0.1,
  stepLength: { min: 0.1, max: 1.0 },
  swingDuration: { min: 0.15, max: 0.7 },
  /** Minimum surface gap (m) between left/right shin and foot capsules (negative = tolerated overlap). */
  legGapMin: -0.005,
  /**
   * Feet overlap: deepest plan-view overlap (m) of the two sole rectangles before balanceLost (the whole run when balance is never lost), counted while
   * one sole is above the other by more than `feetOverlapHeight` (standing on the foot) or both feet carry load. Measured over the 1810-run B set:
   * runs that never lose balance reach 3.6 mm at most; 71 of the 72 runs above 1 cm overlap only inside the fall (reported, not judged, as
   * `feetOverlapFall`).
   */
  feetOverlap: 0.01,
  feetOverlapHeight: 0.01,
  /** Step events must match foot reality: events without a lift-off, and lift-offs without an event. */
  phantomSteps: 0,
  unreportedSteps: 0,
  /** Touchdown may miss the `step` event's target by at most this (m) (every landing must; the distribution is reported). */
  landingError: 0.10,
} as const;

/**
 * Event <-> foot matching. A `step` event is the DECISION (the weight shift precedes the lift-off): it matches a counted step or
 * shuffle of the same foot whose lift-off lies within [event - liftBefore, event + liftAfter] (s). A `footDown` event matches the
 * touchdown of a step of that foot within +-downWindow (s). Phantom = a `step` event with no foot activity of that foot in the window;
 * unreported = a counted step with no `step` event in the window.
 */
/**
 * A lift-off that begins within this long (s) after an impulse, with no step announced before it, is knocked off by the push (in a truthful fall).
 * The controller's first step event comes 0.067 s after an impulse (4 steps, every run at push 75/100) and its first planned lift 0.083 s,
 * so a lift within 0.05 s cannot have been planned.
 */
export const KNOCK_WINDOW = 0.05;

/**
 * Frames EVERY recorded sensor-derived track lags the poses by: sample i holds the sensor frame computed at the start of step i, i.e. the state
 * after step i - 1 (the world is the same for all sensors). Written into the run meta; judge.ts `sensorTrack` undoes it. Recordings made before
 * the probe was moved after the step carry probe lag 2 in their meta and are still aligned correctly.
 */
export const SENSOR_LAG = 1;

/**
 * `stepRetarget` { foot, x, z } (or `target: { x, z }`): the controller's revised landing target for a step it already announced with a
 * `step` event. It is valid only while that foot's paired step is in the air, and only if emitted at least `minLead` seconds before that
 * step's touchdown; at most `max` per step. A valid retarget replaces the target, and the landing error is measured against the LAST valid
 * one. The lead and the one-per-step limit are what stop a controller from simply re-announcing the foot's own position just before it lands
 * (which would make the landing error zero by construction). Anything else is a failure of "step retargets valid", never silently ignored,
 * and never replaces the target. `step` events are judged as before and a retarget is never counted as one.
 */
export const RETARGET = { minLead: 0.1, max: 1 } as const;

export const EVENT_MATCH = { liftBefore: 0.1, liftAfter: 0.35, downWindow: 0.1 } as const;

/** Foot load share thresholds (`foot.load`, 0..1 share of the normal impulse; 0.5/0.5 when standing evenly). */
export const LOAD = { loaded: 0.5, light: 0.2, dragSpeed: 0.3 } as const;

/** Per-character behaviour cost: ms of `world.timings.behaviours` per step. Fail above `fail`; the report warns above `warn`. */
export const BEHAVIOUR_COST_MS = { warn: 0.05, fail: 0.15 } as const;

/**
 * Per-character mean step time ceiling (ms). INFORMATION in the normal phase 2 run (wall-clock timings flip with machine load);
 * a real check only with `phase2:report --perf` (quiet machine, 1 worker, `PERF_SUBSET`).
 */
export const STEP_MS = 2;

/** `--perf` subset (scenario names, seed 1 only), run serially with the timing budgets (`STEP_MS`, `BEHAVIOUR_COST_MS.fail`) as checks. */
export const PERF_SUBSET = ['stand-quiet-30s', 'push-000-30', 'push-090-45', 'push-180-30', 'hit-pelvis-000-30', 'slope-quiet-up', 'box-quiet', 'rough-quiet'] as const;
