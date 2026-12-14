/**
 * Phase 3 (falls) suite constants and the judge's thresholds. Every threshold is justified in a comment from the baseline
 * numbers measured by `npm run phase3:report` (limp / rigid / today over 10 seeds); see the phase 3 report for the tables.
 */
export const FALL_MODES = ['protective', 'limp', 'rigid', 'today'] as const;
export type FallMode = (typeof FALL_MODES)[number];

export const SEEDS: readonly number[] = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10];
export const PUSH_TIME = 1.0;
/** Seconds simulated: push at 1 s, falls end by ~2.5 s, then at least 3.5 s to come to rest and be judged at rest. */
export const DURATION = 7;
export const PUSH_DIRECTIONS: readonly number[] = [0, 45, 90, 135, 180, 225, 270, 315];
export const PUSH_IMPULSES: readonly number[] = [100, 150, 200];

export const FALL = {
  /** Contact load (N) that counts as "took load" for hands/forearms, knees/thighs and pelvis. About 2/3 of a hand-arm's weight
   * (≈ 0.6 kg + 1.2 kg forearm, × g ≈ 18 N) is noise from a limb merely resting; 50 N is a real brace. */
  loadN: 50,
  /** COM height (m above the ground under it) the body must drop below after the hand-over to count as a fall: standing is
   * ≈ 0.97, crouched ≈ 0.75, every lying or all-fours end posture in the recordings is below 0.47. */
  fellComHeight: 0.55,
  /** Chest-axes lying rule (until the posture classifier handles slopes): chest up axis y below this (> ~40 deg from vertical;
   * prone along the stairs measured 0.50-0.66, standing/sitting/kneeling upright > 0.85) ... */
  lyingUpY: 0.75,
  /** ... and the COM below this height above the ground (m; lying 0.10-0.20, all fours 0.30-0.47, sitting ~0.27). */
  lyingComHeight: 0.25,
  /** Window (s) over which the head impact impulse is integrated after any instant: the contact phase of a head strike in the
   * recordings lasts 1-3 frames; 0.1 s also captures a second bounce. A resting head adds ≈ 30 N × 0.1 s = 3 N·s. */
  impulseWindow: 0.1,
  /** A head contact that starts after this long without one is a new impact (s). */
  impulseGap: 0.1,
  /** Head contact force (N) not counted in the impulse: about twice the head+neck weight (5.2 kg × g ≈ 51 N), so a head that
   * merely rests on the ground, or carries part of the neck's load while lying, adds nothing. */
  headRestN: 100,
  /** Part speed (m/s) below which the body counts as at rest (time to rest). The sensor's own rest rule uses 0.1 m/s. */
  restSpeed: 0.1,
  /** Last part of the run (s) used for the residual-motion and posture-stability checks. */
  restWindow: 1.0,

  // ---- pass thresholds (protective mode) ----------------------------------------------------------------
  /** Head impact (contact approach) speed, m/s. Set from the baselines (report: limp / rigid / today medians). */
  headImpactSpeed: 3.0,
  /** Head impact impulse in any 0.1 s window, N·s. */
  headImpulse: 8,
  /** Peak joint-limit violation during the fall, deg (the phase 2 sanity limit is 5). */
  limitViolationDeg: 5,
  /** Elbow flexion (deg) when the hands first take load: below this the elbow is "locked" (the hinge range starts at 0). */
  elbowMinDeg: 15,
  /** Time from the fall start until every part stays below restSpeed, s. A staged (controlled) descent counts it from
   * its first touchdown instead (first pelvis / knee / trunk contact), same limit. */
  timeToRest: 4,
  /** Staged (controlled) descent: whole duration, from the call (fallStart) until every part stays below restSpeed, s. */
  descentDuration: 12,
  /** Max part speed over the last restWindow, m/s (no jitter, no endless rolling). */
  residualSpeed: 0.1,
  /** Sanity: joint separation (m), part speed (m/s), penetration below the local surface (m, body origins). */
  maxJointSeparation: 0.03,
  maxPartSpeed: 30,
  floorY: -0.05,
} as const;

export const LYING = ['prone', 'supine', 'side_l', 'side_r'] as const;

/**
 * Wounded-leg family (a leg shot in stance, buckle, balanceLost, fall with injuredLeg): the injured knee must fold or trail,
 * never straighten under its own drive, and the take-over must not snap a joint.
 */
export const WOUND = {
  /** Estimated active drive of the injured knee toward extension (N·m; spring term of the final control frame). */
  maxExtensionDrive: 2,
  /** Injured knee: extension past its angle at the hand-over (deg). The reported case went 129 to 0 deg. */
  maxExtension: 10,
  /** Window after the hand-over (s) in which maxExtension applies (the fall straightening the knee happens here). */
  extensionWindow: 1.0,
  /** Injured knee: total extension past its hand-over angle over the whole remaining recording (deg), a slow passive settle on
   * the ground (wounded shin-r seed 9: 117 to 97 deg over 4 s, no drive). The drive check separately requires no drive. */
  maxPassiveDrift: 30,
  /** Injured knee extension speed (deg/s) from the hand-over on: above this the knee is being straightened (the reported case
   * went 99 to 13 deg in 0.1 s, ~860 deg/s; the today baseline here 1300-1700 deg/s). A limp leg trailing as the body tips measured
   * 335-390 deg/s (limp baseline), so the limit sits just above passive. */
  maxExtensionSpeed: 450,
  /** Window after the hand-over (s) and the largest relative angular speed of a leg, spine or neck joint in it (rad/s): a
   * snap (today baseline 24-29 rad/s: the buckled knee straightened by the stack's rest pose; the buckle itself before the
   * hand-over 14-15). */
  snapWindow: 0.25,
  maxSnap: 12,
} as const;

/**
 * Knockout family (consciousness drops to 0 while standing, falling, descending, seated, propped or lying: the injury
 * director's live update startFall(c, { consciousness: 0 })): the body is let go completely and slumps to rest in a few
 * seconds without jitter. Reference: the same scenario with every layer stopped and the library `limp` started at the
 * knockout (a pure ragdoll from that instant) comes to rest within 4 s in 94/110 runs (11 knockout points x 10 seeds) (scripts/dev/p3ko.ts, KOMODE=limp):
 * the slow ones are folded legs or a seated trunk toppling over on the passive joints, the same with or without the fall layer.
 */
export const KO = {
  /** From this long after the knockout (s) no joint may be commanded any tone and no assist may act. */
  releaseAfter: 0.1,
  /** At rest: every part slower than restSpeed (m/s) and restAngSpeed (rad/s) for restHold (s), reached within restWithin
   * (s) of the knockout. */
  restSpeed: 0.05,
  restAngSpeed: 0.5,
  restHold: 1,
  restWithin: 4,
  /** No jitter: over the last quietWindow (s) of the run every part slower than quietSpeed (m/s) and quietAngSpeed (rad/s). */
  quietWindow: 1,
  quietSpeed: 0.03,
  quietAngSpeed: 0.2,
  /** Slumped: the chest (spine_upper) below this height (m) at the end (the trunk is down, not held up). */
  maxChestY: 0.35,
} as const;
