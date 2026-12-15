/**
 * Parameters of the animated mode (AnimatedLocomotion, animatedLocomotion.ts). Plain numbers with defaults; a host passes a
 * Partial<AnimParams> and may change them live with AnimatedLocomotion.setParams. SI units.
 */
export interface AnimParams {
  // ---- take-over triggers ----
  /** Impulse (N·s) on a trunk part (pelvis, spine) that hands the body to physics. Smaller impulses give a flinch. */
  takeoverImpulse: number;
  /** Multipliers on takeoverImpulse per body region (head / neck, arms, legs). */
  headScale: number;
  armScale: number;
  legScale: number;
  /** Per-part overrides (N·s), by part name; wins over the region scales. */
  partImpulse: Readonly<Record<string, number>>;
  /** Summed normal impulse (N·s) of one step's contacts of one part with a dynamic body (a thrown object, a physical
   *  character) that hands the body to physics. */
  contactImpulse: number;
  /** Share of that contact impulse applied to the now physical body at the take-over (the object already bounced off
   *  the animated, infinitely heavy body; this is the part of its momentum a real body of finite mass would have taken). */
  contactShare: number;
  /** Closing speed (m/s) below which a contact with a dynamic body is not a hit at all (a slow bump: leaning on a
   *  physical character, brushing past it). 0 = every contact counts (the default; see docs/EXTERNAL-POSE-NOTES.md for
   *  what a higher value trades: the kinematic body then pushes the other with its infinite mass instead of yielding). */
  bumpSpeed: number;
  /** shadowContacts 'pair': at the first touch of two animated characters' shadows, the speed (m/s) at which their
   *  pelvises close (horizontal, along the line between them) at or above which both are handed to physics (slower
   *  first touches and persisting overlaps are ignored). Measured (scripts/dev/shadow-contacts.ts): two walkers head-on
   *  close at 2.8 m/s (ignored), a 3.5 m/s run into a standing character at 3.5, two runners at 7. */
  shadowBumpSpeed: number;
  /** Penetration (m) of a part into a static or animated body (a wall, another animated character) that hands the body
   *  to physics. Feet: twice this, and only against a surface steeper than groundCos (a riser, a wall), never a step edge. */
  wallDepth: number;
  /** A foot contact whose normal is within this of vertical (cos of the angle) counts as ground (step edges included). */
  groundCos: number;
  /** Ground under a planted foot steeper than this (deg) hands the body to physics. */
  maxSlope: number;
  /** A foot that comes down this far (m) below the other's ground, or finds no ground, hands the body to physics (a ledge). */
  stepDownMax: number;
  /** Highest ground (m) above the current ground a swinging foot reaches for (a step up). */
  stepUpMax: number;
  // ---- hand-over velocities ----
  /** Part speed relative to the pelvis (m/s) and angular speed (rad/s) caps at the switch. */
  maxRelSpeed: number;
  maxAngSpeed: number;
  /** Fade-out (s) of the animation pose layer after the switch (the balancer starts at full weight under it). */
  handoverFade: number;
  // ---- return to animation ----
  /** Quiet standing needed after the balancer's balanceRecovered (s), or without it (s), before blending back. */
  returnQuiet: number;
  returnQuietNoEvent: number;
  /** COM speed (m/s) under which standing counts as quiet. */
  returnSpeed: number;
  /** Shortest physical spell (s) before a return is considered. */
  minPhysical: number;
  /** Pose blend from the measured body to the animation (s). */
  returnBlend: number;
  // ---- animated pose ----
  /** Ground-follow rate of the pelvis (1/s, critically damped). */
  groundRate: number;
  /** Time constant (s) with which a swinging foot sheds the offset its planted position had from the clip. */
  footRelease: number;
  /** Hip-to-ankle distance cap for planted legs, fraction of the leg length (the pelvis is lowered to keep it). */
  maxLegExtension: number;
  // ---- light hits ----
  /** Additive flinch: trunk bend (rad) per N·s, its cap (rad) and its time to peak (s). */
  flinchGain: number;
  flinchMax: number;
  flinchTime: number;
  // ---- command ----
  /** Turn rate cap (rad/s) and the heading error gain (1/s) used by setVelocity / setFacing. */
  turnRateMax: number;
  turnGain: number;
  /** Speed cap (m/s) at full strength. */
  maxSpeed: number;
  // ---- reactions while moving ('animated' mode only; blending and clips keep takeoverImpulse) ----
  /** Grade boundaries of a hit while walking / running, per region [trunk, head and neck, arm, leg] (N·s; partImpulse
   *  still overrides the take-over). Below gradeLight: light (additive flinch, the legs stay on the animation). From
   *  gradeLight to gradeHeavy: medium (a stagger layered on the animation, see moveReact.ts). At or above gradeHeavy:
   *  heavy (take-over). Measured (scripts/movehit-calibrate.ts, docs/MOVING-REACTIONS-NOTES.md): the physical body
   *  standing on bodyBalanceB takes a recovery step from gradeLight and two or more from gradeHeavy (smallest over the
   *  region's parts, four hit directions and seeds 1-3). */
  gradeLight: readonly number[];
  gradeHeavy: readonly number[];
  /** A leg whose capability (InjuryDirector setLegs) is below this cannot carry the walk: the body
   *  is handed to physics (the director's leg-gone stagger and descent then run). */
  legGoneCap: number;
  /** Seconds over which an arm eases onto armReach's joint pose (a hand going to a wound while walking) and back. */
  armReturn: number;
}

export const ANIM_PARAMS: Readonly<AnimParams> = Object.freeze({
  takeoverImpulse: 20,
  headScale: 0.4,
  armScale: 0.6,
  legScale: 0.7,
  partImpulse: Object.freeze({}),
  contactImpulse: 12,
  contactShare: 0.5,
  bumpSpeed: 0,
  shadowBumpSpeed: 3,
  wallDepth: 0.01,
  groundCos: 0.3,
  maxSlope: 35,
  stepDownMax: 0.45,
  stepUpMax: 0.45,
  maxRelSpeed: 6,
  maxAngSpeed: 20,
  handoverFade: 0.2,
  returnQuiet: 0.3,
  returnQuietNoEvent: 1.0,
  returnSpeed: 0.15,
  minPhysical: 0.5,
  returnBlend: 0.35,
  groundRate: 14,
  footRelease: 0.08,
  maxLegExtension: 0.99,
  flinchGain: 0.012,
  flinchMax: 0.3,
  flinchTime: 0.09,
  turnRateMax: 2.5,
  turnGain: 3,
  maxSpeed: 3.5,
  gradeLight: Object.freeze([15.0, 13.1, 14.1, 16.9]),
  gradeHeavy: Object.freeze([17.3, 16.6, 18.9, 22.3]),
  legGoneCap: 0.15,
  armReturn: 0.3,
});
