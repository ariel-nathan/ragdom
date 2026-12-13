/**
 * What a character "feels" each step. FROZEN CONTRACT — owned by the
 * coordinator. Do not edit; propose changes in your report instead.
 *
 * TIMING: sensors run on the states read before the physics step, so after
 * `world.step()` a character's frame describes the state at `world.time - dt`.
 *
 * The sensor system is pure: it turns body states + contacts + ground probes
 * into a SensorFrame, with no access to the physics engine. All arrays are
 * preallocated and overwritten in place every step.
 */
import type { RigInfo } from '../rig/types.js';

/** Overall body configuration, judged from pelvis/chest orientation, height and contacts. */
export type Posture =
  | 'upright' // torso upright, weight on feet, hips near standing height
  | 'crouched' // on feet, both knees bent >= 25 deg or hips low
  | 'kneeling' // one or both knees/shins on the ground, torso upright-ish
  | 'seated' // pelvis on the ground, torso upright-ish
  | 'allFours' // hands and knees/feet down, chest facing the ground, hips raised
  | 'prone' // lying, chest facing the ground
  | 'supine' // lying, chest facing up
  | 'side_l' // lying on the left side (left side toward the ground)
  | 'side_r'
  | 'other';

export interface FootSensor {
  /** Sole centre (world). */
  readonly position: Float64Array;
  readonly velocity: Float64Array;
  /** True when the foot touches something that can support it. */
  contact: boolean;
  /** Number of contact points on this foot this step. */
  contactCount: number;
  /** Mean contact normal (world, unit); (0,1,0) when not in contact. */
  readonly groundNormal: Float64Array;
  /** Height of the ground directly below the sole centre; NaN if nothing below within range. */
  groundHeight: number;
  /** Sole centre height above that ground (m). */
  clearance: number;
  /** Horizontal speed of the sole while in contact (m/s); 0 when airborne. */
  slipSpeed: number;
  /** Angle between the sole normal and the ground normal (rad). */
  tilt: number;
  /** Share of total foot normal impulse carried by this foot, 0..1 (0.5/0.5 when unknown). */
  load: number;

  // ---- added in phase 2 (balance signals, moving ground) -----------------------
  // Optional in the type only because other modules build SensorFrame stubs/fixtures
  // (src/world/stubs.ts, tests/behaviours/fixtures.ts); createSensorSystem ALWAYS fills them
  // (see CompleteFootSensor / CompleteSensorFrame). To be made required once those are updated.
  /** Raw: any (non-self) contact point on this foot this step, whatever its normal; `contact` = supporting. */
  touching?: boolean;
  /**
   * Sole rectangle corners (world), 12 floats: toe-left, toe-right, heel-right, heel-left
   * (left = the foot's own +X side, toe = its +Z end).
   */
  readonly corners?: Float64Array;
  /**
   * Height of each corner above the ground plane under the sole centre (probe point and normal),
   * measured along that normal (m); NaN when the probe found no ground. Tells heel / toe / edge
   * support apart: corners within ~2 cm are on the ground.
   */
  readonly cornerClearance?: Float64Array;
  /**
   * This foot's contribution to the support polygon: x,z pairs (convex, counter-clockwise seen
   * from above), `supportPointCount` valid (0 when not supporting, 1–2 when on a point/edge).
   * From the foot's supporting contact points when it has any (so it never extends over air,
   * e.g. a sole half over a ledge); from the corners that have ground within 2 cm below them
   * when supported without contact points; otherwise the 4 corners.
   */
  readonly supportPoints?: Float64Array;
  supportPointCount?: number;
  /** Heading of the foot about +Y (rad, same convention as SensorFrame.heading): twist of its rest-relative orientation. */
  yaw?: number;
  /** Seconds since `contact` last changed: stance duration while supporting, swing duration otherwise. */
  phaseTime?: number;
  /**
   * Body supporting the foot (its supporting contacts' other body, else the body the sole probe hit);
   * -1 when none or when the world does not report bodies.
   */
  groundBody?: number;
  /**
   * Velocity of the supporting surface at the sole (world, m/s): mean of the supporting contacts'
   * other-body point velocities, else the probe hit's; zero when not supported or not reported.
   * `slipSpeed` is the horizontal sole speed relative to it.
   */
  readonly groundVelocity?: Float64Array;

  // ---- added in phase 3 (ground reaction) ------------------------------------------
  /**
   * Normal ground reaction on this foot (N): sum of the contact impulse slots (CONTACT_STRIDE
   * offset 8) of this foot's non-self contacts divided by the step dt, i.e. the mean force over
   * the physics step that just ended (same step as `contact`). With Jolt the world estimates it
   * from the ankle joint reaction (src/world/footLoad.ts); 0 when the world writes no impulses
   * or the foot has no contact points. Unfiltered.
   */
  force?: number;
  /**
   * Centre of pressure of this foot (world x, y, z): impulse-weighted mean of its contact points
   * (the world's per-point split reproduces its CoP). NaN when force < GRF_MIN_FORCE.
   */
  readonly cop?: Float64Array;
  /**
   * Horizontal signed distance (m) from `cop` to the nearest edge of this foot's supportPoints
   * (positive inside): how close the foot is to rolling over an edge. NaN when the CoP is NaN;
   * −Infinity when loaded but not supporting (no support points).
   */
  copMargin?: number;
  /**
   * Unclamped centre of pressure of this foot (world x, y, z), on the plane of its contacts: where
   * the foot's ground reaction actually acts according to the world's estimate
   * (SensorInput.partCopRaw), even when that is outside the contact patch — the foot is then rolling
   * over its edge and `cop` reports the closest representable point. Equals `cop` when the world
   * provides no raw value. NaN when force < GRF_MIN_FORCE.
   */
  readonly copRaw?: Float64Array;
  /**
   * Horizontal signed distance (m) from `copRaw` to the nearest edge of this foot's supportPoints
   * (positive inside, negative = rolling over that edge). NaN when copRaw is NaN; −Infinity when
   * loaded but not supporting.
   */
  copRawMargin?: number;
}

export interface SensorFrame {
  time: number;
  dt: number;

  // ---- whole body -----------------------------------------------------------
  /** Centre of mass position / velocity / acceleration (world). */
  readonly com: Float64Array;
  readonly comVel: Float64Array;
  readonly comAcc: Float64Array;
  /** Angular momentum about the centre of mass (kg·m²/s, world). */
  readonly angularMomentum: Float64Array;
  /** Sum of 0.5·m·v² + rotational terms over all parts (J). */
  kineticEnergy: number;
  /** Largest linear speed of any part (m/s). */
  maxPartSpeed: number;

  // ---- orientation ----------------------------------------------------------
  /** Unit axes of the pelvis and chest in world space: forward (anatomical +Z), up (+Y), left (+X). */
  readonly pelvisForward: Float64Array;
  readonly pelvisUp: Float64Array;
  readonly pelvisLeft: Float64Array;
  readonly chestForward: Float64Array;
  readonly chestUp: Float64Array;
  readonly chestLeft: Float64Array;
  /**
   * Horizontal unit vector the character faces: the twist of the pelvis orientation
   * about vertical, which equals the projected pelvis forward axis when standing and
   * stays continuous when lying (supine: toward the feet; prone: toward the head).
   */
  readonly facing: Float64Array;
  /** Heading angle about +Y, radians; 0 = facing +Z, positive toward +X. */
  heading: number;
  /** chestUp · worldUp: 1 upright, 0 horizontal, -1 inverted (relative to gravity, never to the ground normal). */
  uprightness: number;
  /** Angle of the pelvis→chest line from vertical (rad) and the horizontal direction it leans toward. */
  tilt: number;
  readonly tiltDirection: Float64Array;
  /** Angular velocity of the trunk (mass-weighted pelvis + spine + chest), world (rad/s). */
  readonly trunkAngVel: Float64Array;

  // ---- ground and support ---------------------------------------------------
  /** Ground height below the COM (vertical probe, characters ignored); NaN if none within range. */
  groundHeight: number;
  /** COM height above that ground point, measured vertically (m). See pendulumHeight for the balance height. */
  comHeight: number;
  /** Ground normal below the COM (unit). */
  readonly groundNormal: Float64Array;
  readonly footL: FootSensor;
  readonly footR: FootSensor;
  /**
   * Support polygon: convex hull of the supporting feet's supportPoints (contact points,
   * see FootSensor.supportPoints) projected along gravity on the horizontal plane (also on
   * slopes and stairs), counter-clockwise seen from above, as x,z pairs. `supportCount`
   * vertices are valid (0 when no foot is in contact; 1–2 when standing on a point/edge).
   */
  readonly supportPolygon: Float64Array;
  supportCount: number;
  /**
   * Centroid of the support polygon (x, z). y = support ground level: mean over the supporting
   * feet of each foot's mean supporting-contact-point height (else its probed ground height, else
   * its sole height). With no support: the COM's ground projection.
   */
  readonly supportCenter: Float64Array;
  /**
   * Velocity of the support surface (world, m/s): mean groundVelocity of the supporting feet;
   * with no supporting foot, that of the surface under the COM; zero when unknown or static.
   * The capture point uses the COM velocity relative to it.
   */
  readonly groundVelocity?: Float64Array;
  /**
   * Height (m) used for omega0: COM height above supportCenter.y (the support's ground level) while
   * supported, else comHeight. On stairs / one foot raised this does not jump with the step under the COM.
   */
  pendulumHeight?: number;

  // ---- ground reaction (phase 3; describes the physics step that just ended) --------
  /**
   * Total normal ground reaction (N): sum of all non-self contact impulse slots / dt (≈ M·g
   * standing, ≈ 0 airborne, > M·g on landing). With Jolt the world estimates the slots of every
   * touching part (src/world/footLoad.ts), so weight taken on hands, knees, pelvis or back is
   * included.
   */
  groundForce?: number;
  /** groundForce / (totalMass · g). */
  weightFraction?: number;
  /** Net centre of pressure (world): impulse-weighted mean of all contact points; NaN when groundForce < GRF_MIN_FORCE. */
  readonly cop?: Float64Array;
  /** Horizontal signed distance (m) from `cop` to the support polygon edge (positive inside); NaN without CoP, −Infinity without support. */
  copMargin?: number;
  /**
   * Per part: normal contact force (N) = sum of the part's non-self contact impulse slots / dt
   * (how much weight hands, knees, pelvis, ... carry); 0 without contact or estimate.
   */
  readonly partForce?: Float32Array;

  // ---- balance --------------------------------------------------------------
  /** Natural frequency of the inverted pendulum, sqrt(g / pendulumHeight) (1/s). */
  omega0: number;
  /**
   * Capture point (extrapolated centre of mass), projected along gravity:
   * x,z = com + (comVel − groundVelocity)/omega0 horizontally; y = supportCenter.y (ground level of
   * the support) while supported, else the ground below the COM.
   */
  readonly capturePoint: Float64Array;
  /**
   * Margin of stability (m): signed horizontal distance from the capture point (x, z) to the
   * nearest support polygon edge; positive inside. -Infinity with no support.
   */
  stabilityMargin: number;
  /** Same measure for the COM's vertical projection. */
  comMargin: number;
  /**
   * Horizontal unit direction the body is falling toward: from the support centre to
   * the capture point while it is inside the polygon; once it is outside, away from
   * the nearest polygon point. Follows the COM velocity when there is no support.
   */
  readonly fallDirection: Float64Array;

  // ---- contacts -------------------------------------------------------------
  /** Per part: 1 if touching the world or a prop this step. */
  readonly partContact: Uint8Array;
  /** Per part: largest contact approach speed this step (m/s; PartContacts.closingSpeed when provided, else data slot 7); 0 without contact. */
  readonly partImpactSpeed: Float32Array;
  /** Per part: mean contact normal (xyz); zero without contact. */
  readonly partContactNormal: Float32Array;
  /** Any part other than the feet touching the world. */
  nonFootContact: boolean;
  /** No part touching anything. */
  airborne: boolean;
  /** Seconds since any part last touched the world (0 while touching). */
  airTime: number;
  /** Largest contact approach speed over all parts this step (m/s). */
  impactSpeed: number;

  // ---- prediction -----------------------------------------------------------
  /**
   * Ballistic estimate of when the head / chest / pelvis will reach the ground
   * (s); Infinity when not approaching. Indexed 0 = head, 1 = chest, 2 = pelvis.
   */
  readonly timeToImpact: Float64Array;
  /** Where the chest is predicted to land (world). */
  readonly impactPoint: Float64Array;

  // ---- classification -------------------------------------------------------
  posture: Posture;
  /** Seconds the current posture has been held. */
  postureTime: number;
  /** Seconds the body has been continuously near rest (all part speeds below threshold). */
  restTime: number;

  // ---- raw ------------------------------------------------------------------
  /** STATE_STRIDE floats per part, in part order. */
  readonly states: Float32Array;
}

/** FootSensor with every phase-2 field present (what createSensorSystem produces). */
export type CompleteFootSensor = FootSensor & Required<Pick<FootSensor,
  'touching' | 'corners' | 'cornerClearance' | 'supportPoints' | 'supportPointCount' | 'yaw' | 'phaseTime' | 'groundBody' | 'groundVelocity' | 'force' | 'cop' | 'copMargin' |
  'copRaw' | 'copRawMargin'>>;
/** SensorFrame with every phase-2 field present (what createSensorSystem produces). */
export type CompleteSensorFrame = SensorFrame & Required<Pick<SensorFrame, 'groundVelocity' | 'pendulumHeight' | 'groundForce' | 'weightFraction' | 'cop' | 'copMargin' | 'partForce'>> & {
  readonly footL: CompleteFootSensor;
  readonly footR: CompleteFootSensor;
};

/** Contacts of one character for one step, already mapped to part indices. */
export interface PartContacts {
  count: number;
  /** Part index of this character. */
  readonly part: Int32Array;
  /** 1 when the other body belongs to the same character (self-contact). */
  readonly self: Uint8Array;
  /** CONTACT_STRIDE floats per contact; normal points from the other body toward the part. */
  readonly data: Float32Array;
  /** Optional (world provides when available): other body of each contact; -1 = unknown. */
  readonly other?: Int32Array;
  /** Optional: velocity of the other body at the contact point, 3 floats per contact (world, m/s). */
  readonly otherVelocity?: Float32Array;
  /**
   * Optional (world provides when available): signed separation (m) of the surfaces at the point
   * at the end of the step (< 0 overlapping, = −depth). The world lists only touching points
   * (separation ≤ CONTACT_TOUCH_TOLERANCE, src/world/createWorld.ts); speculative points the
   * physics engine reports before contact are left out.
   */
  readonly separation?: Float32Array;
  /**
   * Optional (world provides when available): speed (m/s) at which the surfaces were closing at
   * the START of the step (ContactBuffer.closingSpeed), > 0 approaching. Unlike data slot 7 it is
   * not inflated by forces of the step itself (a drive pressing a planted foot into the ground).
   * The sensors' per-part impact speed uses it when present.
   */
  readonly closingSpeed?: Float32Array;
}

/**
 * Downward probe: ground height and normal below (x, z), searching down from `fromY`.
 * Optionally the world also writes the hit body (`out.body`) and that body's velocity at the
 * hit point (`out.velocity`, world m/s); leaving them untouched means "not reported".
 */
export type GroundProbe = (
  x: number,
  z: number,
  fromY: number,
  out: { height: number; normal: [number, number, number]; body?: number; velocity?: [number, number, number] },
) => boolean;

export interface SensorInput {
  time: number;
  dt: number;
  /** STATE_STRIDE floats per part, in part order. */
  states: Float32Array;
  contacts: PartContacts;
  groundProbe: GroundProbe;
  /**
   * Optional (world provides when it estimates ground reactions itself): per part, 3 floats, the
   * unclamped centre of pressure of the part's contact reaction over the last step (world; may lie
   * outside the part's contact patch); NaN when the part has no estimate. Fills FootSensor.copRaw.
   */
  readonly partCopRaw?: Float64Array;
}

export interface SensorSystem {
  readonly frame: SensorFrame;
  update(input: SensorInput): void;
  /** Forget history (after a teleport or reset). */
  reset(): void;
}

export type CreateSensorSystem = (rig: RigInfo) => SensorSystem;
