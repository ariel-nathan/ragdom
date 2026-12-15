/**
 * Rig-oriented physics backend interface. FROZEN CONTRACT — owned by the
 * coordinator. Do not edit; propose changes in your report instead.
 *
 * This is deliberately NOT a general physics abstraction: it is the minimum a
 * motor-driven articulated character needs. Jolt is the first implementation
 * (src/backend/jolt). Everything above this interface is engine-agnostic.
 *
 * Handles are small non-negative integers, stable for the object's lifetime
 * and reused after removal. All vectors/quaternions are world space unless
 * stated otherwise. Methods taking `out` write into it and never allocate.
 */
import type { Quat, ShapeDesc, Vec3 } from '../core/types.js';

export type BodyId = number;
export type JointId = number;

export type MotionType = 'static' | 'kinematic' | 'dynamic';
/** Broad collision class. 'character' bodies belong to rigs; 'prop' are loose dynamic objects. */
export type BodyLayer = 'world' | 'character' | 'prop';

export interface BodyDesc {
  readonly name: string;
  readonly motion: MotionType;
  readonly layer: BodyLayer;
  readonly shape: ShapeDesc;
  readonly position: Vec3;
  readonly rotation: Quat;
  /** kg. Ignored for static bodies. The body origin is the centre of mass. */
  readonly mass?: number;
  /** Principal moments about the body axes (kg·m²). Default: derived from the shape. */
  readonly inertiaDiag?: Vec3;
  readonly friction?: number; // default 0.8
  readonly restitution?: number; // default 0
  /**
   * Collision group. Bodies sharing a non-negative group (one rig) collide with
   * each other except for pairs disabled with `setPairCollision`. -1 = no group.
   */
  readonly group?: number;
  /** Opaque tag echoed back in query hits and contacts. Default -1. */
  readonly userData?: number;
  /** Record contacts involving this body in the contact buffer. Default false. */
  readonly reportContacts?: boolean;
  readonly linearDamping?: number; // default 0.05
  readonly angularDamping?: number; // default 0.05
  readonly maxAngularVelocity?: number; // rad/s, default 47
  readonly allowSleep?: boolean; // default true
  /** Continuous collision detection for fast, thin bodies. Default false. */
  readonly ccd?: boolean;
}

/** Shared by all two-body joints. Axes/anchors are world space at creation time. */
interface JointDescBase {
  readonly name: string;
  readonly parent: BodyId;
  readonly child: BodyId;
  /** Joint centre. */
  readonly anchor: Vec3;
  /** Solver priority; higher is solved later (wins). Rigs use larger values near the root. */
  readonly priority?: number;
}

/**
 * Ball joint with anatomical limits. Rotations are of the child relative to the
 * parent, measured from the configuration at creation time ("rest"), about axes
 * fixed in the parent. `swing2Axis` must equal ±(swing1Axis × twistAxis).
 */
export interface SwingTwistJointDesc extends JointDescBase {
  readonly type: 'swingTwist';
  /** Along the child segment, pointing away from the joint. */
  readonly twistAxis: Vec3;
  readonly swing1Axis: Vec3;
  readonly swing2Axis: Vec3;
  /** [min, max] radians about each axis; may be asymmetric. */
  readonly swing1Range: readonly [number, number];
  readonly swing2Range: readonly [number, number];
  readonly twistRange: readonly [number, number];
  /** 'pyramid' limits the two swing angles independently; 'cone' uses an elliptical cone. */
  readonly swingType: 'cone' | 'pyramid';
}

/** Hinge. Angle 0 is the configuration at creation time; positive = right-handed about `axis`. */
export interface HingeJointDesc extends JointDescBase {
  readonly type: 'hinge';
  readonly axis: Vec3;
  readonly range: readonly [number, number];
}

/**
 * Utility constraints for grabs, pins and attachments. `parent` may be -1 to
 * attach the child to the world. 'point' removes relative translation at the
 * anchor; 'fixed' removes all relative motion. `maxForce` (N) lets the
 * constraint break softly: when exceeded the backend reports it via
 * `isJointBroken` and stops enforcing it.
 */
export interface AttachJointDesc extends JointDescBase {
  readonly type: 'point' | 'fixed';
  readonly maxForce?: number;
}

export type JointDesc = SwingTwistJointDesc | HingeJointDesc | AttachJointDesc;

/** Floats per body written by `PhysicsBackend.readBodyExternals`. */
export const BODY_EXTERNALS_STRIDE = 13;

/** Floats per contact in `ContactBuffer.data`. */
export const CONTACT_STRIDE = 9;

/**
 * Contacts touching at least one `reportContacts` body during the last `step`,
 * one entry per contact point, valid until the next `step`.
 * data layout per contact: point xyz (world; backends report it at the END-of-step pose of
 * bodyA, i.e. consistent with readStates after the step), normal xyz (unit, pointing from
 * bodyB toward bodyA), penetration depth (m, >= 0; = max(0, −separation) when `separation`
 * is given), approach speed (m/s along the normal before solving, >= 0 when closing), normal
 * impulse (N·s summed over the step; 0 when `capabilities.contactImpulses` is false).
 *
 * The buffer can contain SPECULATIVE points: a solver may report a contact pair before the
 * shapes touch (Jolt does within its speculative contact distance). Such points have
 * `separation > 0`; consumers that need actual contact must filter on it (the world does, see
 * CONTACT_TOUCH_TOLERANCE in src/world/createWorld.ts).
 */
export interface ContactBuffer {
  readonly count: number;
  /** The `reportContacts` body (if both report, the pair appears once, lower id as A). */
  readonly bodyA: Int32Array;
  readonly bodyB: Int32Array;
  readonly data: Float32Array;
  /**
   * Optional (Jolt provides it): signed separation (m) of the two surfaces along the normal at
   * the point, at the END-of-step poses (same time as the point): < 0 overlapping (= −depth),
   * > 0 a gap (speculative point, not touching). One float per contact, parallel to bodyA.
   */
  readonly separation?: Float32Array;
  /**
   * Optional (Jolt provides it): closing speed (m/s, > 0 approaching) of the point along the
   * normal from the bodies' velocities at the START of the step, i.e. before this step's forces,
   * torques and gravity are integrated (data slot 7 is measured after that integration, so a drive
   * torque pressing a resting body into its support shows up there as a large approach speed
   * although nothing moves). One float per contact, parallel to bodyA. Use this one to detect
   * impacts.
   */
  readonly closingSpeed?: Float32Array;
}

export interface QueryFilter {
  /** Ignore bodies in this collision group (typically the asking character's own rig). */
  readonly excludeGroup?: number;
  /** Layers to test. Default: all. */
  readonly layers?: readonly BodyLayer[];
}

export interface QueryHit {
  body: BodyId;
  userData: number;
  /** Distance travelled along the ray / cast direction (m). */
  distance: number;
  point: [number, number, number];
  /** Surface normal at the hit, pointing against the query direction. */
  normal: [number, number, number];
}

export interface BackendCapabilities {
  readonly name: string;
  readonly contactImpulses: boolean;
  readonly jointReactions: boolean;
  readonly deterministic: boolean;
}

/**
 * Default solver velocity iterations per substep (BackendOptions.velocityIterations).
 *
 * 40, not Jolt's customary 20: a velocity-iteration request (ControlFrame.minVelocityIterations)
 * is world-global, so at 20 a world's solver strength would depend on who is in it: 20 while
 * nobody balances, 40 as soon as one bodyBalanceB character (which needs 40 for its CoP to
 * follow the command through the closed leg chain) is present. That changed results for OTHER
 * characters (a character lying on its side reaching its foot: 0.9 cm off at 20, 3.3 cm at 40;
 * standing head-side reaches mirror-asymmetric by 1.6 cm at 20, exactly mirrored at 40). A game
 * always has a balancing character somewhere, so 40 is the real operating point, and making it
 * the default keeps every world on it. Velocity iterations are nearly free at 2 substeps (Jolt
 * stops an island's iterations once no impulse is applied): 6 standing characters measured
 * 1.73 ms per step at 2x20 vs 1.65 ms at 2x40. Requests above 40 still apply for one step.
 */
export const DEFAULT_VELOCITY_ITERATIONS = 40;

/**
 * Default contact penetration slop (m, BackendOptions.penetrationSlop): how deep two bodies may sink
 * into each other before the position solver pushes them apart.
 *
 * 2 cm, Jolt's own default, so results are unchanged. It is known to cost left/right symmetry.
 * Within the slop nothing restores a penetration, so whatever tilt a foot picks up while it lands stays
 * for good. The velocity solver goes through a manifold's contact points in order, and that order is the
 * same on both feet in each foot's own frame. A proper rotation cannot mirror it, because a face polygon
 * is always ordered counter-clockwise. So a heavy body landing on two light feet tilts both feet THE SAME
 * WAY in the foot frame (a 36 kg load on a lone foot box, 40 iterations: 0.045 rad/s about both foot
 * axes). At 2 cm that tilt stays: a character with no behaviours stands 1.7 mm right of centre, its left
 * load share is 0.475, and both feet sit rolled 3 mrad the same way. At 1 mm or less (0.5 mm measured)
 * the position solver flattens the feet: 0.500 and 0.2 mm, and mirrored small pushes are half as
 * asymmetric.
 * It is NOT the default yet. The controllers were tuned with feet that may sink up to 2 cm. Standing still a foot
 * sinks only 1-1.7 mm, but a tilted foot landing in a recovery step digs its edge up to 22 mm into the ground
 * (push-090-75 seed 4) and that embedding steadies it; with a hard contact the same foot pivots on its edge, the
 * ankle runs into its inversion limit (> 5 deg, a sanity failure) and the stance slides. Contact-precision study
 * (2026-12, ten seeds, scripts/dev/contact-probe.ts and the phase 2/3 judges; RAGDOM_BACKEND selects the options):
 *  - 0.5 mm: phase 2 decide 1524 -> 1442 passes, 1008 -> 980 recovered (rough quiet 10 -> 0 of 10: box feet chatter
 *    on the height field's internal edges).
 *  - 1 mm + enhancedInternalEdgeRemoval: rough quiet back to 10/10; decide 1473 / 990 (push 75 41 -> 24 passes, 80 -> 72
 *    recovered, push 100 79 -> 70, rough push recovered 30 -> 19, hit 30/60 -9/-10); phase 3 779 -> 720 of 2080
 *    (knockout 89 -> 57: the sunk stance before a staged side-sit no longer settles, so the descent is abandoned;
 *    slope 16 -> 6, ledge 20 -> 14). 0.5 mm + edge removal: 1456 / 983.
 *  - neither more position iterations (6-16) nor more velocity iterations (60, 80) nor Baumgarte 0.05-0.3 restore it.
 * Changing it needs a balance / falls retune for hard foot contacts first.
 * The transient bias of the velocity solver itself stays at any slop: it shrinks with more iterations
 * or substeps (tests/integration/world/mirror.real.test.ts).
 */
export const DEFAULT_PENETRATION_SLOP = 0.02;

export interface BackendOptions {
  readonly gravity?: Vec3; // default (0, -9.81, 0)
  /** Collision + solver substeps per `step`. Default 2. */
  readonly substeps?: number;
  readonly velocityIterations?: number; // default DEFAULT_VELOCITY_ITERATIONS (40)
  readonly positionIterations?: number; // default 4
  /** Contact penetration slop (m). Default DEFAULT_PENETRATION_SLOP (2 cm, Jolt's). */
  readonly penetrationSlop?: number;
  /**
   * Remove ghost contacts of dynamic bodies with the internal edges of a mesh / height field (Jolt
   * mEnhancedInternalEdgeRemoval). Default false. Needed with a penetration slop of 1 mm or less on height fields
   * (rough ground): without it box feet chatter on the triangle edges (DEFAULT_PENETRATION_SLOP).
   */
  readonly enhancedInternalEdgeRemoval?: boolean;
  /** Upper bounds, for preallocation. */
  readonly maxBodies?: number; // default 2048
  readonly maxContacts?: number; // default 4096 (contact buffer capacity; extra contacts are dropped)
}

export interface PhysicsBackend {
  readonly capabilities: BackendCapabilities;

  // ---- bodies -------------------------------------------------------------
  createBody(desc: BodyDesc): BodyId;
  removeBody(body: BodyId): void;
  /** Enable/disable collision between two bodies of the same group. */
  setPairCollision(a: BodyId, b: BodyId, enabled: boolean): void;
  setMotionType(body: BodyId, motion: MotionType): void;
  /** Teleport (no velocity implied). Wakes the body. */
  setBodyPose(body: BodyId, position: Vec3, rotation: Quat): void;
  setBodyVelocity(body: BodyId, linear: Vec3, angular: Vec3): void;
  /** Kinematic bodies: move so the pose is reached at the end of the next `step(dt)`. */
  moveKinematic(body: BodyId, position: Vec3, rotation: Quat, dt: number): void;
  /**
   * Optional (addition for animated locomotion; Jolt provides it): while `body` is KINEMATIC, also find its contacts with
   * static and other kinematic bodies (Jolt Body::SetCollideKinematicVsNonDynamic). Such contacts are reported in
   * `contacts` like any other (point, normal, separation, closing speed) but never solved: their normal impulse is 0 and
   * nothing is pushed. Lets a kinematically animated character sense the ground under its feet and a wall it walks into.
   * Contacts with dynamic bodies are found and solved whatever this flag says. Default off; no effect on dynamic bodies.
   */
  setKinematicContacts?(body: BodyId, enabled: boolean): void;
  setFriction(body: BodyId, friction: number): void;
  setGravityFactor(body: BodyId, factor: number): void;
  wake(body: BodyId): void;
  isActive(body: BodyId): boolean;
  /**
   * Optional: whether the engine may put this body to sleep (BodyDesc.allowSleep at runtime).
   * Disallowing also wakes a sleeping dynamic body. No-op for unchanged values and non-dynamic bodies.
   *
   * The world's policy (createWorld, applySleepPolicy): a character's bodies may sleep only while it is
   * limp, i.e. every joint motor is off (tone 0) and no assist acts: a dead body at rest. Any toned
   * character always simulates, even when idle. Cost (2 substeps x 40 velocity iterations, median
   * physics per step):
   *   - 6 statues at rest-pose tone 1: 0.02 ms -> 2.2 ms;
   *   - 6 bodies lying at tone 0.3: 0.03 -> 2.6 ms;
   *   - 6 characters balancing under bodyBalanceB: 2.2 ms either way (they never slept);
   *   - 6 limp bodies lying: about 0.03 ms (they still sleep).
   * Budget hosts for every toned character as fully active.
   */
  setAllowSleep?(body: BodyId, allow: boolean): void;

  /** Write STATE_STRIDE floats per listed body into `out`. */
  readStates(bodies: Int32Array, out: Float32Array): void;
  /** Write POSE_STRIDE floats per listed body into `out`. */
  readPoses(bodies: Int32Array, out: Float32Array): void;

  /**
   * Optional: everything except contacts and joints that changes the momentum of each listed body,
   * so a caller can close a body's momentum balance (the world's ground-reaction estimate). Pure
   * read, allocation-free. BODY_EXTERNALS_STRIDE floats per body:
   *   0      linear damping c (1/s): every step changes v by ≈ −c·v·dt (0 unless dynamic)
   *   1      angular damping c_a (1/s): ω changes by ≈ −c_a·ω·dt
   *   2..4   gravity acceleration applied to the body (world, m/s²; gravity × its gravity factor)
   *   5..7   external impulse (N·s, world) of API calls: forces consumed by the last `step`
   *          (addForce · its dt) + impulses applied (applyImpulse) since that step ended
   *   8..10  same, angular, about the body's centre of mass (N·m·s): addTorque / point-force
   *          moments · dt + applyAngularImpulse / point-impulse moments
   *   11     flags: 1 = dynamic, 2 = pose, velocity or motion type was set (setBodyPose,
   *          setBodyVelocity, setMotionType) since the last step ended, 4 = dynamic body asleep
   *          (inactive) now; the engine zeroes a body's velocity when it puts it to sleep, so the
   *          velocity change of the step in which that happened is not physical
   *   12     number of joints attached to the body
   * The "since the last step ended" parts are what a reader that reads body states right before
   * each step (as World.step does) sees between two reads.
   */
  readBodyExternals?(bodies: Int32Array, out: Float32Array): void;
  /** Impulse in N·s at a world point (default: centre of mass). Wakes the body. */
  applyImpulse(body: BodyId, impulse: Vec3, worldPoint?: Vec3): void;
  applyAngularImpulse(body: BodyId, impulse: Vec3): void;
  /** Force (N) / torque (N·m) accumulated for the next `step` only. */
  addForce(body: BodyId, force: Vec3, worldPoint?: Vec3): void;
  addTorque(body: BodyId, torque: Vec3): void;

  // ---- joints -------------------------------------------------------------
  createJoint(desc: JointDesc): JointId;
  removeJoint(joint: JointId): void;
  /**
   * Target orientation of the child relative to the parent: q = parent⁻¹ · child
   * (both world orientations). For hinges the component about the hinge axis is
   * used. `quats` holds 4 floats per listed joint. Backends skip unchanged values.
   */
  setJointTargets(joints: Int32Array, quats: Float32Array): void;
  /**
   * Drive parameters, 3 floats per listed joint: stiffness (N·m/rad), damping
   * (N·m·s/rad), max torque (N·m). Stiffness 0 switches the motor off (the joint
   * is then limp apart from `setJointFriction`). Backends skip unchanged values.
   */
  setJointDrives(joints: Int32Array, params: Float32Array): void;
  /** Passive resistance torque (N·m) opposing joint motion. */
  setJointFriction(joint: JointId, torque: number): void;
  /** Current child-relative-to-parent orientation, 4 floats per listed joint. */
  readJointRotations(joints: Int32Array, out: Float32Array): void;
  /**
   * Constraint impulses applied during the last step, 6 floats per listed joint:
   * linear xyz (N·s, world, on the child) then angular xyz (N·m·s, world).
   */
  readJointReactions(joints: Int32Array, out: Float32Array): void;
  /**
   * Optional (debug telemetry): torque the joint MOTOR (muscle drive) applied in the last
   * substep of the last step, 4 floats per listed joint: world torque on the child xyz (N·m)
   * and a saturation flag (1 when any motor axis was at its max-torque limit, else 0).
   * Zeros for joints whose motor is off. Joint limits and friction are not included.
   */
  readJointMotorTorques?(joints: Int32Array, out: Float32Array): void;
  /** Distance (m) between the two bodies' anchor points: constraint drift. */
  jointSeparation(joint: JointId): number;
  isJointBroken(joint: JointId): boolean;

  // ---- queries ------------------------------------------------------------
  /** `direction` must be unit length. Returns false (leaving `out` untouched) on a miss. */
  raycast(origin: Vec3, direction: Vec3, maxDistance: number, filter: QueryFilter | null, out: QueryHit): boolean;
  sphereCast(origin: Vec3, radius: number, direction: Vec3, maxDistance: number, filter: QueryFilter | null, out: QueryHit): boolean;

  // ---- stepping -----------------------------------------------------------
  /** Advance by `dt` (callers use FIXED_DT), then refresh `contacts`. */
  step(dt: number): void;
  readonly contacts: ContactBuffer;
  /** Base substeps per step. */
  setSubsteps(substeps: number): void;
  /**
   * Temporarily raise quality: the next `frames` steps use at least `substeps`
   * substeps. Overlapping requests keep the larger values. Callers use this
   * around violent events (hard impulses, fast falls about to hit the ground).
   */
  boostSubsteps(substeps: number, frames: number): void;
  /**
   * Raise the base for the NEXT step only: it uses at least `substeps`
   * substeps, as if the base were max(base, substeps), without the extra
   * settings a boost brings (e.g. Jolt's boost position iterations). A boost
   * still applies on top (the larger wins). Several calls before one step keep
   * the largest. Used by the world for behaviours' substep requests
   * (ControlFrame.minSubsteps). The Jolt backend always provides it; optional
   * only so that older hand-made backends still type-check (callers fall back
   * to `boostSubsteps(substeps, 1)`).
   */
  requestSubsteps?(substeps: number): void;
  /**
   * Base solver velocity iterations per substep (BackendOptions.velocityIterations), changeable
   * at runtime; values < 1 are ignored. The Jolt backend always provides it; optional only so
   * that older hand-made backends still type-check.
   */
  setVelocityIterations?(iterations: number): void;
  /**
   * Like requestSubsteps for solver velocity iterations: the NEXT step uses at least this many
   * per substep; several calls before one step keep the largest. Used by the world for
   * ControlFrame.minVelocityIterations. Jolt provides it (same optionality rule).
   */
  requestVelocityIterations?(iterations: number): void;
  /** Velocity iterations per substep the last `step` used (Jolt provides it; same optionality rule). */
  readonly lastVelocityIterations?: number;
  /** Substeps the last `step` actually used. */
  readonly lastSubsteps: number;

  /** Free all native memory. */
  dispose(): void;
}

export type CreateBackend = (options?: BackendOptions) => Promise<PhysicsBackend>;
