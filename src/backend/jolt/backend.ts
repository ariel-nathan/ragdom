/**
 * Jolt Physics implementation of PhysicsBackend (src/backend/types.ts).
 *
 * Design notes
 * ------------
 * - Bodies and constraints are created individually (not Jolt's Ragdoll class:
 *   RagdollSettings::Stabilize rewrites masses and DriveToPoseUsingMotors mis-tracked
 *   in the Phase 0 spike).
 * - Handles are dense small integers from free lists; Jolt objects are kept in
 *   per-handle records. Hot paths (step, readStates, readPoses, setJointTargets,
 *   setJointDrives, readJointRotations) reuse scratch Jolt Vec3/RVec3/Quat objects
 *   and never allocate JS or Jolt objects; target/drive values are cached and
 *   unchanged ones are skipped.
 * - Layers: object layers world(0) / character(1) / prop(2); broadphase layers
 *   static(0) / moving(1). world-world pairs never collide; everything else does.
 * - Collision groups: one Jolt GroupFilterTable per non-negative group id (sub-group =
 *   slot of the body inside its group). Different group ids always collide (that is
 *   GroupFilterTable's rule); `setPairCollision` toggles one bit of the group's table.
 * - Contacts come from a ContactListenerJS. The wasm-compat build is single threaded,
 *   so the callbacks run synchronously inside `jolt.Step` on this thread; they only
 *   read body state (no BodyInterface calls, which would try to lock). Jolt invokes the
 *   callbacks once per collision step (substep); entries are keyed by
 *   (bodyA, bodyB, subShape1, subShape2) and only the FIRST time a manifold is seen in a
 *   step is it recorded (points, depth, approach speed before the solver acted on it);
 *   later substeps' callbacks for it return immediately, so the listener cost does not
 *   grow with the substep count. Jolt reports a manifold at the pose of the collision step
 *   that found it (the first substep: the START-of-step pose, i.e. one step behind the states
 *   read after the step). The point is therefore stored in body A's frame and moved with A's
 *   end-of-step transform in finishContacts, so contact points, depth and the body states all
 *   describe the same (end-of-step) instant. Sleeping pairs generate no
 *   callbacks, so the previous step's entries are carried over for pairs in which
 *   neither body is active (a resting foot therefore appears every step).
 * - Contact impulses are not exposed by Jolt's listener API: capabilities.contactImpulses
 *   is false and the impulse slot is 0.
 */
import type Jolt from 'jolt-physics';
import type { Quat, Vec3 } from '../../core/types.js';
import { POSE_STRIDE, STATE_STRIDE } from '../../core/types.js';
import type {
  BackendCapabilities,
  BackendOptions,
  BodyDesc,
  BodyId,
  BodyLayer,
  ContactBuffer,
  CreateBackend,
  JointDesc,
  JointId,
  MotionType,
  PhysicsBackend,
  QueryFilter,
  QueryHit,
} from '../types.js';
import { BODY_EXTERNALS_STRIDE, CONTACT_STRIDE, DEFAULT_PENETRATION_SLOP, DEFAULT_VELOCITY_ITERATIONS } from '../types.js';
import { loadJolt, type JoltModule } from './loader.js';
import { makeShape } from './shapes.js';
import { hypot2, hypot3, hypot4 } from '../../core/math.js';

const OL_WORLD = 0;
const OL_CHARACTER = 1;
const OL_PROP = 2;
const NUM_OL = 3;
/**
 * Query-only object layers, one per non-empty layer mask m (bit i = object layer i): layer
 * NUM_OL + m - 1 collides with exactly the layers in m. No body is ever put on them; they exist so
 * a query's layer mask can be a native DefaultObjectLayerFilter instead of an ObjectLayerFilterJS,
 * whose WASM -> JS callback per candidate body allocated on the JS heap (about 150 B per cast).
 * They map to the moving broad-phase layer, which every body layer already collides with, so the
 * object-vs-broad-phase table for the body layers is unchanged.
 */
const NUM_OL_ALL = NUM_OL + (1 << NUM_OL) - 1;
const BP_STATIC = 0;
const BP_MOVING = 1;

const GROUP_INITIAL_CAPACITY = 64;

const layerIndex = (l: BodyLayer): number => (l === 'world' ? OL_WORLD : l === 'character' ? OL_CHARACTER : OL_PROP);

/**
 * Allocation-free "views": detached Emscripten wrapper objects (created with
 * Object.create, so they are NOT in Emscripten's per-class wrapper cache) whose native
 * address we re-point at will. Used to read the ContactManifold / BodyID pointers Jolt
 * hands to the JS callbacks without creating (and permanently caching) a wrapper per
 * address. `ptrKey` is the minified property holding the address, detected once.
 */
let ptrKey = '';
let manifoldOffsets: { n: number; p: number; s1: number; s2: number } | null = null;
function initViews(J: JoltModule): void {
  if (ptrKey) return;
  const probe = new J.Vec3(1, 2, 3);
  const p = J.getPointer(probe);
  const rec = probe as unknown as Record<string, unknown>;
  ptrKey = Object.keys(rec).find((k) => rec[k] === p) ?? '';
  J.destroy(probe);
  if (!ptrKey) throw new Error('jolt backend: cannot find the wrapper pointer property');
  // Member offsets inside ContactManifold (getters return pointers into the object).
  const m = new J.ContactManifold();
  const base = J.getPointer(m);
  manifoldOffsets = {
    n: J.getPointer(m.get_mWorldSpaceNormal()) - base,
    p: J.getPointer(m.get_mRelativeContactPointsOn1()) - base,
    s1: J.getPointer(m.get_mSubShapeID1()) - base,
    s2: J.getPointer(m.get_mSubShapeID2()) - base,
  };
  J.destroy(m);
}
/** A detached wrapper of class C pointing nowhere yet. */
function makeView<C extends new (...args: never[]) => unknown>(Class: C): InstanceType<C> {
  const o = Object.create(Class.prototype) as Record<string, number>;
  o[ptrKey] = 0;
  return o as unknown as InstanceType<C>;
}
/** Re-point a view at another native address. */
const setPtr = (o: unknown, p: number): void => void ((o as Record<string, number>)[ptrKey] = p);

interface BodyRec {
  readonly body: Jolt.Body;
  readonly id: Jolt.BodyID;
  readonly ptr: number;
  readonly joltIndex: number;
  readonly name: string;
  motion: MotionType;
  readonly layer: BodyLayer;
  readonly group: number;
  sub: number;
  readonly userData: number;
  readonly report: boolean;
  readonly joints: Set<number>;
  readonly linDamp: number;
  readonly angDamp: number;
  gravityFactor: number;
  /** Pose / velocity / motion type set through the API since the end of the last step. */
  overwritten: boolean;
}

const enum JK {
  SwingTwist = 0,
  Hinge = 1,
  Point = 2,
  Fixed = 3,
}

interface JointRec {
  readonly kind: JK;
  readonly name: string;
  readonly parent: number; // handle or -1 (world)
  readonly child: number;
  readonly constraint: Jolt.TwoBodyConstraint;
  readonly st: Jolt.SwingTwistConstraint | null;
  readonly hinge: Jolt.HingeConstraint | null;
  readonly point: Jolt.PointConstraint | null;
  readonly six: Jolt.SixDOFConstraint | null;
  readonly motors: Jolt.MotorSettings[];
  readonly springs: Jolt.SpringSettings[];
  /** Anchor in the parent body frame (world frame when parent = -1) and in the child body frame. */
  readonly anchor1: Float64Array;
  readonly anchor2: Float64Array;
  /** Swing-twist: constraint frame -> child body rotation (Jolt's mConstraintToBody2). */
  readonly c2: Float64Array;
  /** Hinge: axis in the parent / child body frames; rest relative rotation q1⁻¹q2; limits (rad). */
  readonly axis1: Float64Array;
  readonly axis2: Float64Array;
  readonly restRel: Float64Array;
  readonly hMin: number;
  readonly hMax: number;
  readonly maxForce: number;
  broken: boolean;
  motorOn: boolean;
  readonly lastTarget: Float64Array;
  readonly lastDrive: Float64Array;
}

interface GroupRec {
  table: Jolt.GroupFilterTable;
  capacity: number;
  /** sub-group slot -> body handle (-1 = free) */
  members: number[];
  /** disabled pairs, key = lo * 65536 + hi (sub-group slots) */
  disabled: Set<number>;
  /** native "ignore this group's bodies" query filter (replaces a JS callback filter), rebuilt when `ignoreDirty` */
  ignore: Jolt.IgnoreMultipleBodiesFilter;
  ignoreDirty: boolean;
}

class ContactBufferImpl implements ContactBuffer {
  count = 0;
  readonly bodyA: Int32Array;
  readonly bodyB: Int32Array;
  readonly data: Float32Array;
  /**
   * Internal: contact point in body A's frame (relative to its centre of mass) at the moment the
   * manifold was recorded, used by finishContacts to move the point to A's end-of-step pose.
   * NaN in slot 0 = A is static (nothing to re-project).
   */
  readonly local: Float64Array;
  /** Internal: the same point in body B's frame (relative to its COM); NaN in slot 0 = B static. */
  readonly localB: Float64Array;
  /** Signed separation along the normal at bodyA's end-of-step pose (contract: ContactBuffer.separation). */
  readonly separation: Float32Array;
  /** Closing speed from the start-of-step velocities (contract: ContactBuffer.closingSpeed). */
  readonly closingSpeed: Float32Array;
  constructor(cap: number) {
    this.bodyA = new Int32Array(cap);
    this.bodyB = new Int32Array(cap);
    this.data = new Float32Array(cap * CONTACT_STRIDE);
    this.local = new Float64Array(cap * 3);
    this.localB = new Float64Array(cap * 3);
    this.separation = new Float32Array(cap);
    this.closingSpeed = new Float32Array(cap);
  }
}

/** Jolt's Vec3::GetNormalizedPerpendicular, replicated so reaction axes match the solver's. */
function perpendicular(v: Float64Array, out: Float64Array): void {
  // (vector in an array: double arguments of a call that is not inlined are boxed)
  const x = v[0]!, y = v[1]!, z = v[2]!;
  if (Math.abs(x) > Math.abs(y)) {
    const l = hypot2(x, z);
    out[0] = z / l;
    out[1] = 0;
    out[2] = -x / l;
  } else {
    const l = hypot2(y, z);
    out[0] = 0;
    out[1] = z / l;
    out[2] = -y / l;
  }
}

// ---- small allocation-free quaternion helpers on Float64Array ------------------------------
function qmulInto(a: ArrayLike<number>, b: ArrayLike<number>, out: Float64Array): void {
  const ax = a[0]!, ay = a[1]!, az = a[2]!, aw = a[3]!;
  const bx = b[0]!, by = b[1]!, bz = b[2]!, bw = b[3]!;
  out[0] = aw * bx + ax * bw + ay * bz - az * by;
  out[1] = aw * by - ax * bz + ay * bw + az * bx;
  out[2] = aw * bz + ax * by - ay * bx + az * bw;
  out[3] = aw * bw - ax * bx - ay * by - az * bz;
}
/** out = conj(a) * b */
function qconjmulInto(a: ArrayLike<number>, b: ArrayLike<number>, out: Float64Array): void {
  const ax = -a[0]!, ay = -a[1]!, az = -a[2]!, aw = a[3]!;
  const bx = b[0]!, by = b[1]!, bz = b[2]!, bw = b[3]!;
  out[0] = aw * bx + ax * bw + ay * bz - az * by;
  out[1] = aw * by - ax * bz + ay * bw + az * bx;
  out[2] = aw * bz + ax * by - ay * bx + az * bw;
  out[3] = aw * bw - ax * bx - ay * by - az * bz;
}
/** out = a * conj(b) */
function qmulconjInto(a: ArrayLike<number>, b: ArrayLike<number>, out: Float64Array): void {
  const ax = a[0]!, ay = a[1]!, az = a[2]!, aw = a[3]!;
  const bx = -b[0]!, by = -b[1]!, bz = -b[2]!, bw = b[3]!;
  out[0] = aw * bx + ax * bw + ay * bz - az * by;
  out[1] = aw * by - ax * bz + ay * bw + az * bx;
  out[2] = aw * bz + ax * by - ay * bx + az * bw;
  out[3] = aw * bw - ax * bx - ay * by - az * bz;
}
function qrotInto(q: ArrayLike<number>, x: number, y: number, z: number, out: Float64Array, o = 0): void {
  const qx = q[0]!, qy = q[1]!, qz = q[2]!, qw = q[3]!;
  const tx = 2 * (qy * z - qz * y);
  const ty = 2 * (qz * x - qx * z);
  const tz = 2 * (qx * y - qy * x);
  out[o] = x + qw * tx + (qy * tz - qz * ty);
  out[o + 1] = y + qw * ty + (qz * tx - qx * tz);
  out[o + 2] = z + qw * tz + (qx * ty - qy * tx);
}
/** Quaternion from orthonormal basis columns (same as core/math qFromBasis). */
function qFromBasis(cx: ArrayLike<number>, cy: ArrayLike<number>, cz: ArrayLike<number>, out: Float64Array): void {
  const m00 = cx[0]!, m10 = cx[1]!, m20 = cx[2]!;
  const m01 = cy[0]!, m11 = cy[1]!, m21 = cy[2]!;
  const m02 = cz[0]!, m12 = cz[1]!, m22 = cz[2]!;
  const tr = m00 + m11 + m22;
  let x: number, y: number, z: number, w: number;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1) * 2;
    x = (m21 - m12) / s; y = (m02 - m20) / s; z = (m10 - m01) / s; w = 0.25 * s;
  } else if (m00 > m11 && m00 > m22) {
    const s = Math.sqrt(1 + m00 - m11 - m22) * 2;
    x = 0.25 * s; y = (m01 + m10) / s; z = (m02 + m20) / s; w = (m21 - m12) / s;
  } else if (m11 > m22) {
    const s = Math.sqrt(1 + m11 - m00 - m22) * 2;
    x = (m01 + m10) / s; y = 0.25 * s; z = (m12 + m21) / s; w = (m02 - m20) / s;
  } else {
    const s = Math.sqrt(1 + m22 - m00 - m11) * 2;
    x = (m02 + m20) / s; y = (m12 + m21) / s; z = 0.25 * s; w = (m10 - m01) / s;
  }
  const l = hypot4(x, y, z, w);
  out[0] = x / l; out[1] = y / l; out[2] = z / l; out[3] = w / l;
}
function norm3(v: readonly number[]): [number, number, number] {
  const l = hypot3(v[0]!, v[1]!, v[2]!);
  if (!(l > 0)) throw new Error('jolt backend: zero-length axis');
  return [v[0]! / l, v[1]! / l, v[2]! / l];
}
function cross3(a: readonly number[], b: readonly number[]): [number, number, number] {
  return [a[1]! * b[2]! - a[2]! * b[1]!, a[2]! * b[0]! - a[0]! * b[2]!, a[0]! * b[1]! - a[1]! * b[0]!];
}
function rotVecToQuat(rx: number, ry: number, rz: number): [number, number, number, number] {
  const a = hypot3(rx, ry, rz);
  if (a < 1e-12) return [0, 0, 0, 1];
  const s = Math.sin(a / 2) / a;
  return [rx * s, ry * s, rz * s, Math.cos(a / 2)];
}
function rot3(q: readonly number[], v: readonly number[]): [number, number, number] {
  const o = new Float64Array(3);
  qrotInto(q, v[0]!, v[1]!, v[2]!, o);
  return [o[0]!, o[1]!, o[2]!];
}

/** Jolt-specific extras on top of the contract's BackendOptions. */
export interface JoltBackendOptions extends BackendOptions {
  /**
   * Position (constraint-drift) iterations per substep used while a `boostSubsteps`
   * request is active. Joint limits are enforced at position level, so violent events
   * gain more from these than from extra substeps. Default 10. 0 = keep the base value.
   */
  readonly boostPositionIterations?: number;
  /** Experiment: raw Jolt PhysicsSettings fields (e.g. { mBaumgarte: 0.1 }) applied after the defaults. */
  readonly physicsSettings?: Readonly<Record<string, number | boolean>>;
}

export const createJoltBackend: CreateBackend = async (options?: BackendOptions): Promise<PhysicsBackend> => {
  const J = await loadJolt();
  initViews(J);
  return new JoltBackend(J, options ?? {});
};

class JoltBackend implements PhysicsBackend {
  readonly capabilities: BackendCapabilities = { name: 'jolt', contactImpulses: false, jointReactions: true, deterministic: true };

  private readonly J: JoltModule;
  private readonly jolt: Jolt.JoltInterface;
  private readonly ps: Jolt.PhysicsSystem;
  private readonly bi: Jolt.BodyInterface;
  private readonly npq: Jolt.NarrowPhaseQuery;
  private readonly maxBodies: number;
  private readonly maxContacts: number;

  private readonly bodies: (BodyRec | null)[] = [];
  private readonly freeBodies: number[] = [];
  private readonly joltIndexToHandle: Int32Array;
  private readonly ptrToHandle = new Map<number, number>();
  private readonly joints: (JointRec | null)[] = [];
  private readonly freeJoints: number[] = [];
  private readonly breakable = new Set<number>();
  private readonly groups = new Map<number, GroupRec>();

  private baseSubsteps: number;
  private readonly phys: Jolt.PhysicsSettings;
  private readonly basePosIter: number;
  private readonly edgeRemoval: boolean;
  private readonly boostPosIter: number;
  private curPosIter: number;
  private baseVelIter: number;
  private curVelIter: number;
  /** One-step velocity-iteration raise from requestVelocityIterations (0 = none); cleared by step(). */
  private reqVelIter = 0;
  lastVelocityIterations = 0;
  private boostSub = 0;
  private boostFrames = 0;
  /** One-step base raise from requestSubsteps (0 = none); cleared by step(). */
  private reqSub = 0;
  lastSubsteps = 0;
  private lastDt = 0;
  private disposed = false;
  private readonly gravity = new Float64Array(3);
  // forces of the current step (re-applied per substep when substeps run as separate Jolt steps)
  private readonly forceBody = new Int32Array(4096);
  private readonly forceKind = new Uint8Array(4096);
  private readonly forceData = new Float64Array(4096 * 6);
  private forceCount = 0;

  // scratch
  private readonly sV: Jolt.Vec3;
  private readonly sV2: Jolt.Vec3;
  private readonly sR: Jolt.RVec3;
  private readonly sQ: Jolt.Quat;
  private readonly fq1 = new Float64Array(4);
  private readonly fq2 = new Float64Array(4);
  private readonly fq3 = new Float64Array(4);
  private readonly fv1 = new Float64Array(3);
  private readonly fv2 = new Float64Array(3);
  private readonly fv3 = new Float64Array(3);
  private readonly fv4 = new Float64Array(3);

  // contacts
  private front: ContactBufferImpl;
  private back: ContactBufferImpl;
  private listener: Jolt.ContactListenerJS | null = null;
  private readonly manifold: Jolt.ContactManifold;
  private readonly nView: Jolt.Vec3;
  private readonly pointsView: Jolt.ContactPoints;
  private readonly s1View: Jolt.SubShapeID;
  private readonly s2View: Jolt.SubShapeID;
  private readonly offN: number;
  private readonly offP: number;
  private readonly offS1: number;
  private readonly offS2: number;
  private readonly htMask: number;
  private readonly htPair: Int32Array;
  private readonly htS1: Int32Array;
  private readonly htS2: Int32Array;
  private readonly htGen: Int32Array;
  private gen = 1;

  // queries
  private readonly rray: Jolt.RRayCast;
  private readonly rayOrigin: Jolt.RVec3;
  private readonly rayDir: Jolt.Vec3;
  private readonly raySettings: Jolt.RayCastSettings;
  private readonly rayCollector: Jolt.CastRayClosestHitCollisionCollector;
  private readonly shapeSettings: Jolt.ShapeCastSettings;
  private readonly shapeCollector: Jolt.CastShapeClosestHitCollisionCollector;
  private readonly zeroR: Jolt.RVec3;
  private readonly oneV: Jolt.Vec3;
  private readonly bpAll: Jolt.BroadPhaseLayerFilter;
  private readonly olAll: Jolt.ObjectLayerFilter;
  private readonly bodyAll: Jolt.BodyFilter;
  private readonly shapeAll: Jolt.ShapeFilter;
  /** native object-layer filters per layer mask (index = mask, 0 unused), see NUM_OL_ALL */
  private readonly olMask: Jolt.ObjectLayerFilter[] = [];
  /** prepareFilter's result (fields, so no object is allocated per query) */
  private fOl!: Jolt.ObjectLayerFilter;
  private fBody!: Jolt.BodyFilter;
  private sphere: Jolt.SphereShape | null = null;
  private sphereRadius = -1;

  constructor(J: JoltModule, o: BackendOptions) {
    this.J = J;
    this.maxBodies = o.maxBodies ?? 2048;
    this.maxContacts = o.maxContacts ?? 4096;
    this.baseSubsteps = Math.max(1, Math.floor(o.substeps ?? 2));

    // ---- layers ----
    const objectFilter = new J.ObjectLayerPairFilterTable(NUM_OL_ALL);
    objectFilter.EnableCollision(OL_WORLD, OL_CHARACTER);
    objectFilter.EnableCollision(OL_WORLD, OL_PROP);
    objectFilter.EnableCollision(OL_CHARACTER, OL_CHARACTER);
    objectFilter.EnableCollision(OL_CHARACTER, OL_PROP);
    objectFilter.EnableCollision(OL_PROP, OL_PROP);
    for (let m = 1; m < 1 << NUM_OL; m++) {
      for (let l = 0; l < NUM_OL; l++) if ((m >> l) & 1) objectFilter.EnableCollision(NUM_OL + m - 1, l);
    }
    const bpStatic = new J.BroadPhaseLayer(BP_STATIC);
    const bpMoving = new J.BroadPhaseLayer(BP_MOVING);
    const bpInterface = new J.BroadPhaseLayerInterfaceTable(NUM_OL_ALL, 2);
    bpInterface.MapObjectToBroadPhaseLayer(OL_WORLD, bpStatic);
    bpInterface.MapObjectToBroadPhaseLayer(OL_CHARACTER, bpMoving);
    bpInterface.MapObjectToBroadPhaseLayer(OL_PROP, bpMoving);
    for (let q = NUM_OL; q < NUM_OL_ALL; q++) bpInterface.MapObjectToBroadPhaseLayer(q, bpMoving);
    J.destroy(bpStatic);
    J.destroy(bpMoving);
    const bpFilter = new J.ObjectVsBroadPhaseLayerFilterTable(bpInterface, 2, objectFilter, NUM_OL_ALL);
    const settings = new J.JoltSettings();
    settings.mObjectLayerPairFilter = objectFilter;
    settings.mBroadPhaseLayerInterface = bpInterface;
    settings.mObjectVsBroadPhaseLayerFilter = bpFilter;
    settings.mMaxBodies = this.maxBodies;
    settings.mMaxBodyPairs = Math.max(4096, this.maxBodies * 8);
    settings.mMaxContactConstraints = Math.max(4096, this.maxBodies * 4);
    this.jolt = new J.JoltInterface(settings); // owns the layer filters from here on
    this.olMask.push(null as unknown as Jolt.ObjectLayerFilter);
    for (let m = 1; m < 1 << NUM_OL; m++) this.olMask.push(new J.DefaultObjectLayerFilter(objectFilter, NUM_OL + m - 1));
    J.destroy(settings);
    this.ps = this.jolt.GetPhysicsSystem();
    this.bi = this.ps.GetBodyInterface();
    this.npq = this.ps.GetNarrowPhaseQuery();

    const phys = new J.PhysicsSettings();
    phys.mNumVelocitySteps = o.velocityIterations ?? DEFAULT_VELOCITY_ITERATIONS;
    phys.mNumPositionSteps = o.positionIterations ?? 4;
    phys.mBaumgarte = 0.2;
    phys.mPenetrationSlop = Math.max(0, o.penetrationSlop ?? DEFAULT_PENETRATION_SLOP);
    const raw = (o as JoltBackendOptions).physicsSettings;
    if (raw) for (const k of Object.keys(raw)) (phys as unknown as Record<string, number | boolean>)[k] = raw[k]!;
    this.ps.SetPhysicsSettings(phys);
    this.phys = phys;
    this.basePosIter = phys.mNumPositionSteps;
    this.edgeRemoval = o.enhancedInternalEdgeRemoval ?? false;
    this.boostPosIter = Math.max(0, Math.floor((o as JoltBackendOptions).boostPositionIterations ?? 10));
    this.curPosIter = this.basePosIter;
    this.baseVelIter = Math.max(1, Math.floor(phys.mNumVelocitySteps));
    this.curVelIter = phys.mNumVelocitySteps;

    this.sV = new J.Vec3(0, 0, 0);
    this.sV2 = new J.Vec3(0, 0, 0);
    this.sR = new J.RVec3(0, 0, 0);
    this.sQ = new J.Quat(0, 0, 0, 1);
    const g = o.gravity ?? [0, -9.81, 0];
    this.sV.Set(g[0], g[1], g[2]);
    this.ps.SetGravity(this.sV);
    this.gravity[0] = g[0]; this.gravity[1] = g[1]; this.gravity[2] = g[2];

    this.joltIndexToHandle = new Int32Array(this.maxBodies + 8).fill(-1);

    // ---- contacts ----
    this.front = new ContactBufferImpl(this.maxContacts);
    this.back = new ContactBufferImpl(this.maxContacts);
    this.manifold = makeView(J.ContactManifold);
    this.nView = makeView(J.Vec3);
    this.pointsView = makeView(J.ContactPoints);
    this.s1View = makeView(J.SubShapeID);
    this.s2View = makeView(J.SubShapeID);
    const off = manifoldOffsets!;
    this.offN = off.n;
    this.offP = off.p;
    this.offS1 = off.s1;
    this.offS2 = off.s2;
    let ht = 1;
    while (ht < this.maxContacts * 2) ht <<= 1;
    this.htMask = ht - 1;
    this.htPair = new Int32Array(ht);
    this.htS1 = new Int32Array(ht);
    this.htS2 = new Int32Array(ht);
    this.htGen = new Int32Array(ht);

    // ---- queries ----
    this.rray = new J.RRayCast();
    this.rayOrigin = this.rray.get_mOrigin();
    this.rayDir = this.rray.get_mDirection();
    this.raySettings = new J.RayCastSettings();
    this.rayCollector = new J.CastRayClosestHitCollisionCollector();
    this.shapeSettings = new J.ShapeCastSettings();
    this.shapeCollector = new J.CastShapeClosestHitCollisionCollector();
    this.zeroR = new J.RVec3(0, 0, 0);
    this.oneV = new J.Vec3(1, 1, 1);
    this.bpAll = new J.BroadPhaseLayerFilter();
    this.olAll = new J.ObjectLayerFilter();
    this.bodyAll = new J.BodyFilter();
    this.shapeAll = new J.ShapeFilter();
    this.fOl = this.olAll;
    this.fBody = this.bodyAll;
  }

  // =====================================================================================
  // bodies
  // =====================================================================================

  createBody(desc: BodyDesc): BodyId {
    this.alive();
    const J = this.J;
    const dynamicCapable = desc.motion !== 'static';
    const shape = makeShape(J, desc.shape, dynamicCapable);
    const motion = desc.motion === 'static' ? J.EMotionType_Static : desc.motion === 'kinematic' ? J.EMotionType_Kinematic : J.EMotionType_Dynamic;
    const layer = layerIndex(desc.layer);
    const bcs = new J.BodyCreationSettings(shape, this.setR(desc.position), this.setQ(desc.rotation), motion, layer);
    bcs.mFriction = desc.friction ?? 0.8;
    bcs.mRestitution = desc.restitution ?? 0;
    bcs.mLinearDamping = desc.linearDamping ?? 0.05;
    bcs.mAngularDamping = desc.angularDamping ?? 0.05;
    bcs.mMaxAngularVelocity = desc.maxAngularVelocity ?? 47;
    bcs.mAllowSleeping = desc.allowSleep ?? true;
    if (desc.ccd) bcs.mMotionQuality = J.EMotionQuality_LinearCast;
    if (this.edgeRemoval && desc.motion === 'dynamic') bcs.mEnhancedInternalEdgeRemoval = true;
    const meshLike = desc.shape.kind === 'mesh' || desc.shape.kind === 'heightField';
    if (desc.motion !== 'static' || (!meshLike && desc.layer !== 'world')) bcs.mAllowDynamicOrKinematic = true;
    if (desc.mass !== undefined && desc.motion !== 'static') {
      const mp = bcs.mMassPropertiesOverride;
      mp.mMass = desc.mass;
      if (desc.inertiaDiag) {
        bcs.mOverrideMassProperties = J.EOverrideMassProperties_MassAndInertiaProvided;
        this.sV2.Set(desc.inertiaDiag[0], desc.inertiaDiag[1], desc.inertiaDiag[2]);
        mp.mInertia = J.Mat44.prototype.sScaleVec3(this.sV2);
      } else {
        bcs.mOverrideMassProperties = J.EOverrideMassProperties_CalculateInertia;
      }
    }
    const group = desc.group ?? -1;
    // BackendOptions.enhancedInternalEdgeRemoval (off by default): BodyCreationSettings.mEnhancedInternalEdgeRemoval on
    // dynamic bodies. It only removes ghost contacts with the internal edges of ONE body (mesh / height field / compound),
    // so it cannot help at seams between separate static boxes (stairs built from boxes). At the default 2 cm slop it
    // is not needed (and it worsened the sensors' bumps test then: pendulumHeight error 18.9 mm vs < 15 mm); at a
    // penetration slop of 1 mm or less it is required on height fields (see DEFAULT_PENETRATION_SLOP).
    let sub = -1;
    if (group >= 0) {
      const g = this.groupFor(group);
      sub = this.allocSub(g, group);
      const cg = new J.CollisionGroup(g.table, group, sub);
      bcs.mCollisionGroup = cg;
      J.destroy(cg);
    }
    const body = this.bi.CreateBody(bcs);
    J.destroy(bcs);
    shape.Release(); // the body holds its own reference now
    if (!body || J.getPointer(body) === 0) {
      if (group >= 0) this.groups.get(group)!.members[sub] = -1;
      throw new Error(`jolt backend: cannot create body "${desc.name}" (max bodies ${this.maxBodies} reached?)`);
    }
    const id = body.GetID();
    this.bi.AddBody(id, desc.motion === 'static' ? J.EActivation_DontActivate : J.EActivation_Activate);
    const h = this.freeBodies.length ? this.freeBodies.pop()! : this.bodies.length;
    const rec: BodyRec = {
      body, id, ptr: J.getPointer(body), joltIndex: id.GetIndex(), name: desc.name,
      motion: desc.motion, layer: desc.layer, group, sub, userData: desc.userData ?? -1,
      report: desc.reportContacts ?? false, joints: new Set(),
      linDamp: desc.linearDamping ?? 0.05, angDamp: desc.angularDamping ?? 0.05, gravityFactor: 1, overwritten: true,
    };
    this.ensureExtCapacity(h);
    for (let k = 0; k < 6; k++) {
      this.extForce[6 * h + k] = 0;
      this.extImpulse[6 * h + k] = 0;
    }
    this.touchImpulse(h); // `overwritten` (new body) is cleared after the next step
    this.bodies[h] = rec;
    this.joltIndexToHandle[rec.joltIndex] = h;
    this.ptrToHandle.set(rec.ptr, h);
    if (group >= 0) {
      const g = this.groups.get(group)!;
      g.members[sub] = h;
      g.ignoreDirty = true;
    }
    if (rec.report) this.ensureListener();
    return h;
  }

  removeBody(body: BodyId): void {
    this.alive();
    const r = this.bodyRec(body);
    for (const j of [...r.joints]) this.removeJoint(j);
    this.bi.RemoveBody(r.id);
    this.bi.DestroyBody(r.id);
    this.joltIndexToHandle[r.joltIndex] = -1;
    this.ptrToHandle.delete(r.ptr);
    if (r.group >= 0) this.freeSub(r.group, r.sub);
    this.bodies[body] = null;
    this.freeBodies.push(body);
    this.purgeContacts(this.front, body);
    this.purgeContacts(this.back, body);
  }

  setPairCollision(a: BodyId, b: BodyId, enabled: boolean): void {
    this.alive();
    const ra = this.bodyRec(a), rb = this.bodyRec(b);
    if (ra.group < 0 || ra.group !== rb.group) {
      throw new Error(`jolt backend: setPairCollision needs two bodies of the same group (got ${ra.group} and ${rb.group})`);
    }
    if (a === b) return;
    const g = this.groups.get(ra.group)!;
    const lo = Math.min(ra.sub, rb.sub), hi = Math.max(ra.sub, rb.sub);
    const key = lo * 65536 + hi;
    if (enabled) {
      g.table.EnableCollision(lo, hi);
      g.disabled.delete(key);
    } else {
      g.table.DisableCollision(lo, hi);
      g.disabled.add(key);
    }
  }

  setMotionType(body: BodyId, motion: MotionType): void {
    this.alive();
    const r = this.bodyRec(body);
    if (r.motion === motion) return;
    const J = this.J;
    const m = motion === 'static' ? J.EMotionType_Static : motion === 'kinematic' ? J.EMotionType_Kinematic : J.EMotionType_Dynamic;
    this.bi.SetMotionType(r.id, m, motion === 'static' ? J.EActivation_DontActivate : J.EActivation_Activate);
    r.motion = motion;
    this.markOverwritten(body, r);
  }

  setBodyPose(body: BodyId, position: Vec3, rotation: Quat): void {
    this.alive();
    const r = this.bodyRec(body);
    this.bi.SetPositionAndRotation(r.id, this.setR(position), this.setQ(rotation), r.motion === 'static' ? this.J.EActivation_DontActivate : this.J.EActivation_Activate);
    this.markOverwritten(body, r);
  }

  setBodyVelocity(body: BodyId, linear: Vec3, angular: Vec3): void {
    this.alive();
    const r = this.bodyRec(body);
    this.sV.Set(linear[0], linear[1], linear[2]);
    this.sV2.Set(angular[0], angular[1], angular[2]);
    this.bi.SetLinearAndAngularVelocity(r.id, this.sV, this.sV2);
    this.markOverwritten(body, r);
  }

  moveKinematic(body: BodyId, position: Vec3, rotation: Quat, dt: number): void {
    this.alive();
    const r = this.bodyRec(body);
    this.bi.MoveKinematic(r.id, this.setR(position), this.setQ(rotation), dt);
  }

  setKinematicContacts(body: BodyId, enabled: boolean): void {
    this.alive();
    const b = this.bodyRec(body).body;
    if (b.GetCollideKinematicVsNonDynamic() !== enabled) b.SetCollideKinematicVsNonDynamic(enabled);
  }

  setFriction(body: BodyId, friction: number): void {
    this.alive();
    this.bi.SetFriction(this.bodyRec(body).id, friction);
  }

  setGravityFactor(body: BodyId, factor: number): void {
    this.alive();
    const r = this.bodyRec(body);
    this.bi.SetGravityFactor(r.id, factor);
    r.gravityFactor = factor;
  }

  readBodyExternals(bodies: Int32Array, out: Float32Array): void {
    const g = this.gravity, dt = this.lastDt, F = this.extForce, I = this.extImpulse;
    for (let i = 0; i < bodies.length; i++) {
      const h = bodies[i]!;
      const r = this.bodies[h]!;
      const k = BODY_EXTERNALS_STRIDE * i;
      const dyn = r.motion === 'dynamic';
      out[k] = dyn ? r.linDamp : 0;
      out[k + 1] = dyn ? r.angDamp : 0;
      const f = dyn ? r.gravityFactor : 0;
      out[k + 2] = g[0]! * f;
      out[k + 3] = g[1]! * f;
      out[k + 4] = g[2]! * f;
      for (let c = 0; c < 6; c++) out[k + 5 + c] = F[6 * h + c]! * dt + I[6 * h + c]!;
      out[k + 11] = (dyn ? 1 : 0) | (r.overwritten ? 2 : 0) | (dyn && !r.body.IsActive() ? 4 : 0);
      out[k + 12] = r.joints.size;
    }
  }

  // ---- external-action bookkeeping for readBodyExternals (allocation-free after body creation) ----
  /** Per body handle: force xyz + torque xyz about the COM consumed by the last step (N, N·m). */
  private extForce = new Float64Array(6 * 64);
  /** Per body handle: impulse xyz + angular impulse xyz about the COM applied since the last step ended. */
  private extImpulse = new Float64Array(6 * 64);
  private extForceList = new Int32Array(64);
  private extForceN = 0;
  private extImpList = new Int32Array(64);
  private extImpN = 0;
  private extMarkF = new Uint8Array(64);
  private extMarkI = new Uint8Array(64);
  /**
   * Start-of-step velocity snapshot of the dynamic contact-reporting bodies (v xyz, ω xyz, COM xyz
   * per handle): taken in step() before Jolt integrates this step's forces / torques / gravity, so
   * it is the motion the body really had (after the previous solve and any API impulse).
   */
  private preVel = new Float64Array(9 * 64);

  private ensureExtCapacity(h: number): void {
    let cap = this.extMarkF.length;
    if (h < cap) return;
    while (cap <= h) cap *= 2;
    const grow = <T extends Float64Array | Int32Array | Uint8Array>(a: T, n: number): T => {
      const b = new (a.constructor as new (n: number) => T)(n);
      b.set(a);
      return b;
    };
    this.extForce = grow(this.extForce, 6 * cap);
    this.extImpulse = grow(this.extImpulse, 6 * cap);
    this.extForceList = grow(this.extForceList, cap);
    this.extImpList = grow(this.extImpList, cap);
    this.extMarkF = grow(this.extMarkF, cap);
    this.extMarkI = grow(this.extMarkI, cap);
    this.preVel = grow(this.preVel, 9 * cap);
  }

  private markOverwritten(h: number, r: BodyRec): void {
    r.overwritten = true;
    this.touchImpulse(h);
  }

  /** Register h in the list of bodies whose since-last-step bookkeeping is cleared after the next step. */
  private touchImpulse(h: number): void {
    if (this.extMarkI[h] === 0) {
      this.extMarkI[h] = 1;
      this.extImpList[this.extImpN++] = h;
    }
  }

  private recordImpulse(h: number, r: BodyRec, x: number, y: number, z: number, ax: number, ay: number, az: number): void {
    this.touchImpulse(h);
    const I = this.extImpulse, o = 6 * h;
    I[o] = I[o]! + x; I[o + 1] = I[o + 1]! + y; I[o + 2] = I[o + 2]! + z;
    I[o + 3] = I[o + 3]! + ax; I[o + 4] = I[o + 4]! + ay; I[o + 5] = I[o + 5]! + az;
    void r;
  }

  /** Before a step: per-body sums of the forces recorded for it (torques about the current COM). */
  private collectStepForces(): void {
    const F = this.extForce;
    for (let i = 0; i < this.extForceN; i++) {
      const h = this.extForceList[i]!;
      this.extMarkF[h] = 0;
      for (let c = 0; c < 6; c++) F[6 * h + c] = 0;
    }
    this.extForceN = 0;
    const fd = this.forceData;
    for (let i = 0; i < this.forceCount; i++) {
      const h = this.forceBody[i]!;
      const r = this.bodies[h];
      if (!r) continue;
      if (this.extMarkF[h] === 0) {
        this.extMarkF[h] = 1;
        this.extForceList[this.extForceN++] = h;
      }
      const o = 6 * h;
      const x = fd[i * 6]!, y = fd[i * 6 + 1]!, z = fd[i * 6 + 2]!;
      if (this.forceKind[i] === 1) {
        F[o + 3] = F[o + 3]! + x; F[o + 4] = F[o + 4]! + y; F[o + 5] = F[o + 5]! + z;
        continue;
      }
      F[o] = F[o]! + x; F[o + 1] = F[o + 1]! + y; F[o + 2] = F[o + 2]! + z;
      const px = fd[i * 6 + 3]!;
      if (px !== px) continue; // at the COM
      const c = r.body.GetCenterOfMassPosition();
      const rx = px - c.GetX(), ry = fd[i * 6 + 4]! - c.GetY(), rz = fd[i * 6 + 5]! - c.GetZ();
      F[o + 3] = F[o + 3]! + ry * z - rz * y; F[o + 4] = F[o + 4]! + rz * x - rx * z; F[o + 5] = F[o + 5]! + rx * y - ry * x;
    }
  }

  /** After a step: impulses / overwrite flags recorded before it are now part of the past. */
  private clearPendingExternals(): void {
    const I = this.extImpulse;
    for (let i = 0; i < this.extImpN; i++) {
      const h = this.extImpList[i]!;
      this.extMarkI[h] = 0;
      for (let c = 0; c < 6; c++) I[6 * h + c] = 0;
      const r = this.bodies[h];
      if (r) r.overwritten = false;
    }
    this.extImpN = 0;
  }

  wake(body: BodyId): void {
    this.alive();
    const r = this.bodyRec(body);
    if (r.motion !== 'static') this.bi.ActivateBody(r.id);
  }

  setAllowSleep(body: BodyId, allow: boolean): void {
    this.alive();
    const r = this.bodyRec(body);
    if (r.motion !== 'dynamic') return;
    if (r.body.GetAllowSleeping() !== allow) r.body.SetAllowSleeping(allow);
    if (!allow && !r.body.IsActive()) this.bi.ActivateBody(r.id);
  }

  isActive(body: BodyId): boolean {
    this.alive();
    return this.bodyRec(body).body.IsActive();
  }

  readStates(bodies: Int32Array, out: Float32Array): void {
    for (let i = 0; i < bodies.length; i++) {
      const b = this.bodies[bodies[i]!]!.body;
      const k = i * STATE_STRIDE;
      const p = b.GetPosition();
      out[k] = p.GetX();
      out[k + 1] = p.GetY();
      out[k + 2] = p.GetZ();
      const q = b.GetRotation();
      out[k + 3] = q.GetX();
      out[k + 4] = q.GetY();
      out[k + 5] = q.GetZ();
      out[k + 6] = q.GetW();
      const v = b.GetLinearVelocity();
      out[k + 7] = v.GetX();
      out[k + 8] = v.GetY();
      out[k + 9] = v.GetZ();
      const w = b.GetAngularVelocity();
      out[k + 10] = w.GetX();
      out[k + 11] = w.GetY();
      out[k + 12] = w.GetZ();
    }
  }

  readPoses(bodies: Int32Array, out: Float32Array): void {
    for (let i = 0; i < bodies.length; i++) {
      const b = this.bodies[bodies[i]!]!.body;
      const k = i * POSE_STRIDE;
      const p = b.GetPosition();
      out[k] = p.GetX();
      out[k + 1] = p.GetY();
      out[k + 2] = p.GetZ();
      const q = b.GetRotation();
      out[k + 3] = q.GetX();
      out[k + 4] = q.GetY();
      out[k + 5] = q.GetZ();
      out[k + 6] = q.GetW();
    }
  }

  applyImpulse(body: BodyId, impulse: Vec3, worldPoint?: Vec3): void {
    this.alive();
    const r = this.bodyRec(body);
    if (r.motion !== 'dynamic') return;
    this.sV.Set(impulse[0], impulse[1], impulse[2]);
    if (worldPoint) {
      this.bi.AddImpulse(r.id, this.sV, this.setR(worldPoint));
      const c = r.body.GetCenterOfMassPosition();
      const rx = worldPoint[0] - c.GetX(), ry = worldPoint[1] - c.GetY(), rz = worldPoint[2] - c.GetZ();
      const [x, y, z] = impulse;
      this.recordImpulse(body, r, x, y, z, ry * z - rz * y, rz * x - rx * z, rx * y - ry * x);
    } else {
      this.bi.AddImpulse(r.id, this.sV);
      this.recordImpulse(body, r, impulse[0], impulse[1], impulse[2], 0, 0, 0);
    }
  }

  applyAngularImpulse(body: BodyId, impulse: Vec3): void {
    this.alive();
    const r = this.bodyRec(body);
    if (r.motion !== 'dynamic') return;
    this.sV.Set(impulse[0], impulse[1], impulse[2]);
    this.bi.AddAngularImpulse(r.id, this.sV);
    this.recordImpulse(body, r, 0, 0, 0, impulse[0], impulse[1], impulse[2]);
  }

  addForce(body: BodyId, force: Vec3, worldPoint?: Vec3): void {
    const r = this.bodyRec(body);
    if (r.motion !== 'dynamic') return;
    // inlined pushForce + applyForce, see addTorque
    const x = force[0], y = force[1], z = force[2];
    const n = this.forceCount;
    if (n < this.forceBody.length) {
      this.forceBody[n] = body;
      this.forceKind[n] = 0;
      const f = this.forceData;
      f[n * 6] = x; f[n * 6 + 1] = y; f[n * 6 + 2] = z;
      if (worldPoint) { f[n * 6 + 3] = worldPoint[0]; f[n * 6 + 4] = worldPoint[1]; f[n * 6 + 5] = worldPoint[2]; }
      else { f[n * 6 + 3] = NaN; f[n * 6 + 4] = 0; f[n * 6 + 5] = 0; }
      this.forceCount = n + 1;
    }
    this.sV.Set(x, y, z);
    if (worldPoint) {
      this.sR.Set(worldPoint[0], worldPoint[1], worldPoint[2]);
      this.bi.AddForce(r.id, this.sV, this.sR, this.J.EActivation_Activate);
    } else this.bi.AddForce(r.id, this.sV, this.J.EActivation_Activate);
  }

  addTorque(body: BodyId, torque: Vec3): void {
    const r = this.bodyRec(body);
    if (r.motion !== 'dynamic') return;
    // Inlined pushForce + applyForce: callers pass both plain arrays and Float64Arrays, and the
    // polymorphic element loads passed on as eight call arguments boxed every double (~100 B per call).
    const x = torque[0], y = torque[1], z = torque[2];
    const n = this.forceCount;
    if (n < this.forceBody.length) {
      this.forceBody[n] = body;
      this.forceKind[n] = 1;
      const f = this.forceData;
      f[n * 6] = x; f[n * 6 + 1] = y; f[n * 6 + 2] = z; f[n * 6 + 3] = NaN; f[n * 6 + 4] = 0; f[n * 6 + 5] = 0;
      this.forceCount = n + 1;
    }
    this.sV.Set(x, y, z);
    this.bi.AddTorque(r.id, this.sV, this.J.EActivation_Activate);
  }

  /** Forces are remembered for the step so they can be re-applied when substeps run as separate Jolt steps. */
  private pushForce(body: number, kind: number, x: number, y: number, z: number, px: number, py: number, pz: number): void {
    const n = this.forceCount;
    if (n >= this.forceBody.length) return;
    this.forceBody[n] = body;
    this.forceKind[n] = kind;
    const f = this.forceData;
    f[n * 6] = x; f[n * 6 + 1] = y; f[n * 6 + 2] = z; f[n * 6 + 3] = px; f[n * 6 + 4] = py; f[n * 6 + 5] = pz;
    this.forceCount = n + 1;
  }

  private applyForce(r: BodyRec, kind: number, x: number, y: number, z: number, px: number, py: number, pz: number): void {
    this.sV.Set(x, y, z);
    if (kind === 1) this.bi.AddTorque(r.id, this.sV, this.J.EActivation_Activate);
    else if (Number.isNaN(px)) this.bi.AddForce(r.id, this.sV, this.J.EActivation_Activate);
    else {
      this.sR.Set(px, py, pz);
      this.bi.AddForce(r.id, this.sV, this.sR, this.J.EActivation_Activate);
    }
  }

  // =====================================================================================
  // joints
  // =====================================================================================

  /**
   * Frame maths (all quaternions map local -> world, q = parent⁻¹·child):
   *
   * swingTwist: with t = twist axis and p = swing1 axis (world, at creation) the child's
   *   constraint frame is the basis CS2 = (X = t, Y = p×t, Z = p); the parent's is the same
   *   basis rotated by qOff = rotvec(p·cA + (p×t)·cB), where cA, cB are the centres of the
   *   swing1 / swing2 ranges, so that Jolt's symmetric half-cone limits (±halfNormal about Z,
   *   ±halfPlane about Y) cover the requested asymmetric ranges. In body-local terms Jolt
   *   stores c1 = R1⁻¹·CS1, c2 = R2⁻¹·CS2 (verified against GetConstraintToBody1/2 below).
   *   A body-space target q (= R1⁻¹·R2) is handed to SetTargetOrientationBS, which Jolt turns
   *   into the constraint-space target c1⁻¹·q·c2 (child CS relative to parent CS) and clamps
   *   into the limits. At creation q = R1⁻¹R2 maps to c1⁻¹R1⁻¹R2c2 = CS1⁻¹CS2 = qOff⁻¹ (the
   *   range centre), i.e. the rest pose sits inside the limits wherever the centre is.
   *
   * hinge: angle 0 is the creation configuration. A target q is first expressed relative to
   *   rest, d = q·restRel⁻¹ (a rotation in the parent's body frame, restRel = R1⁻¹R2 at
   *   creation); its signed twist about the parent-local hinge axis a1 is the target angle,
   *   clamped to [min, max] and passed to SetTargetAngle.
   */
  createJoint(desc: JointDesc): JointId {
    this.alive();
    const J = this.J;
    const child = this.bodyRec(desc.child);
    const parent = desc.parent < 0 ? null : this.bodyRec(desc.parent);
    const body1 = parent ? parent.body : this.jolt.sGetFixedToWorldBody();
    const body2 = child.body;
    const q1 = new Float64Array(4), q2 = new Float64Array(4), p1 = new Float64Array(3), p2 = new Float64Array(3);
    if (parent) this.readBodyRotPos(parent.body, q1, p1);
    else q1[3] = 1;
    this.readBodyRotPos(child.body, q2, p2);
    const a = desc.anchor;
    const anchor1 = new Float64Array(3), anchor2 = new Float64Array(3);
    if (parent) {
      const d = [a[0] - p1[0]!, a[1] - p1[1]!, a[2] - p1[2]!];
      qrotInto([-q1[0]!, -q1[1]!, -q1[2]!, q1[3]!], d[0]!, d[1]!, d[2]!, anchor1);
    } else anchor1.set(a);
    qrotInto([-q2[0]!, -q2[1]!, -q2[2]!, q2[3]!], a[0] - p2[0]!, a[1] - p2[1]!, a[2] - p2[2]!, anchor2);

    let kind: JK;
    let constraint: Jolt.TwoBodyConstraint;
    let st: Jolt.SwingTwistConstraint | null = null;
    let hinge: Jolt.HingeConstraint | null = null;
    let point: Jolt.PointConstraint | null = null;
    let six: Jolt.SixDOFConstraint | null = null;
    const motors: Jolt.MotorSettings[] = [];
    const c2 = new Float64Array([0, 0, 0, 1]);
    const axis1 = new Float64Array(3), axis2 = new Float64Array(3);
    const restRel = new Float64Array(4);
    qconjmulInto(q1, q2, restRel);
    let hMin = 0, hMax = 0;
    let maxForce = Infinity;

    if (desc.type === 'swingTwist') {
      kind = JK.SwingTwist;
      const t = norm3(desc.twistAxis);
      const pAx = norm3(desc.swing1Axis);
      const sAx = cross3(pAx, t);
      const sign2 = Math.sign(sAx[0] * desc.swing2Axis[0] + sAx[1] * desc.swing2Axis[1] + sAx[2] * desc.swing2Axis[2]) || 1;
      const rA = desc.swing1Range;
      const rB: [number, number] = sign2 > 0 ? [desc.swing2Range[0], desc.swing2Range[1]] : [-desc.swing2Range[1], -desc.swing2Range[0]];
      const cA = (rA[0] + rA[1]) / 2, cB = (rB[0] + rB[1]) / 2;
      const qOff = rotVecToQuat(pAx[0] * cA + sAx[0] * cB, pAx[1] * cA + sAx[1] * cB, pAx[2] * cA + sAx[2] * cB);
      const t1 = rot3(qOff, t), pp1 = rot3(qOff, pAx);
      const s = new J.SwingTwistConstraintSettings();
      s.mSpace = J.EConstraintSpace_WorldSpace;
      s.mPosition1 = this.setR(a);
      s.mPosition2 = this.setR(a);
      s.mTwistAxis1 = this.setV(t1);
      s.mPlaneAxis1 = this.setV(pp1);
      s.mTwistAxis2 = this.setV(t);
      s.mPlaneAxis2 = this.setV(pAx);
      s.mSwingType = desc.swingType === 'cone' ? J.ESwingType_Cone : J.ESwingType_Pyramid;
      s.mNormalHalfConeAngle = (rA[1] - rA[0]) / 2;
      s.mPlaneHalfConeAngle = (rB[1] - rB[0]) / 2;
      s.mTwistMinAngle = desc.twistRange[0];
      s.mTwistMaxAngle = desc.twistRange[1];
      s.mMaxFrictionTorque = 0;
      for (const ms of [s.mSwingMotorSettings, s.mTwistMotorSettings]) {
        ms.mSpringSettings.mMode = J.ESpringMode_StiffnessAndDamping;
        ms.mMinTorqueLimit = 0;
        ms.mMaxTorqueLimit = 0;
      }
      constraint = J.castObject(s.Create(body1, body2), J.TwoBodyConstraint);
      J.destroy(s);
      st = J.castObject(constraint, J.SwingTwistConstraint);
      motors.push(st.GetSwingMotorSettings(), st.GetTwistMotorSettings());
      // Our copy of Jolt's constraint frames (sanity check of the frame maths above).
      const cs1 = new Float64Array(4), cs2 = new Float64Array(4), c1 = new Float64Array(4);
      qFromBasis(t1, cross3(pp1, t1), pp1, cs1);
      qFromBasis(t, cross3(pAx, t), pAx, cs2);
      qconjmulInto(q1, cs1, c1);
      qconjmulInto(q2, cs2, c2);
      const j1 = st.GetConstraintToBody1();
      const j2 = st.GetConstraintToBody2();
      const d1 = Math.abs(j1.GetX() * c1[0]! + j1.GetY() * c1[1]! + j1.GetZ() * c1[2]! + j1.GetW() * c1[3]!);
      const d2 = Math.abs(j2.GetX() * c2[0]! + j2.GetY() * c2[1]! + j2.GetZ() * c2[2]! + j2.GetW() * c2[3]!);
      if (d1 < 1 - 1e-6 || d2 < 1 - 1e-6) throw new Error(`jolt backend: constraint frame mismatch on joint "${desc.name}"`);
    } else if (desc.type === 'hinge') {
      kind = JK.Hinge;
      const ax = norm3(desc.axis);
      const n = new Float64Array(3);
      perpendicular(Float64Array.of(ax[0], ax[1], ax[2]), n);
      const s = new J.HingeConstraintSettings();
      s.mSpace = J.EConstraintSpace_WorldSpace;
      s.mPoint1 = this.setR(a);
      s.mPoint2 = this.setR(a);
      s.mHingeAxis1 = this.setV(ax);
      s.mHingeAxis2 = this.setV(ax);
      s.mNormalAxis1 = this.setV(n);
      s.mNormalAxis2 = this.setV(n);
      hMin = desc.range[0];
      hMax = desc.range[1];
      s.mLimitsMin = hMin;
      s.mLimitsMax = hMax;
      s.mMaxFrictionTorque = 0;
      const ms = s.mMotorSettings;
      ms.mSpringSettings.mMode = J.ESpringMode_StiffnessAndDamping;
      ms.mMinTorqueLimit = 0;
      ms.mMaxTorqueLimit = 0;
      constraint = J.castObject(s.Create(body1, body2), J.TwoBodyConstraint);
      J.destroy(s);
      hinge = J.castObject(constraint, J.HingeConstraint);
      motors.push(hinge.GetMotorSettings());
      qrotInto([-q1[0]!, -q1[1]!, -q1[2]!, q1[3]!], ax[0], ax[1], ax[2], axis1);
      qrotInto([-q2[0]!, -q2[1]!, -q2[2]!, q2[3]!], ax[0], ax[1], ax[2], axis2);
    } else if (desc.type === 'point') {
      kind = JK.Point;
      const s = new J.PointConstraintSettings();
      s.mSpace = J.EConstraintSpace_WorldSpace;
      s.mPoint1 = this.setR(a);
      s.mPoint2 = this.setR(a);
      constraint = J.castObject(s.Create(body1, body2), J.TwoBodyConstraint);
      J.destroy(s);
      point = J.castObject(constraint, J.PointConstraint);
      maxForce = desc.maxForce ?? Infinity;
    } else {
      kind = JK.Fixed;
      // SixDOF with every axis fixed (Jolt's FixedConstraint exposes no lambdas in the JS bindings).
      const s = new J.SixDOFConstraintSettings();
      s.mSpace = J.EConstraintSpace_WorldSpace;
      s.mPosition1 = this.setR(a);
      s.mPosition2 = this.setR(a);
      s.mAxisX1 = this.setV([1, 0, 0]);
      s.mAxisY1 = this.setV([0, 1, 0]);
      s.mAxisX2 = this.setV([1, 0, 0]);
      s.mAxisY2 = this.setV([0, 1, 0]);
      for (const axis of [
        J.SixDOFConstraintSettings_EAxis_TranslationX, J.SixDOFConstraintSettings_EAxis_TranslationY, J.SixDOFConstraintSettings_EAxis_TranslationZ,
        J.SixDOFConstraintSettings_EAxis_RotationX, J.SixDOFConstraintSettings_EAxis_RotationY, J.SixDOFConstraintSettings_EAxis_RotationZ,
      ]) s.MakeFixedAxis(axis);
      constraint = J.castObject(s.Create(body1, body2), J.TwoBodyConstraint);
      J.destroy(s);
      six = J.castObject(constraint, J.SixDOFConstraint);
      maxForce = desc.maxForce ?? Infinity;
    }
    constraint.SetConstraintPriority(Math.max(0, Math.floor(desc.priority ?? 0)));
    this.ps.AddConstraint(constraint);

    const h = this.freeJoints.length ? this.freeJoints.pop()! : this.joints.length;
    const rec: JointRec = {
      kind, name: desc.name, parent: parent ? desc.parent : -1, child: desc.child,
      constraint, st, hinge, point, six, motors, springs: motors.map((m) => m.get_mSpringSettings()),
      anchor1, anchor2, c2, axis1, axis2, restRel, hMin, hMax, maxForce,
      broken: false, motorOn: false,
      lastTarget: new Float64Array(4).fill(NaN), lastDrive: new Float64Array(3).fill(NaN),
    };
    this.joints[h] = rec;
    child.joints.add(h);
    if (parent) parent.joints.add(h);
    if (Number.isFinite(maxForce)) this.breakable.add(h);
    return h;
  }

  removeJoint(joint: JointId): void {
    this.alive();
    const r = this.jointRec(joint);
    this.ps.RemoveConstraint(r.constraint); // drops the last reference: Jolt frees it
    this.bodies[r.child]?.joints.delete(joint);
    if (r.parent >= 0) this.bodies[r.parent]?.joints.delete(joint);
    this.breakable.delete(joint);
    this.joints[joint] = null;
    this.freeJoints.push(joint);
  }

  setJointTargets(joints: Int32Array, quats: Float32Array): void {
    for (let i = 0; i < joints.length; i++) {
      const r = this.joints[joints[i]!]!;
      if (r.kind >= JK.Point) continue;
      const k = i * 4;
      const x = quats[k]!, y = quats[k + 1]!, z = quats[k + 2]!, w = quats[k + 3]!;
      const lt = r.lastTarget;
      if (lt[0] === x && lt[1] === y && lt[2] === z && lt[3] === w) continue;
      lt[0] = x; lt[1] = y; lt[2] = z; lt[3] = w;
      if (r.st) {
        this.sQ.Set(x, y, z, w);
        r.st.SetTargetOrientationBS(this.sQ);
      } else if (r.hinge) {
        const q = this.fq1;
        q[0] = x; q[1] = y; q[2] = z; q[3] = w;
        qmulconjInto(q, r.restRel, this.fq2); // d = q·restRel⁻¹ (parent frame)
        const d = this.fq2;
        const ax = r.axis1;
        let ang = 2 * Math.atan2(d[0]! * ax[0]! + d[1]! * ax[1]! + d[2]! * ax[2]!, d[3]!);
        if (ang > Math.PI) ang -= 2 * Math.PI;
        if (ang < -Math.PI) ang += 2 * Math.PI;
        r.hinge.SetTargetAngle(Math.min(r.hMax, Math.max(r.hMin, ang)));
      }
      this.bi.ActivateConstraint(r.constraint);
    }
  }

  setJointDrives(joints: Int32Array, params: Float32Array): void {
    const J = this.J;
    for (let i = 0; i < joints.length; i++) {
      const r = this.joints[joints[i]!]!;
      if (r.kind >= JK.Point) continue;
      const k = i * 3;
      const kS = params[k]!, cD = params[k + 1]!, tau = params[k + 2]!;
      const ld = r.lastDrive;
      if (ld[0] === kS && ld[1] === cD && ld[2] === tau) continue;
      ld[0] = kS; ld[1] = cD; ld[2] = tau;
      if (!(kS > 0)) {
        if (r.motorOn) {
          if (r.st) {
            r.st.SetSwingMotorState(J.EMotorState_Off);
            r.st.SetTwistMotorState(J.EMotorState_Off);
          } else r.hinge!.SetMotorState(J.EMotorState_Off);
          r.motorOn = false;
        }
      } else {
        for (let m = 0; m < r.motors.length; m++) {
          const spring = r.springs[m]!;
          spring.mStiffness = kS;
          spring.mDamping = Math.max(0, cD);
          const motor = r.motors[m]!;
          motor.mMaxTorqueLimit = Math.max(0, tau);
          motor.mMinTorqueLimit = -Math.max(0, tau);
        }
        if (!r.motorOn) {
          if (r.st) {
            r.st.SetSwingMotorState(J.EMotorState_Position);
            r.st.SetTwistMotorState(J.EMotorState_Position);
          } else r.hinge!.SetMotorState(J.EMotorState_Position);
          r.motorOn = true;
        }
      }
      this.bi.ActivateConstraint(r.constraint);
    }
  }

  setJointFriction(joint: JointId, torque: number): void {
    this.alive();
    const r = this.jointRec(joint);
    if (r.st) r.st.SetMaxFrictionTorque(Math.max(0, torque));
    else if (r.hinge) r.hinge.SetMaxFrictionTorque(Math.max(0, torque));
  }

  readJointRotations(joints: Int32Array, out: Float32Array): void {
    const q1 = this.fq1, q2 = this.fq2, qr = this.fq3;
    for (let i = 0; i < joints.length; i++) {
      const r = this.joints[joints[i]!]!;
      if (r.parent >= 0) this.readRot(this.bodies[r.parent]!.body, q1);
      else { q1[0] = 0; q1[1] = 0; q1[2] = 0; q1[3] = 1; }
      this.readRot(this.bodies[r.child]!.body, q2);
      qconjmulInto(q1, q2, qr);
      const s = qr[3]! < 0 ? -1 : 1;
      const k = i * 4;
      out[k] = s * qr[0]!;
      out[k + 1] = s * qr[1]!;
      out[k + 2] = s * qr[2]!;
      out[k + 3] = s * qr[3]!;
    }
  }

  /**
   * Jolt stores per-part Lagrange multipliers (impulses) of the LAST substep only; they
   * are scaled by the number of substeps to approximate the impulse over the whole step.
   * Linear: the point-constraint part's lambda is a world-space impulse on body 2 (child).
   * Angular, applied to the child (all world space):
   *  - swingTwist: twist λ about the child CS X axis + swing λ about child CS Y / Z +
   *    motor λ (Vec3) about the child CS axes. Jolt's swing-limit axes are derived from the
   *    swing decomposition, so the swing-limit part is an approximation.
   *  - hinge: the two locked rotation DOFs act along b2×a1 and c2×a1 (a1 = parent hinge
   *    axis, b2, c2 = Jolt's perpendiculars of the child hinge axis), limits + motor along a1.
   *  - point: 0. fixed (SixDOF, all locked): the rotation part's world-space λ.
   */
  readJointReactions(joints: Int32Array, out: Float32Array): void {
    const scale = Math.max(1, this.lastSubsteps);
    const q1 = this.fq1, q2 = this.fq2, qc = this.fq3, ax = this.fv1, a1 = this.fv2, b2 = this.fv3, c2v = this.fv4;
    for (let i = 0; i < joints.length; i++) {
      const r = this.joints[joints[i]!]!;
      const k = i * 6;
      if (r.broken) {
        for (let m = 0; m < 6; m++) out[k + m] = 0;
        continue;
      }
      let lp: Jolt.Vec3;
      if (r.st) lp = r.st.GetTotalLambdaPosition();
      else if (r.hinge) lp = r.hinge.GetTotalLambdaPosition();
      else if (r.point) lp = r.point.GetTotalLambdaPosition();
      else lp = r.six!.GetTotalLambdaPosition();
      out[k] = lp.GetX() * scale;
      out[k + 1] = lp.GetY() * scale;
      out[k + 2] = lp.GetZ() * scale;
      let wx = 0, wy = 0, wz = 0;
      if (r.st) {
        this.readRot(this.bodies[r.child]!.body, q2);
        qmulInto(q2, r.c2, qc); // child constraint frame in world
        const lt = r.st.GetTotalLambdaTwist(), ly = r.st.GetTotalLambdaSwingY(), lz = r.st.GetTotalLambdaSwingZ();
        const mot = r.st.GetTotalLambdaMotor();
        const mx = mot.GetX(), my = mot.GetY(), mz = mot.GetZ();
        qrotInto(qc, 1, 0, 0, ax);
        wx += (lt + mx) * ax[0]!; wy += (lt + mx) * ax[1]!; wz += (lt + mx) * ax[2]!;
        qrotInto(qc, 0, 1, 0, ax);
        wx += (ly + my) * ax[0]!; wy += (ly + my) * ax[1]!; wz += (ly + my) * ax[2]!;
        qrotInto(qc, 0, 0, 1, ax);
        wx += (lz + mz) * ax[0]!; wy += (lz + mz) * ax[1]!; wz += (lz + mz) * ax[2]!;
      } else if (r.hinge) {
        if (r.parent >= 0) this.readRot(this.bodies[r.parent]!.body, q1);
        else { q1[0] = 0; q1[1] = 0; q1[2] = 0; q1[3] = 1; }
        this.readRot(this.bodies[r.child]!.body, q2);
        qrotInto(q1, r.axis1[0]!, r.axis1[1]!, r.axis1[2]!, a1);
        qrotInto(q2, r.axis2[0]!, r.axis2[1]!, r.axis2[2]!, ax); // a2
        perpendicular(ax, b2);
        c2v[0] = ax[1]! * b2[2]! - ax[2]! * b2[1]!;
        c2v[1] = ax[2]! * b2[0]! - ax[0]! * b2[2]!;
        c2v[2] = ax[0]! * b2[1]! - ax[1]! * b2[0]!;
        const rot = r.hinge.GetTotalLambdaRotation();
        const lx = rot.GetComponent(0), ly = rot.GetComponent(1);
        // b2 x a1, c2 x a1
        const bxa0 = b2[1]! * a1[2]! - b2[2]! * a1[1]!, bxa1 = b2[2]! * a1[0]! - b2[0]! * a1[2]!, bxa2 = b2[0]! * a1[1]! - b2[1]! * a1[0]!;
        const cxa0 = c2v[1]! * a1[2]! - c2v[2]! * a1[1]!, cxa1 = c2v[2]! * a1[0]! - c2v[0]! * a1[2]!, cxa2 = c2v[0]! * a1[1]! - c2v[1]! * a1[0]!;
        const la = r.hinge.GetTotalLambdaRotationLimits() + r.hinge.GetTotalLambdaMotor();
        wx = bxa0 * lx + cxa0 * ly + a1[0]! * la;
        wy = bxa1 * lx + cxa1 * ly + a1[1]! * la;
        wz = bxa2 * lx + cxa2 * ly + a1[2]! * la;
      } else if (r.six) {
        const lr = r.six.GetTotalLambdaRotation();
        wx = lr.GetX(); wy = lr.GetY(); wz = lr.GetZ();
      }
      out[k + 3] = wx * scale;
      out[k + 4] = wy * scale;
      out[k + 5] = wz * scale;
    }
  }

  readJointMotorTorques(joints: Int32Array, out: Float32Array): void {
    const h = this.lastDt > 0 ? this.lastDt / Math.max(1, this.lastSubsteps) : 0;
    const q2 = this.fq2, qc = this.fq3, ax = this.fv1, a1 = this.fv2, q1 = this.fq1;
    for (let i = 0; i < joints.length; i++) {
      const r = this.joints[joints[i]!]!;
      const k = i * 4;
      out[k] = 0; out[k + 1] = 0; out[k + 2] = 0; out[k + 3] = 0;
      if (r.broken || !r.motorOn || !(h > 0)) continue;
      const lim = r.lastDrive[2]! * h; // max motor impulse per substep and axis
      let wx = 0, wy = 0, wz = 0, peak = 0;
      if (r.st) {
        this.readRot(this.bodies[r.child]!.body, q2);
        qmulInto(q2, r.c2, qc);
        const mot = r.st.GetTotalLambdaMotor();
        const mx = mot.GetX(), my = mot.GetY(), mz = mot.GetZ();
        peak = Math.max(Math.abs(mx), Math.abs(my), Math.abs(mz));
        qrotInto(qc, 1, 0, 0, ax); wx += mx * ax[0]!; wy += mx * ax[1]!; wz += mx * ax[2]!;
        qrotInto(qc, 0, 1, 0, ax); wx += my * ax[0]!; wy += my * ax[1]!; wz += my * ax[2]!;
        qrotInto(qc, 0, 0, 1, ax); wx += mz * ax[0]!; wy += mz * ax[1]!; wz += mz * ax[2]!;
      } else if (r.hinge) {
        if (r.parent >= 0) this.readRot(this.bodies[r.parent]!.body, q1);
        else { q1[0] = 0; q1[1] = 0; q1[2] = 0; q1[3] = 1; }
        qrotInto(q1, r.axis1[0]!, r.axis1[1]!, r.axis1[2]!, a1);
        const m = r.hinge.GetTotalLambdaMotor();
        peak = Math.abs(m);
        wx = m * a1[0]!; wy = m * a1[1]!; wz = m * a1[2]!;
      } else continue;
      out[k] = wx / h;
      out[k + 1] = wy / h;
      out[k + 2] = wz / h;
      out[k + 3] = lim > 0 && peak >= 0.98 * lim ? 1 : 0;
    }
  }

  jointSeparation(joint: JointId): number {
    this.alive();
    const r = this.jointRec(joint);
    const q = this.fq1, p = this.fv1, a = this.fv2, b = this.fv3;
    if (r.parent >= 0) {
      this.readBodyRotPos(this.bodies[r.parent]!.body, q, p);
      qrotInto(q, r.anchor1[0]!, r.anchor1[1]!, r.anchor1[2]!, a);
      a[0] = a[0]! + p[0]!; a[1] = a[1]! + p[1]!; a[2] = a[2]! + p[2]!;
    } else a.set(r.anchor1);
    this.readBodyRotPos(this.bodies[r.child]!.body, q, p);
    qrotInto(q, r.anchor2[0]!, r.anchor2[1]!, r.anchor2[2]!, b);
    return hypot3(a[0]! - b[0]! - p[0]!, a[1]! - b[1]! - p[1]!, a[2]! - b[2]! - p[2]!);
  }

  isJointBroken(joint: JointId): boolean {
    return this.jointRec(joint).broken;
  }

  // =====================================================================================
  // queries
  // =====================================================================================

  /**
   * Sets `fOl` / `fBody` to native Jolt filters for the query (no JS callbacks during the cast).
   * Same accept sets as the former JS filters: the layer mask keeps bodies whose object layer is in
   * it, excludeGroup drops the bodies of that collision group. Returns false when nothing can match
   * (an empty layer list).
   */
  private prepareFilter(filter: QueryFilter | null): boolean {
    this.fOl = this.olAll;
    this.fBody = this.bodyAll;
    if (!filter) return true;
    const layers = filter.layers;
    if (layers) {
      let mask = 0;
      for (let i = 0; i < layers.length; i++) mask |= 1 << layerIndex(layers[i]!);
      if (mask === 0) return false;
      this.fOl = this.olMask[mask]!;
    }
    if (filter.excludeGroup !== undefined && filter.excludeGroup >= 0) {
      const g = this.groups.get(filter.excludeGroup);
      if (g) {
        if (g.ignoreDirty) {
          g.ignore.Clear();
          for (let s = 0; s < g.members.length; s++) {
            const h = g.members[s]!;
            if (h >= 0) g.ignore.IgnoreBody(this.bodies[h]!.id);
          }
          g.ignoreDirty = false;
        }
        this.fBody = g.ignore;
      }
    }
    return true;
  }

  raycast(origin: Vec3, direction: Vec3, maxDistance: number, filter: QueryFilter | null, out: QueryHit): boolean {
    this.alive();
    if (!this.prepareFilter(filter)) return false;
    this.rayOrigin.Set(origin[0], origin[1], origin[2]);
    this.rayDir.Set(direction[0] * maxDistance, direction[1] * maxDistance, direction[2] * maxDistance);
    this.rayCollector.Reset();
    this.npq.CastRay(this.rray, this.raySettings, this.rayCollector, this.bpAll, this.fOl, this.fBody, this.shapeAll);
    if (!this.rayCollector.HadHit()) return false;
    const hit = this.rayCollector.mHit;
    const h = this.joltIndexToHandle[hit.mBodyID.GetIndex()] ?? -1;
    if (h < 0) return false;
    const rec = this.bodies[h]!;
    const dist = hit.mFraction * maxDistance;
    const px = origin[0] + direction[0] * dist, py = origin[1] + direction[1] * dist, pz = origin[2] + direction[2] * dist;
    this.sR.Set(px, py, pz);
    const n = rec.body.GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, this.sR);
    out.body = h;
    out.userData = rec.userData;
    out.distance = dist;
    out.point[0] = px; out.point[1] = py; out.point[2] = pz;
    out.normal[0] = n.GetX(); out.normal[1] = n.GetY(); out.normal[2] = n.GetZ();
    return true;
  }

  sphereCast(origin: Vec3, radius: number, direction: Vec3, maxDistance: number, filter: QueryFilter | null, out: QueryHit): boolean {
    this.alive();
    const J = this.J;
    if (!this.prepareFilter(filter)) return false;
    if (!this.sphere || this.sphereRadius !== radius) {
      this.sphere?.Release();
      this.sphere = new J.SphereShape(radius);
      this.sphere.AddRef();
      this.sphereRadius = radius;
    }
    this.sR.Set(origin[0], origin[1], origin[2]);
    const start = J.RMat44.prototype.sTranslation(this.sR);
    this.sV.Set(direction[0] * maxDistance, direction[1] * maxDistance, direction[2] * maxDistance);
    const cast = new J.RShapeCast(this.sphere, this.oneV, start, this.sV);
    this.shapeCollector.Reset();
    this.npq.CastShape(cast, this.shapeSettings, this.zeroR, this.shapeCollector, this.bpAll, this.fOl, this.fBody, this.shapeAll);
    J.destroy(cast);
    if (!this.shapeCollector.HadHit()) return false;
    const hit = this.shapeCollector.mHit;
    const h = this.joltIndexToHandle[hit.mBodyID2.GetIndex()] ?? -1;
    if (h < 0) return false;
    const p = hit.mContactPointOn2;
    const axis = hit.mPenetrationAxis;
    const axx = axis.GetX(), axy = axis.GetY(), axz = axis.GetZ();
    const l = hypot3(axx, axy, axz) || 1;
    out.body = h;
    out.userData = this.bodies[h]!.userData;
    out.distance = hit.mFraction * maxDistance;
    out.point[0] = p.GetX(); out.point[1] = p.GetY(); out.point[2] = p.GetZ();
    out.normal[0] = -axx / l; out.normal[1] = -axy / l; out.normal[2] = -axz / l;
    return true;
  }

  // =====================================================================================
  // stepping
  // =====================================================================================

  get contacts(): ContactBuffer {
    return this.front;
  }

  setSubsteps(substeps: number): void {
    this.baseSubsteps = Math.max(1, Math.floor(substeps));
  }

  boostSubsteps(substeps: number, frames: number): void {
    const s = Math.max(1, Math.floor(substeps)), f = Math.max(0, Math.floor(frames));
    if (f === 0) return;
    if (this.boostFrames > 0) {
      this.boostSub = Math.max(this.boostSub, s);
      this.boostFrames = Math.max(this.boostFrames, f);
    } else {
      this.boostSub = s;
      this.boostFrames = f;
    }
  }

  setVelocityIterations(iterations: number): void {
    const n = Math.floor(iterations);
    if (n >= 1) this.baseVelIter = n; // NaN / < 1: ignored
  }

  requestVelocityIterations(iterations: number): void {
    const n = Math.floor(iterations);
    if (n > this.reqVelIter) this.reqVelIter = n; // NaN/negative: no effect
  }

  requestSubsteps(substeps: number): void {
    const s = Math.floor(substeps);
    if (s > this.reqSub) this.reqSub = s; // NaN/negative: no effect
  }

  step(dt: number): void {
    this.alive();
    let sub = this.baseSubsteps;
    if (this.reqSub > sub) sub = this.reqSub;
    this.reqSub = 0;
    let boosted = false;
    if (this.boostFrames > 0) {
      sub = Math.max(sub, this.boostSub);
      boosted = true;
      if (--this.boostFrames === 0) this.boostSub = 0;
    }
    this.lastSubsteps = sub;
    this.lastDt = dt;
    const posIter = boosted && this.boostPosIter > 0 ? Math.max(this.boostPosIter, this.basePosIter) : this.basePosIter;
    let velIter = this.baseVelIter;
    if (this.reqVelIter > velIter) velIter = this.reqVelIter;
    this.reqVelIter = 0;
    this.lastVelocityIterations = velIter;
    if (posIter !== this.curPosIter || velIter !== this.curVelIter) {
      this.phys.mNumPositionSteps = posIter;
      this.phys.mNumVelocitySteps = velIter;
      this.ps.SetPhysicsSettings(this.phys);
      this.curPosIter = posIter;
      this.curVelIter = velIter;
    }
    // contacts: the previous front becomes the back buffer (used for sleep carry-over)
    const prev = this.front;
    this.front = this.back;
    this.back = prev;
    this.front.count = 0;
    this.gen++;
    if (this.gen > 0x3fffffff) {
      this.gen = 1;
      this.htGen.fill(0);
    }
    this.collectStepForces();
    this.snapshotVelocities();
    if (this.breakable.size === 0 || sub === 1) {
      this.jolt.Step(dt, sub);
      if (this.breakable.size) this.checkBreaks(dt);
    } else {
      // Breakable joints present: run the substeps as separate Jolt steps so the constraint
      // impulse of EVERY substep can be checked (Jolt only keeps the last substep's lambdas,
      // which miss a hard impulse absorbed in the first substep). Forces are cleared by Jolt
      // after each Update, so the step's forces are re-applied before every later substep;
      // kinematic targets set with MoveKinematic(dt) keep their velocity and still arrive.
      const h = dt / sub;
      for (let s = 0; s < sub; s++) {
        if (s > 0) {
          const f = this.forceData;
          for (let i = 0; i < this.forceCount; i++) {
            const r = this.bodies[this.forceBody[i]!];
            if (r) this.applyForce(r, this.forceKind[i]!, f[i * 6]!, f[i * 6 + 1]!, f[i * 6 + 2]!, f[i * 6 + 3]!, f[i * 6 + 4]!, f[i * 6 + 5]!);
          }
        }
        this.jolt.Step(h, 1);
        this.checkBreaks(h);
      }
    }
    this.forceCount = 0;
    this.clearPendingExternals();
    this.finishContacts();
  }

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    const J = this.J;
    for (let j = 0; j < this.joints.length; j++) {
      const r = this.joints[j];
      if (r) this.ps.RemoveConstraint(r.constraint);
      this.joints[j] = null;
    }
    for (let b = 0; b < this.bodies.length; b++) {
      const r = this.bodies[b];
      if (!r) continue;
      this.bi.RemoveBody(r.id);
      this.bi.DestroyBody(r.id);
      this.bodies[b] = null;
    }
    for (const g of this.groups.values()) {
      g.table.Release();
      J.destroy(g.ignore);
    }
    for (let m = 1; m < this.olMask.length; m++) J.destroy(this.olMask[m]!);
    this.groups.clear();
    this.sphere?.Release();
    this.sphere = null;
    J.destroy(this.jolt); // also frees the layer tables it owns
    J.destroy(this.phys);
    if (this.listener) J.destroy(this.listener);
    // (the manifold / BodyID views own no native memory)
    for (const o of [this.sV, this.sV2, this.sR, this.sQ, this.rray, this.raySettings, this.rayCollector, this.shapeSettings,
      this.shapeCollector, this.zeroR, this.oneV, this.bpAll, this.olAll, this.bodyAll, this.shapeAll]) {
      J.destroy(o);
    }
  }

  // =====================================================================================
  // internals
  // =====================================================================================

  private alive(): void {
    if (this.disposed) throw new Error('jolt backend used after dispose()');
  }

  private bodyRec(h: number): BodyRec {
    const r = this.bodies[h];
    if (!r) throw new Error(`jolt backend: no body with handle ${h}`);
    return r;
  }

  private jointRec(h: number): JointRec {
    const r = this.joints[h];
    if (!r) throw new Error(`jolt backend: no joint with handle ${h}`);
    return r;
  }

  private setR(v: readonly number[]): Jolt.RVec3 {
    this.sR.Set(v[0]!, v[1]!, v[2]!);
    return this.sR;
  }
  private setV(v: ArrayLike<number>): Jolt.Vec3 {
    this.sV.Set(v[0]!, v[1]!, v[2]!);
    return this.sV;
  }
  private setQ(q: readonly number[]): Jolt.Quat {
    this.sQ.Set(q[0]!, q[1]!, q[2]!, q[3]!);
    return this.sQ;
  }

  private readRot(b: Jolt.Body, out: Float64Array): void {
    const q = b.GetRotation();
    out[0] = q.GetX(); out[1] = q.GetY(); out[2] = q.GetZ(); out[3] = q.GetW();
  }
  private readBodyRotPos(b: Jolt.Body, q: Float64Array, p: Float64Array): void {
    this.readRot(b, q);
    const r = b.GetPosition();
    p[0] = r.GetX(); p[1] = r.GetY(); p[2] = r.GetZ();
  }

  // ---- groups ----
  private groupFor(group: number): GroupRec {
    let g = this.groups.get(group);
    if (!g) {
      const table = new this.J.GroupFilterTable(GROUP_INITIAL_CAPACITY);
      table.AddRef();
      g = { table, capacity: GROUP_INITIAL_CAPACITY, members: [], disabled: new Set(), ignore: new this.J.IgnoreMultipleBodiesFilter(), ignoreDirty: true };
      this.groups.set(group, g);
    }
    return g;
  }

  private allocSub(g: GroupRec, group: number): number {
    let sub = g.members.indexOf(-1);
    if (sub < 0) sub = g.members.length;
    if (sub >= g.capacity) this.growGroup(g, group, g.capacity * 2);
    g.members[sub] = -2; // reserved until the body exists
    return sub;
  }

  private growGroup(g: GroupRec, group: number, capacity: number): void {
    const J = this.J;
    const table = new J.GroupFilterTable(capacity);
    table.AddRef();
    for (const key of g.disabled) table.DisableCollision(Math.floor(key / 65536), key % 65536);
    for (let s = 0; s < g.members.length; s++) {
      const h = g.members[s]!;
      if (h < 0) continue;
      const cg = new J.CollisionGroup(table, group, s);
      this.bi.SetCollisionGroup(this.bodies[h]!.id, cg);
      J.destroy(cg);
    }
    g.table.Release();
    g.table = table;
    g.capacity = capacity;
  }

  private freeSub(group: number, sub: number): void {
    const g = this.groups.get(group);
    if (!g) return;
    for (const key of [...g.disabled]) {
      const lo = Math.floor(key / 65536), hi = key % 65536;
      if (lo === sub || hi === sub) {
        g.table.EnableCollision(lo, hi);
        g.disabled.delete(key);
      }
    }
    g.members[sub] = -1;
    g.ignoreDirty = true;
    if (g.members.every((m) => m === -1)) {
      g.table.Release();
      this.J.destroy(g.ignore);
      this.groups.delete(group);
    }
  }

  // ---- contacts ----
  private ensureListener(): void {
    if (this.listener) return;
    const J = this.J;
    const l = new J.ContactListenerJS();
    l.OnContactValidate = (): number => J.ValidateResult_AcceptAllContactsForThisBodyPair;
    l.OnContactAdded = (b1: number, b2: number, m: number): void => this.onManifold(b1, b2, m);
    l.OnContactPersisted = (b1: number, b2: number, m: number): void => this.onManifold(b1, b2, m);
    l.OnContactRemoved = (): void => {};
    this.ps.SetContactListener(l);
    this.listener = l;
  }

  private snapshotVelocities(): void {
    const pv = this.preVel, bodies = this.bodies;
    for (let h = 0; h < bodies.length; h++) {
      const r = bodies[h];
      if (!r || !r.report || r.motion === 'static') continue;
      const o = 9 * h;
      let t: Jolt.Vec3 | Jolt.RVec3 = r.body.GetLinearVelocity();
      pv[o] = t.GetX(); pv[o + 1] = t.GetY(); pv[o + 2] = t.GetZ();
      t = r.body.GetAngularVelocity();
      pv[o + 3] = t.GetX(); pv[o + 4] = t.GetY(); pv[o + 5] = t.GetZ();
      t = r.body.GetCenterOfMassPosition();
      pv[o + 6] = t.GetX(); pv[o + 7] = t.GetY(); pv[o + 8] = t.GetZ();
    }
  }

  /** Called by Jolt (synchronously, inside Step) for every new or persisting manifold. */
  private onManifold(b1ptr: number, b2ptr: number, mptr: number): void {
    const h1 = this.ptrToHandle.get(b1ptr);
    const h2 = this.ptrToHandle.get(b2ptr);
    if (h1 === undefined || h2 === undefined) return;
    const r1 = this.bodies[h1]!, r2 = this.bodies[h2]!;
    if (!r1.report && !r2.report) return;
    const aIs1 = r1.report && r2.report ? h1 < h2 : r1.report;
    const hA = aIs1 ? h1 : h2, hB = aIs1 ? h2 : h1;
    const m = this.manifold;
    setPtr(m, mptr);
    setPtr(this.s1View, mptr + this.offS1);
    setPtr(this.s2View, mptr + this.offS2);
    const s1 = this.s1View.GetValue() | 0, s2 = this.s2View.GetValue() | 0;
    const sA = aIs1 ? s1 : s2, sB = aIs1 ? s2 : s1;

    // manifold slot (dedupe across substeps). A manifold already recorded in an earlier
    // substep of this step is kept as is: the first substep sees the largest approach
    // speed (later ones are after the solver acted), and skipping the re-read keeps the
    // listener cost per step roughly independent of the substep count.
    const pairKey = hA * 65536 + hB;
    let slot = (Math.imul(pairKey, -1640531535) ^ Math.imul(sA, 40503) ^ Math.imul(sB, -2048144777)) & this.htMask;
    for (;;) {
      if (this.htGen[slot] !== this.gen) {
        this.htGen[slot] = this.gen;
        this.htPair[slot] = pairKey;
        this.htS1[slot] = sA;
        this.htS2[slot] = sB;
        break;
      }
      if (this.htPair[slot] === pairKey && this.htS1[slot] === sA && this.htS2[slot] === sB) return;
      slot = (slot + 1) & this.htMask;
    }

    setPtr(this.nView, mptr + this.offN);
    setPtr(this.pointsView, mptr + this.offP);
    const n12x = this.nView.GetX(), n12y = this.nView.GetY(), n12z = this.nView.GetZ();
    const npts = this.pointsView.size();
    // normal from B toward A
    const sgn = aIs1 ? -1 : 1;
    const nx = sgn * n12x, ny = sgn * n12y, nz = sgn * n12z;

    // velocities of both bodies (static bodies have none)
    let v1x = 0, v1y = 0, v1z = 0, w1x = 0, w1y = 0, w1z = 0, c1x = 0, c1y = 0, c1z = 0;
    let v2x = 0, v2y = 0, v2z = 0, w2x = 0, w2y = 0, w2z = 0, c2x = 0, c2y = 0, c2z = 0;
    if (r1.motion !== 'static') {
      const b = r1.body;
      let t: Jolt.Vec3 | Jolt.RVec3 = b.GetLinearVelocity();
      v1x = t.GetX(); v1y = t.GetY(); v1z = t.GetZ();
      t = b.GetAngularVelocity();
      w1x = t.GetX(); w1y = t.GetY(); w1z = t.GetZ();
      t = b.GetCenterOfMassPosition();
      c1x = t.GetX(); c1y = t.GetY(); c1z = t.GetZ();
    }
    if (r2.motion !== 'static') {
      const b = r2.body;
      let t: Jolt.Vec3 | Jolt.RVec3 = b.GetLinearVelocity();
      v2x = t.GetX(); v2y = t.GetY(); v2z = t.GetZ();
      t = b.GetAngularVelocity();
      w2x = t.GetX(); w2y = t.GetY(); w2z = t.GetZ();
      t = b.GetCenterOfMassPosition();
      c2x = t.GetX(); c2y = t.GetY(); c2z = t.GetZ();
    }

    // start-of-step velocities (snapshot for reporting bodies, current for the others: those carry
    // no drive torques, only gravity / their own motion)
    const pv = this.preVel;
    let q1vx = v1x, q1vy = v1y, q1vz = v1z, q1wx = w1x, q1wy = w1y, q1wz = w1z, q1cx = c1x, q1cy = c1y, q1cz = c1z;
    let q2vx = v2x, q2vy = v2y, q2vz = v2z, q2wx = w2x, q2wy = w2y, q2wz = w2z, q2cx = c2x, q2cy = c2y, q2cz = c2z;
    if (r1.report && r1.motion !== 'static') {
      const o = 9 * h1;
      q1vx = pv[o]!; q1vy = pv[o + 1]!; q1vz = pv[o + 2]!; q1wx = pv[o + 3]!; q1wy = pv[o + 4]!; q1wz = pv[o + 5]!; q1cx = pv[o + 6]!; q1cy = pv[o + 7]!; q1cz = pv[o + 8]!;
    }
    if (r2.report && r2.motion !== 'static') {
      const o = 9 * h2;
      q2vx = pv[o]!; q2vy = pv[o + 1]!; q2vz = pv[o + 2]!; q2wx = pv[o + 3]!; q2wy = pv[o + 4]!; q2wz = pv[o + 5]!; q2cx = pv[o + 6]!; q2cy = pv[o + 7]!; q2cz = pv[o + 8]!;
    }

    // poses of A and B at this collision step (for re-projection to their end-of-step poses)
    const rA = aIs1 ? r1 : r2, rB = aIs1 ? r2 : r1;
    const aDyn = rA.motion !== 'static', bDyn = rB.motion !== 'static';
    let aqx = 0, aqy = 0, aqz = 0, aqw = 1, bqx = 0, bqy = 0, bqz = 0, bqw = 1;
    const acx = aIs1 ? c1x : c2x, acy = aIs1 ? c1y : c2y, acz = aIs1 ? c1z : c2z;
    const bcx = aIs1 ? c2x : c1x, bcy = aIs1 ? c2y : c1y, bcz = aIs1 ? c2z : c1z;
    if (aDyn) {
      const q = rA.body.GetRotation();
      aqx = q.GetX(); aqy = q.GetY(); aqz = q.GetZ(); aqw = q.GetW();
    }
    if (bDyn) {
      const q = rB.body.GetRotation();
      bqx = q.GetX(); bqy = q.GetY(); bqz = q.GetZ(); bqw = q.GetW();
    }

    const buf = this.front;
    const start = buf.count;
    if (start + npts > this.maxContacts) return; // buffer full: drop
    buf.count += npts;
    const loc = buf.local, locB = buf.localB, sepArr = buf.separation, closeArr = buf.closingSpeed;
    for (let i = 0; i < npts; i++) {
      const pa = m.GetWorldSpaceContactPointOn1(i);
      const p1x = pa.GetX(), p1y = pa.GetY(), p1z = pa.GetZ();
      const pb = m.GetWorldSpaceContactPointOn2(i);
      const p2x = pb.GetX(), p2y = pb.GetY(), p2z = pb.GetZ();
      const px = 0.5 * (p1x + p2x), py = 0.5 * (p1y + p2y), pz = 0.5 * (p1z + p2z);
      // signed penetration at this collision step: > 0 overlapping, < 0 a speculative point
      // (Jolt reports manifolds up to its speculative contact distance before they touch)
      const pen = (p1x - p2x) * n12x + (p1y - p2y) * n12y + (p1z - p2z) * n12z;
      const depth = Math.max(0, pen);
      // point velocities
      let rx = px - c1x, ry = py - c1y, rz = pz - c1z;
      const u1x = v1x + w1y * rz - w1z * ry, u1y = v1y + w1z * rx - w1x * rz, u1z = v1z + w1x * ry - w1y * rx;
      rx = px - c2x; ry = py - c2y; rz = pz - c2z;
      const u2x = v2x + w2y * rz - w2z * ry, u2y = v2y + w2z * rx - w2x * rz, u2z = v2z + w2x * ry - w2y * rx;
      // closing speed of A toward B: (vA - vB) · (-n_BA)
      const dvx = aIs1 ? u1x - u2x : u2x - u1x, dvy = aIs1 ? u1y - u2y : u2y - u1y, dvz = aIs1 ? u1z - u2z : u2z - u1z;
      const approach = -(dvx * nx + dvy * ny + dvz * nz);
      // same from the start-of-step velocities (the point's position in the step-start frame is
      // approximated by the current one: the lever-arm error is |ω|·|Δp|, negligible over a step)
      rx = px - q1cx; ry = py - q1cy; rz = pz - q1cz;
      const s1x = q1vx + q1wy * rz - q1wz * ry, s1y = q1vy + q1wz * rx - q1wx * rz, s1z = q1vz + q1wx * ry - q1wy * rx;
      rx = px - q2cx; ry = py - q2cy; rz = pz - q2cz;
      const s2x = q2vx + q2wy * rz - q2wz * ry, s2y = q2vy + q2wz * rx - q2wx * rz, s2z = q2vz + q2wx * ry - q2wy * rx;
      const ex0 = aIs1 ? s1x - s2x : s2x - s1x, ey0 = aIs1 ? s1y - s2y : s2y - s1y, ez0 = aIs1 ? s1z - s2z : s2z - s1z;
      const closing = -(ex0 * nx + ey0 * ny + ez0 * nz);
      const e = start + i;
      buf.bodyA[e] = hA;
      buf.bodyB[e] = hB;
      const d = e * CONTACT_STRIDE;
      const data = buf.data;
      data[d] = px; data[d + 1] = py; data[d + 2] = pz;
      data[d + 3] = nx; data[d + 4] = ny; data[d + 5] = nz;
      data[d + 6] = depth;
      data[d + 7] = approach;
      data[d + 8] = 0;
      sepArr[e] = -pen;
      closeArr[e] = closing;
      const l = 3 * e;
      if (bDyn) {
        // localB = R_B^T (p − c_B)
        const ex = px - bcx, ey = py - bcy, ez = pz - bcz;
        const tx = 2 * (-bqy * ez + bqz * ey), ty = 2 * (-bqz * ex + bqx * ez), tz = 2 * (-bqx * ey + bqy * ex);
        locB[l] = ex + bqw * tx + (-bqy * tz + bqz * ty);
        locB[l + 1] = ey + bqw * ty + (-bqz * tx + bqx * tz);
        locB[l + 2] = ez + bqw * tz + (-bqx * ty + bqy * tx);
      } else {
        locB[l] = Number.NaN;
      }
      if (aDyn) {
        // local = R_A^T (p − c_A)
        const ex = px - acx, ey = py - acy, ez = pz - acz;
        const tx = 2 * (-aqy * ez + aqz * ey), ty = 2 * (-aqz * ex + aqx * ez), tz = 2 * (-aqx * ey + aqy * ex);
        loc[l] = ex + aqw * tx + (-aqy * tz + aqz * ty);
        loc[l + 1] = ey + aqw * ty + (-aqz * tx + aqx * tz);
        loc[l + 2] = ez + aqw * tz + (-aqx * ty + aqy * tx);
      } else {
        loc[l] = Number.NaN;
      }
    }
  }

  /**
   * Compact tombstones, move the fresh contact points to body A's end-of-step pose, then carry
   * over contacts of pairs that are asleep.
   */
  private finishContacts(): void {
    const f = this.front;
    let w = 0;
    for (let r = 0; r < f.count; r++) {
      if (f.bodyA[r] === -1) continue;
      if (w !== r) {
        f.bodyA[w] = f.bodyA[r]!;
        f.bodyB[w] = f.bodyB[r]!;
        f.data.copyWithin(w * CONTACT_STRIDE, r * CONTACT_STRIDE, (r + 1) * CONTACT_STRIDE);
        f.local.copyWithin(w * 3, r * 3, (r + 1) * 3);
        f.localB.copyWithin(w * 3, r * 3, (r + 1) * 3);
        f.separation[w] = f.separation[r]!;
        f.closingSpeed[w] = f.closingSpeed[r]!;
      }
      w++;
    }
    f.count = w;
    // Re-project: p = c_A + R_A · local (A's pose after the step), one pose read per run of equal
    // A. The separation follows the motion of the point fixed in A relative to the point fixed in B
    // along the normal: sep_end = sep_rec + (ΔpA − ΔpB) · n_BA (a planar contact model over one step).
    {
      const loc = f.local, locB = f.localB, data = f.data, sep = f.separation;
      let lastA = -1, cx = 0, cy = 0, cz = 0, qx = 0, qy = 0, qz = 0, qw = 1;
      let lastB = -1, ex = 0, ey = 0, ez = 0, rx = 0, ry = 0, rz = 0, rw = 1;
      for (let e = 0; e < w; e++) {
        const l = 3 * e;
        const d = e * CONTACT_STRIDE;
        const ox = data[d]!, oy = data[d + 1]!, oz = data[d + 2]!;
        let ax = ox, ay = oy, az = oz, bx = ox, by = oy, bz = oz;
        const lx = loc[l]!;
        if (lx === lx) {
          const a = f.bodyA[e]!;
          if (a !== lastA) {
            const b = this.bodies[a]!.body;
            const c = b.GetCenterOfMassPosition();
            cx = c.GetX(); cy = c.GetY(); cz = c.GetZ();
            const q = b.GetRotation();
            qx = q.GetX(); qy = q.GetY(); qz = q.GetZ(); qw = q.GetW();
            lastA = a;
          }
          const ly = loc[l + 1]!, lz = loc[l + 2]!;
          const tx = 2 * (qy * lz - qz * ly), ty = 2 * (qz * lx - qx * lz), tz = 2 * (qx * ly - qy * lx);
          ax = cx + lx + qw * tx + (qy * tz - qz * ty);
          ay = cy + ly + qw * ty + (qz * tx - qx * tz);
          az = cz + lz + qw * tz + (qx * ty - qy * tx);
          data[d] = ax;
          data[d + 1] = ay;
          data[d + 2] = az;
        }
        const mx = locB[l]!;
        if (mx === mx) {
          const bb = f.bodyB[e]!;
          if (bb !== lastB) {
            const b = this.bodies[bb]!.body;
            const c = b.GetCenterOfMassPosition();
            ex = c.GetX(); ey = c.GetY(); ez = c.GetZ();
            const q = b.GetRotation();
            rx = q.GetX(); ry = q.GetY(); rz = q.GetZ(); rw = q.GetW();
            lastB = bb;
          }
          const my = locB[l + 1]!, mz = locB[l + 2]!;
          const tx = 2 * (ry * mz - rz * my), ty = 2 * (rz * mx - rx * mz), tz = 2 * (rx * my - ry * mx);
          bx = ex + mx + rw * tx + (ry * tz - rz * ty);
          by = ey + my + rw * ty + (rz * tx - rx * tz);
          bz = ez + mz + rw * tz + (rx * ty - ry * tx);
        }
        const s = sep[e]! + ((ax - bx) * data[d + 3]! + (ay - by) * data[d + 4]! + (az - bz) * data[d + 5]!);
        sep[e] = s;
        data[d + 6] = s < 0 ? -s : 0;
      }
    }
    const b = this.back;
    // Pairs Jolt reported this step must not also be carried over: on the step a pair
    // falls asleep it still fires callbacks, and the bodies are inactive by the end of it.
    const fresh = f.count;
    for (let i = 0; i < b.count && f.count < this.maxContacts; i++) {
      const ra = this.bodies[b.bodyA[i]!], rb = this.bodies[b.bodyB[i]!];
      if (!ra || !rb) continue;
      if (ra.body.IsActive() || rb.body.IsActive()) continue;
      const a = b.bodyA[i]!, bb = b.bodyB[i]!;
      let reported = false;
      for (let k = 0; k < fresh; k++) {
        if (f.bodyA[k] === a && f.bodyB[k] === bb) {
          reported = true;
          break;
        }
      }
      if (reported) continue;
      const e = f.count++;
      f.bodyA[e] = b.bodyA[i]!;
      f.bodyB[e] = b.bodyB[i]!;
      f.data.set(b.data.subarray(i * CONTACT_STRIDE, (i + 1) * CONTACT_STRIDE), e * CONTACT_STRIDE);
      f.data[e * CONTACT_STRIDE + 7] = 0;
      f.separation[e] = b.separation[i]!;
      f.closingSpeed[e] = 0;
      f.local[3 * e] = Number.NaN; // already at the (unchanged) sleeping pose
      f.localB[3 * e] = Number.NaN;
    }
  }

  private purgeContacts(buf: ContactBufferImpl, h: number): void {
    let w = 0;
    for (let r = 0; r < buf.count; r++) {
      if (buf.bodyA[r] === h || buf.bodyB[r] === h) continue;
      if (w !== r) {
        buf.bodyA[w] = buf.bodyA[r]!;
        buf.bodyB[w] = buf.bodyB[r]!;
        buf.data.copyWithin(w * CONTACT_STRIDE, r * CONTACT_STRIDE, (r + 1) * CONTACT_STRIDE);
        buf.local.copyWithin(w * 3, r * 3, (r + 1) * 3);
        buf.localB.copyWithin(w * 3, r * 3, (r + 1) * 3);
        buf.separation[w] = buf.separation[r]!;
        buf.closingSpeed[w] = buf.closingSpeed[r]!;
      }
      w++;
    }
    buf.count = w;
  }

  /** `h` = duration of the Jolt step whose lambdas are read (lambdas are impulses over it). */
  private checkBreaks(h: number): void {
    for (const j of this.breakable) {
      const r = this.joints[j]!;
      if (r.broken) continue;
      const lp = r.point ? r.point.GetTotalLambdaPosition() : r.six!.GetTotalLambdaPosition();
      const force = hypot3(lp.GetX(), lp.GetY(), lp.GetZ()) / h;
      if (force > r.maxForce) {
        r.constraint.SetEnabled(false);
        r.broken = true;
        this.bodies[r.child] && this.bi.ActivateBody(this.bodies[r.child]!.id);
      }
    }
  }
}
