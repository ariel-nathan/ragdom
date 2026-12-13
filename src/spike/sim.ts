/**
 * Jolt-backed implementation of the Phase 0 SpikeSim contract (route 1: individual
 * bodies + constraints, every joint motor driven by us).
 */
import initJolt from 'jolt-physics';
import type { BodyDesc, Quat, ShapeDesc, SpikeSim, SpikeSimOptions, Vec3 } from '../contract/phase0.js';
import { FRAME_STRIDE } from '../contract/phase0.js';
import {
  HUMANOID,
  shapeInertiaDiag,
  shapeLowestY,
  type HingeJointDef,
  type PartDef,
  type SwingTwistJointDef,
} from './humanoid.js';
import {
  DEG,
  qAngleBetween,
  qConj,
  qFromBasis,
  qFromRotVec,
  qMul,
  qRotate,
  qSwingTwistX,
  qTwistAngle,
  vAdd,
  vCross,
  vDot,
  vLen,
  vNorm,
  vScale,
  vSub,
  type Q4,
  type V3,
} from './math.js';

type JoltModule = Awaited<ReturnType<typeof initJolt>>;
let joltPromise: Promise<JoltModule> | null = null;
/** The WASM module is instantiated once per process and shared by all sims. */
export function loadJolt(): Promise<JoltModule> {
  joltPromise ??= initJolt();
  return joltPromise;
}

// ---------------------------------------------------------------------------------------------
// Options
// ---------------------------------------------------------------------------------------------

export type DriveMode = 'stiffness' | 'frequency';

/** Extra knobs used by the report scenarios. Not part of the contract. */
export interface SpikeInternalOptions extends SpikeSimOptions {
  /** Motor spring parametrisation. Default 'stiffness'. */
  readonly driveMode?: DriveMode;
  /** Stiffness mode: multiplies every joint's table stiffness (damping scales by sqrt to keep zeta). */
  readonly stiffnessMultiplier?: number;
  /** Frequency mode: drive frequency in Hz used for every joint. */
  readonly frequencyHz?: number;
  /** Damping ratio target (stiffness mode: via estimated chain inertia; frequency mode: exact). */
  readonly dampingRatio?: number;
  readonly velocitySteps?: number;
  readonly positionSteps?: number;
  /** Per-body solver iteration override for character bodies (0 = use global). */
  readonly bodyVelocityStepsOverride?: number;
  readonly bodyPositionStepsOverride?: number;
  /** Root-first constraint priorities, as RagdollSettings::CalculateConstraintPriorities does. */
  readonly constraintPriorities?: boolean;
  /** 'stabilized' = Jolt RagdollSettings::Stabilize step 2 (parent inertia >= children), masses unchanged. */
  readonly inertia?: 'exact' | 'stabilized';
  /** Raise every principal moment to at least this fraction of the body's largest moment (0 = off). */
  readonly inertiaIsotropy?: number;
  /** Passive joint friction (motor off) as a fraction of the joint's max torque. */
  readonly passiveFriction?: number;
  readonly allowSleeping?: boolean;
  readonly baumgarte?: number;
  /** Height of the pinned pelvis centre (m). */
  readonly pinHeight?: number;
  /** Per-body angular velocity clamp, rad/s (Jolt default 0.25*PI*60 = 47.1). */
  readonly maxAngularVelocity?: number;
  /** Use linear-cast CCD for character bodies. */
  readonly ccd?: boolean;
  /**
   * Adaptive substepping after violent impulses: if applyImpulse would change a body's
   * velocity by more than `dvThreshold` m/s (|J|/m), the next `frames` step() calls use at
   * least `substeps` substeps. null = off.
   */
  readonly impactBoost?: { readonly dvThreshold: number; readonly substeps: number; readonly frames: number } | null;
}

export const DEFAULT_OPTIONS = {
  characters: 1,
  substeps: 2,
  muscleScale: 1,
  pinPelvis: false,
  driveMode: 'stiffness' as DriveMode,
  stiffnessMultiplier: 1,
  frequencyHz: 8,
  dampingRatio: 1,
  velocitySteps: 20,
  positionSteps: 4,
  bodyVelocityStepsOverride: 0,
  bodyPositionStepsOverride: 0,
  constraintPriorities: true,
  inertia: 'stabilized' as 'exact' | 'stabilized',
  inertiaIsotropy: 0,
  passiveFriction: 0.02,
  allowSleeping: true,
  baumgarte: 0.2,
  pinHeight: 1.3,
  maxAngularVelocity: 0.25 * Math.PI * 60,
  ccd: false,
  impactBoost: { dvThreshold: 8, substeps: 8, frames: 20 } as { dvThreshold: number; substeps: number; frames: number } | null,
};
export type ResolvedOptions = typeof DEFAULT_OPTIONS;

// ---------------------------------------------------------------------------------------------
// Internal interface
// ---------------------------------------------------------------------------------------------

export interface JointInfo {
  readonly index: number;
  readonly name: string;
  readonly character: number;
  readonly type: 'swingTwist' | 'hinge';
  readonly parentBody: number;
  readonly childBody: number;
}

export interface JointMetrics {
  /** Angle between current and target relative orientation, degrees. */
  readonly poseErrorDeg: Float64Array;
  /** Distance between the two constraint anchor points, metres. */
  readonly separation: Float64Array;
  /** Worst limit exceedance, degrees (0 inside limits). */
  readonly limitViolationDeg: Float64Array;
  /** Hinges only: angle between the two bodies' hinge axes, degrees (0 for ball joints). */
  readonly hingeAxisErrorDeg: Float64Array;
  /** Hinges only: current flexion angle, degrees (negative = hyperextension past rest). */
  readonly hingeAngleDeg: Float64Array;
}

export interface BodyState {
  readonly pos: Float64Array;
  readonly rot: Float64Array;
  readonly linVel: Float64Array;
  readonly angVel: Float64Array;
}

export interface SpikeSimInternal extends SpikeSim {
  readonly options: Readonly<ResolvedOptions>;
  readonly joints: readonly JointInfo[];
  /** Number of character bodies (they occupy ids 0..n-1; the ground comes after). */
  readonly numCharacterBodies: number;
  readonly bodiesPerCharacter: number;
  jointIndex(character: number, name: string): number;
  bodyIndex(character: number, name: string): number;
  /**
   * Drive target for one joint: rotation D of the child relative to the parent, expressed
   * in the character's anatomical (world-at-rest) axes, applied on top of the rest pose.
   * Identity = rest pose. For hinges only the component about the hinge axis is used.
   */
  setJointTarget(joint: number, d: Quat): void;
  /** Hinge convenience: target flexion angle in radians. */
  setHingeTarget(joint: number, angle: number): void;
  /**
   * Ball-joint convenience: point the child's twist axis along `dir` (anatomical axes, i.e. as
   * if the parent were in its rest orientation) using the minimum-twist rotation in the
   * joint's constraint frame, then add `twist` radians about the segment axis. This avoids
   * the large implicit twist that a single big rotation (e.g. 170 deg about X) carries.
   */
  setJointTargetDirection(joint: number, dir: Vec3, twist?: number): void;
  resetTargets(): void;
  /** Per-joint strength multiplier on top of the global muscle scale (0..1+). */
  setJointScale(joint: number, scale: number): void;
  /** Per-joint stiffness multiplier (damping follows sqrt), independent of muscle scale. */
  setJointStiffnessMultiplier(joint: number, mult: number): void;
  /** Degrees by which Jolt clamped the last requested target into the joint limits. */
  targetClampDeg(joint: number): number;
  jointMetrics(): JointMetrics;
  bodyState(): BodyState;
  characterCom(character: number): V3;
  /** Lowest point of any character body (m); negative = ground penetration. */
  lowestPoint(): number;
  /** Raw Jolt objects, for experiments (lambdas etc.). */
  readonly jolt: { readonly module: JoltModule; readonly constraints: readonly unknown[] };
}

// ---------------------------------------------------------------------------------------------
// Implementation
// ---------------------------------------------------------------------------------------------

const LAYER_NON_MOVING = 0;
const LAYER_MOVING = 1;

interface BodyRec {
  readonly desc: BodyDesc;
  readonly body: initJolt.Body;
  readonly id: initJolt.BodyID;
  readonly restPos: V3;
  readonly restRot: Q4;
  readonly partIndex: number;
}

interface JointRec {
  readonly info: JointInfo;
  readonly def: SwingTwistJointDef | HingeJointDef;
  readonly constraint: initJolt.TwoBodyConstraint;
  readonly st: initJolt.SwingTwistConstraint | null;
  readonly hinge: initJolt.HingeConstraint | null;
  /** [swing, twist] for swing-twist; [motor] for hinges. */
  readonly motors: initJolt.MotorSettings[];
  readonly springs: initJolt.SpringSettings[];
  /** Damping coefficient per motor (stiffness mode, at muscle 1, multiplier 1). */
  readonly damping: number[];
  readonly k: number;
  readonly tau: number;
  readonly anchor1: V3; // body-local anchor points
  readonly anchor2: V3;
  readonly restRel: Q4; // q1^-1 q2 at rest
  readonly parentRestRot: Q4;
  readonly c1: Q4; // constraint space -> body local
  readonly c2: Q4;
  readonly halfPlane: number; // rad, limits rotation about CS Y
  readonly halfNormal: number; // rad, limits rotation about CS Z
  readonly twistMin: number;
  readonly twistMax: number;
  readonly cone: boolean;
  readonly hingeAxis1: V3; // body1 local
  readonly hingeMin: number;
  readonly hingeMax: number;
  targetRel: Q4;
  clampDeg: number;
  scale: number;
  stiffMul: number;
  motorOn: boolean;
}

function chainInertiaAbout(
  parts: readonly PartDef[],
  childIdx: number,
  anchor: readonly number[],
  axis: readonly number[],
  inertia: readonly V3[],
): number {
  // Sum over the child and all its descendants.
  const names = new Set<string>([parts[childIdx]!.name]);
  let total = 0;
  for (let i = childIdx; i < parts.length; i++) {
    const p = parts[i]!;
    if (i !== childIdx && !(p.parent !== null && names.has(p.parent))) continue;
    names.add(p.name);
    const d = inertia[i]!;
    const aLocal = qRotate(qConj(p.rotation), axis);
    const own = d[0] * aLocal[0] * aLocal[0] + d[1] * aLocal[1] * aLocal[1] + d[2] * aLocal[2] * aLocal[2];
    const r = vSub(p.position, anchor);
    const along = vDot(r, axis);
    total += own + p.mass * (vDot(r, r) - along * along);
  }
  return total;
}

function computeInertia(parts: readonly PartDef[], mode: 'exact' | 'stabilized', isotropy: number): V3[] {
  const diag = parts.map((p) => shapeInertiaDiag(p.shape, p.mass));
  if (mode === 'stabilized') {
    // RagdollSettings::Stabilize step 2: parents' principal moments >= min(2 * own largest, sum of children).
    const largest = diag.map((d) => Math.max(d[0], d[1], d[2]));
    const childSum = parts.map(() => 0);
    const idx = new Map(parts.map((p, i) => [p.name, i]));
    for (let i = parts.length - 1; i > 0; i--) {
      const parent = parts[i]!.parent;
      if (parent === null) continue;
      const pi = idx.get(parent)!;
      childSum[pi]! += largest[i]! + childSum[i]!;
    }
    for (let i = 0; i < parts.length; i++) {
      if (childSum[i]! === 0) continue;
      const minimum = Math.min(2 * largest[i]!, childSum[i]!);
      const d = diag[i]!;
      diag[i] = [Math.max(d[0], minimum), Math.max(d[1], minimum), Math.max(d[2], minimum)];
    }
  }
  if (isotropy > 0) {
    for (let i = 0; i < diag.length; i++) {
      const d = diag[i]!;
      const m = Math.max(d[0], d[1], d[2]) * isotropy;
      diag[i] = [Math.max(d[0], m), Math.max(d[1], m), Math.max(d[2], m)];
    }
  }
  return diag;
}

export async function createSpikeSimInternal(opts: SpikeInternalOptions = {}): Promise<SpikeSimInternal> {
  const J = await loadJolt();
  const o: ResolvedOptions = { ...DEFAULT_OPTIONS };
  for (const [k, v] of Object.entries(opts)) if (v !== undefined) (o as Record<string, unknown>)[k] = v;
  const nChars = Math.max(1, Math.floor(o.characters));
  const parts = HUMANOID;
  const P = parts.length;
  const partIndex = new Map(parts.map((p, i) => [p.name, i]));

  // ---- World -------------------------------------------------------------------------------
  const objectFilter = new J.ObjectLayerPairFilterTable(2);
  objectFilter.EnableCollision(LAYER_NON_MOVING, LAYER_MOVING);
  objectFilter.EnableCollision(LAYER_MOVING, LAYER_MOVING);
  const bpNonMoving = new J.BroadPhaseLayer(0);
  const bpMoving = new J.BroadPhaseLayer(1);
  const bpInterface = new J.BroadPhaseLayerInterfaceTable(2, 2);
  bpInterface.MapObjectToBroadPhaseLayer(LAYER_NON_MOVING, bpNonMoving);
  bpInterface.MapObjectToBroadPhaseLayer(LAYER_MOVING, bpMoving);
  J.destroy(bpNonMoving);
  J.destroy(bpMoving);
  const bpFilter = new J.ObjectVsBroadPhaseLayerFilterTable(bpInterface, 2, objectFilter, 2);
  const settings = new J.JoltSettings();
  settings.mObjectLayerPairFilter = objectFilter;
  settings.mBroadPhaseLayerInterface = bpInterface;
  settings.mObjectVsBroadPhaseLayerFilter = bpFilter;
  settings.mMaxBodies = 64 + nChars * P;
  settings.mMaxBodyPairs = 4096 + nChars * 512;
  settings.mMaxContactConstraints = 4096 + nChars * 512;
  const jolt = new J.JoltInterface(settings);
  J.destroy(settings);
  const physicsSystem = jolt.GetPhysicsSystem();
  const bi = physicsSystem.GetBodyInterface();

  const ps = new J.PhysicsSettings();
  ps.mNumVelocitySteps = o.velocitySteps;
  ps.mNumPositionSteps = o.positionSteps;
  ps.mBaumgarte = o.baumgarte;
  physicsSystem.SetPhysicsSettings(ps);
  J.destroy(ps);

  // Scratch objects reused for every call (no per-step Jolt allocations).
  const sV = new J.Vec3(0, 0, 0);
  const sV2 = new J.Vec3(0, 0, 0);
  const sR = new J.RVec3(0, 0, 0);
  const sQ = new J.Quat(0, 0, 0, 1);
  sV.Set(0, -9.81, 0);
  physicsSystem.SetGravity(sV);

  const setV = (v: readonly number[]): initJolt.Vec3 => (sV.Set(v[0]!, v[1]!, v[2]!), sV);
  const setR = (v: readonly number[]): initJolt.RVec3 => (sR.Set(v[0]!, v[1]!, v[2]!), sR);
  const setQ = (q: readonly number[]): initJolt.Quat => (sQ.Set(q[0]!, q[1]!, q[2]!, q[3]!), sQ);

  // Collision filter: one shared table; group id = character index, sub group = part index.
  const groupFilter = new J.GroupFilterTable(P);
  groupFilter.AddRef();
  for (let i = 0; i < P; i++) {
    const parent = parts[i]!.parent;
    if (parent !== null) groupFilter.DisableCollision(i, partIndex.get(parent)!);
  }

  const inertia = computeInertia(parts, o.inertia, o.inertiaIsotropy);

  const bodies: BodyDesc[] = [];
  const recs: BodyRec[] = [];
  const pinLift = o.pinPelvis ? o.pinHeight - parts[0]!.position[1] : 0;
  const SPAWN_CLEARANCE = 0.002;

  for (let c = 0; c < nChars; c++) {
    const offset: V3 = [c * 1.5, SPAWN_CLEARANCE + pinLift, 0];
    for (let i = 0; i < P; i++) {
      const p = parts[i]!;
      const shape = makeShape(J, p.shape);
      const pos = vAdd(p.position, offset);
      const kinematic = o.pinPelvis && p.parent === null;
      const bcs = new J.BodyCreationSettings(
        shape,
        setR(pos),
        setQ(p.rotation),
        kinematic ? J.EMotionType_Kinematic : J.EMotionType_Dynamic,
        LAYER_MOVING,
      );
      bcs.mFriction = p.friction;
      bcs.mRestitution = 0;
      bcs.mOverrideMassProperties = J.EOverrideMassProperties_MassAndInertiaProvided;
      const mp = bcs.mMassPropertiesOverride;
      mp.mMass = p.mass;
      const d = inertia[i]!;
      sV2.Set(d[0], d[1], d[2]);
      mp.mInertia = J.Mat44.prototype.sScaleVec3(sV2);
      const cg = new J.CollisionGroup(groupFilter, c, i);
      bcs.mCollisionGroup = cg;
      J.destroy(cg);
      bcs.mAllowSleeping = o.allowSleeping;
      bcs.mMaxAngularVelocity = o.maxAngularVelocity;
      if (o.ccd) bcs.mMotionQuality = J.EMotionQuality_LinearCast;
      if (o.bodyVelocityStepsOverride > 0) bcs.mNumVelocityStepsOverride = o.bodyVelocityStepsOverride;
      if (o.bodyPositionStepsOverride > 0) bcs.mNumPositionStepsOverride = o.bodyPositionStepsOverride;
      const body = bi.CreateBody(bcs);
      J.destroy(bcs);
      bi.AddBody(body.GetID(), J.EActivation_Activate);
      const desc: BodyDesc = { id: bodies.length, name: p.name, role: 'character', character: c, shape: p.shape, mass: p.mass };
      bodies.push(desc);
      recs.push({ desc, body, id: body.GetID(), restPos: pos, restRot: [...p.rotation] as Q4, partIndex: i });
    }
  }
  const numCharBodies = recs.length;

  // Ground: 200 x 200 m box whose top face is y = 0.
  const groundShape = new J.BoxShape(setV([100, 1, 100]), 0.05);
  const groundBcs = new J.BodyCreationSettings(groundShape, setR([0, -1, 0]), setQ([0, 0, 0, 1]), J.EMotionType_Static, LAYER_NON_MOVING);
  groundBcs.mFriction = 1.0;
  groundBcs.mRestitution = 0;
  const groundBody = bi.CreateBody(groundBcs);
  J.destroy(groundBcs);
  bi.AddBody(groundBody.GetID(), J.EActivation_DontActivate);
  const groundDesc: BodyDesc = { id: bodies.length, name: 'ground', role: 'static', character: -1, shape: { kind: 'box', halfExtents: [100, 1, 100] }, mass: 0 };
  bodies.push(groundDesc);
  const allBodies: { body: initJolt.Body }[] = [...recs, { body: groundBody }];

  // ---- Joints ------------------------------------------------------------------------------
  const sm = o.driveMode === 'stiffness' ? J.ESpringMode_StiffnessAndDamping : J.ESpringMode_FrequencyAndDamping;
  const jointRecs: JointRec[] = [];
  const priorities = computePriorities(parts);

  for (let c = 0; c < nChars; c++) {
    const offset: V3 = [c * 1.5, SPAWN_CLEARANCE + pinLift, 0];
    for (let i = 0; i < P; i++) {
      const p = parts[i]!;
      const def = p.joint;
      if (!def || p.parent === null) continue;
      const pi = partIndex.get(p.parent)!;
      const r1 = recs[c * P + pi]!;
      const r2 = recs[c * P + i]!;
      const anchorW = vAdd(def.anchor, offset);
      const anchor1 = qRotate(qConj(r1.restRot), vSub(anchorW, r1.restPos));
      const anchor2 = qRotate(qConj(r2.restRot), vSub(anchorW, r2.restPos));
      const restRel = qMul(qConj(r1.restRot), r2.restRot);
      const passive = o.passiveFriction * def.maxTorque;

      let constraint: initJolt.TwoBodyConstraint;
      let st: initJolt.SwingTwistConstraint | null = null;
      let hinge: initJolt.HingeConstraint | null = null;
      const motors: initJolt.MotorSettings[] = [];
      const springs: initJolt.SpringSettings[] = [];
      const damping: number[] = [];
      let c1: Q4 = [0, 0, 0, 1];
      let c2: Q4 = [0, 0, 0, 1];
      let halfPlane = 0, halfNormal = 0, twistMin = 0, twistMax = 0, cone = false;
      let hingeAxis1: V3 = [1, 0, 0], hingeMin = 0, hingeMax = 0;

      if (def.type === 'swingTwist') {
        const t = vNorm(def.twistAxis);
        const pAx = vNorm(def.swing1.axis);
        const sAx = vCross(pAx, t); // Jolt CS Y axis (rotation about it limited by plane half cone)
        const sign2 = Math.sign(vDot(sAx, def.swing2.axis));
        const rangeA = def.swing1.range;
        const rangeB: [number, number] = sign2 > 0 ? [def.swing2.range[0], def.swing2.range[1]] : [-def.swing2.range[1], -def.swing2.range[0]];
        const cA = ((rangeA[0] + rangeA[1]) / 2) * DEG;
        const cB = ((rangeB[0] + rangeB[1]) / 2) * DEG;
        halfNormal = ((rangeA[1] - rangeA[0]) / 2) * DEG;
        halfPlane = ((rangeB[1] - rangeB[0]) / 2) * DEG;
        twistMin = def.twist[0] * DEG;
        twistMax = def.twist[1] * DEG;
        cone = def.swingType === 'cone';
        // Asymmetric ranges: rotate body 1's constraint frame to the centre of the range.
        const qOff = qFromRotVec(vAdd(vScale(pAx, cA), vScale(sAx, cB)));
        const t1 = qRotate(qOff, t);
        const p1 = qRotate(qOff, pAx);

        const s = new J.SwingTwistConstraintSettings();
        s.mSpace = J.EConstraintSpace_WorldSpace;
        s.mPosition1 = setR(anchorW);
        s.mPosition2 = setR(anchorW);
        s.mTwistAxis1 = setV(t1);
        s.mPlaneAxis1 = setV(p1);
        s.mTwistAxis2 = setV(t);
        s.mPlaneAxis2 = setV(pAx);
        s.mSwingType = cone ? J.ESwingType_Cone : J.ESwingType_Pyramid;
        s.mNormalHalfConeAngle = halfNormal;
        s.mPlaneHalfConeAngle = halfPlane;
        s.mTwistMinAngle = twistMin;
        s.mTwistMaxAngle = twistMax;
        s.mMaxFrictionTorque = passive;
        for (const ms of [s.mSwingMotorSettings, s.mTwistMotorSettings]) {
          ms.mSpringSettings.mMode = sm;
          ms.mMinTorqueLimit = -def.maxTorque;
          ms.mMaxTorqueLimit = def.maxTorque;
        }
        constraint = J.castObject(s.Create(r1.body, r2.body), J.TwoBodyConstraint);
        J.destroy(s);
        st = J.castObject(constraint, J.SwingTwistConstraint);
        motors.push(st.GetSwingMotorSettings(), st.GetTwistMotorSettings());
        // Our own copy of Jolt's constraint frames, verified below.
        c1 = qMul(qConj(r1.restRot), qFromBasis(t1, vCross(p1, t1), p1));
        c2 = qMul(qConj(r2.restRot), qFromBasis(t, vCross(pAx, t), pAx));
        const jc1 = st.GetConstraintToBody1();
        const jc1a: Q4 = [jc1.GetX(), jc1.GetY(), jc1.GetZ(), jc1.GetW()];
        const jc2 = st.GetConstraintToBody2();
        const jc2a: Q4 = [jc2.GetX(), jc2.GetY(), jc2.GetZ(), jc2.GetW()];
        if (qAngleBetween(jc1a, c1) > 1e-3 || qAngleBetween(jc2a, c2) > 1e-3) {
          throw new Error(`constraint frame mismatch on ${def.name}`);
        }
        const iSwing =
          0.5 * (chainInertiaAbout(parts, i, def.anchor, pAx, inertia) + chainInertiaAbout(parts, i, def.anchor, sAx, inertia));
        const iTwist = chainInertiaAbout(parts, i, def.anchor, t, inertia);
        damping.push(2 * o.dampingRatio * Math.sqrt(def.stiffness * iSwing), 2 * o.dampingRatio * Math.sqrt(def.stiffness * iTwist));
      } else {
        const axis = vNorm(def.axis);
        const s = new J.HingeConstraintSettings();
        s.mSpace = J.EConstraintSpace_WorldSpace;
        s.mPoint1 = setR(anchorW);
        s.mPoint2 = setR(anchorW);
        s.mHingeAxis1 = setV(axis);
        s.mHingeAxis2 = setV(axis);
        s.mNormalAxis1 = setV(def.normal);
        s.mNormalAxis2 = setV(def.normal);
        hingeMin = def.range[0] * DEG;
        hingeMax = def.range[1] * DEG;
        s.mLimitsMin = hingeMin;
        s.mLimitsMax = hingeMax;
        s.mMaxFrictionTorque = passive;
        const ms = s.mMotorSettings;
        ms.mSpringSettings.mMode = sm;
        ms.mMinTorqueLimit = -def.maxTorque;
        ms.mMaxTorqueLimit = def.maxTorque;
        constraint = J.castObject(s.Create(r1.body, r2.body), J.TwoBodyConstraint);
        J.destroy(s);
        hinge = J.castObject(constraint, J.HingeConstraint);
        motors.push(hinge.GetMotorSettings());
        hingeAxis1 = qRotate(qConj(r1.restRot), axis);
        const iH = chainInertiaAbout(parts, i, def.anchor, axis, inertia);
        damping.push(2 * o.dampingRatio * Math.sqrt(def.stiffness * iH));
      }
      for (const m of motors) springs.push(m.get_mSpringSettings());
      if (o.constraintPriorities) constraint.SetConstraintPriority(priorities[i]!);
      physicsSystem.AddConstraint(constraint);

      const info: JointInfo = {
        index: jointRecs.length,
        name: def.name,
        character: c,
        type: def.type,
        parentBody: r1.desc.id,
        childBody: r2.desc.id,
      };
      jointRecs.push({
        info, def, constraint, st, hinge, motors, springs, damping,
        k: def.stiffness, tau: def.maxTorque,
        anchor1, anchor2, restRel, parentRestRot: r1.restRot, c1, c2,
        halfPlane, halfNormal, twistMin, twistMax, cone, hingeAxis1, hingeMin, hingeMax,
        targetRel: restRel, clampDeg: 0, scale: 1, stiffMul: 1, motorOn: false,
      });
    }
  }
  const joints = jointRecs.map((j) => j.info);

  // ---- Muscles -----------------------------------------------------------------------------
  let muscle = clamp01(o.muscleScale);

  function applyGains(j: JointRec): void {
    const e = muscle * j.scale;
    if (e <= 0) {
      if (j.st) {
        j.st.SetSwingMotorState(J.EMotorState_Off);
        j.st.SetTwistMotorState(J.EMotorState_Off);
      } else j.hinge!.SetMotorState(J.EMotorState_Off);
      j.motorOn = false;
      return;
    }
    const kScale = e * j.stiffMul * (o.driveMode === 'stiffness' ? o.stiffnessMultiplier : 1);
    for (let m = 0; m < j.motors.length; m++) {
      const spring = j.springs[m]!;
      if (o.driveMode === 'stiffness') {
        spring.mStiffness = kScale * j.k;
        spring.mDamping = Math.sqrt(kScale) * j.damping[m]!;
      } else {
        spring.mFrequency = Math.sqrt(kScale) * o.frequencyHz;
        spring.mDamping = o.dampingRatio;
      }
      const motor = j.motors[m]!;
      motor.mMaxTorqueLimit = e * j.tau;
      motor.mMinTorqueLimit = -e * j.tau;
    }
    if (!j.motorOn) {
      if (j.st) {
        j.st.SetSwingMotorState(J.EMotorState_Position);
        j.st.SetTwistMotorState(J.EMotorState_Position);
      } else j.hinge!.SetMotorState(J.EMotorState_Position);
      j.motorOn = true;
    }
  }

  function pushTarget(j: JointRec): void {
    if (j.st) {
      j.st.SetTargetOrientationBS(setQ(j.targetRel));
      // Detect clamping by Jolt (target outside the limits).
      const want = qMul(qMul(qConj(j.c1), j.targetRel), j.c2);
      const got = j.st.GetTargetOrientationCS();
      j.clampDeg = qAngleBetween(want, [got.GetX(), got.GetY(), got.GetZ(), got.GetW()]) / DEG;
    } else {
      const d = qMul(j.targetRel, qConj(j.restRel));
      const a = qTwistAngle(d, j.hingeAxis1);
      const clamped = Math.min(j.hingeMax, Math.max(j.hingeMin, a));
      j.clampDeg = Math.abs(clamped - a) / DEG;
      j.hinge!.SetTargetAngle(a);
    }
  }

  for (const j of jointRecs) {
    j.motorOn = false;
    applyGains(j);
    pushTarget(j);
  }

  // ---- State sampling ----------------------------------------------------------------------
  const nb = numCharBodies;
  const state = {
    pos: new Float64Array(nb * 3),
    rot: new Float64Array(nb * 4),
    linVel: new Float64Array(nb * 3),
    angVel: new Float64Array(nb * 3),
  };
  function sample(): void {
    for (let b = 0; b < nb; b++) {
      const body = recs[b]!.body;
      const p = body.GetPosition();
      state.pos[b * 3] = p.GetX();
      state.pos[b * 3 + 1] = p.GetY();
      state.pos[b * 3 + 2] = p.GetZ();
      const q = body.GetRotation();
      state.rot[b * 4] = q.GetX();
      state.rot[b * 4 + 1] = q.GetY();
      state.rot[b * 4 + 2] = q.GetZ();
      state.rot[b * 4 + 3] = q.GetW();
      const v = body.GetLinearVelocity();
      state.linVel[b * 3] = v.GetX();
      state.linVel[b * 3 + 1] = v.GetY();
      state.linVel[b * 3 + 2] = v.GetZ();
      const w = body.GetAngularVelocity();
      state.angVel[b * 3] = w.GetX();
      state.angVel[b * 3 + 1] = w.GetY();
      state.angVel[b * 3 + 2] = w.GetZ();
    }
  }
  const rotOf = (b: number): Q4 => [state.rot[b * 4]!, state.rot[b * 4 + 1]!, state.rot[b * 4 + 2]!, state.rot[b * 4 + 3]!];
  const posOf = (b: number): V3 => [state.pos[b * 3]!, state.pos[b * 3 + 1]!, state.pos[b * 3 + 2]!];

  const metrics: JointMetrics = {
    poseErrorDeg: new Float64Array(jointRecs.length),
    separation: new Float64Array(jointRecs.length),
    limitViolationDeg: new Float64Array(jointRecs.length),
    hingeAxisErrorDeg: new Float64Array(jointRecs.length),
    hingeAngleDeg: new Float64Array(jointRecs.length),
  };
  function computeJointMetrics(): void {
    for (let ji = 0; ji < jointRecs.length; ji++) {
      const j = jointRecs[ji]!;
      const b1 = j.info.parentBody, b2 = j.info.childBody;
      const q1 = rotOf(b1), q2 = rotOf(b2);
      const qRel = qMul(qConj(q1), q2);
      metrics.poseErrorDeg[ji] = qAngleBetween(qRel, j.targetRel) / DEG;
      const a1 = vAdd(posOf(b1), qRotate(q1, j.anchor1));
      const a2 = vAdd(posOf(b2), qRotate(q2, j.anchor2));
      metrics.separation[ji] = vLen(vSub(a1, a2));
      if (j.st) {
        const qcs = qMul(qMul(qConj(j.c1), qRel), j.c2);
        const { swing, twist } = qSwingTwistX(qcs);
        let ta = 2 * Math.atan2(twist[0], twist[3]);
        if (ta > Math.PI) ta -= 2 * Math.PI;
        if (ta < -Math.PI) ta += 2 * Math.PI;
        let v = Math.max(0, ta - j.twistMax, j.twistMin - ta);
        const sw = swing[3] < 0 ? [-swing[0], -swing[1], -swing[2], -swing[3]] : swing;
        if (j.cone) {
          const sy = sw[1]!, sz = sw[2]!;
          const sl = Math.hypot(sy, sz);
          if (sl > 1e-9) {
            const ang = 2 * Math.atan2(sl, sw[3]!);
            const dy = sy / sl, dz = sz / sl;
            const ey = Math.sin(j.halfPlane / 2), ez = Math.sin(j.halfNormal / 2);
            const sinB = 1 / Math.sqrt((dy / ey) ** 2 + (dz / ez) ** 2);
            const bound = 2 * Math.asin(Math.min(1, sinB));
            v = Math.max(v, ang - bound);
          }
        } else {
          const ay = 2 * Math.atan2(sw[1]!, sw[3]!);
          const az = 2 * Math.atan2(sw[2]!, sw[3]!);
          v = Math.max(v, Math.abs(ay) - j.halfPlane, Math.abs(az) - j.halfNormal);
        }
        metrics.limitViolationDeg[ji] = v / DEG;
        metrics.hingeAxisErrorDeg[ji] = 0;
      } else {
        const d = qMul(qRel, qConj(j.restRel));
        const a = qTwistAngle(d, j.hingeAxis1);
        metrics.limitViolationDeg[ji] = Math.max(0, a - j.hingeMax, j.hingeMin - a) / DEG;
        metrics.hingeAngleDeg[ji] = a / DEG;
        const ax = qRotate(d, j.hingeAxis1);
        metrics.hingeAxisErrorDeg[ji] = Math.acos(Math.min(1, Math.max(-1, vDot(ax, j.hingeAxis1)))) / DEG;
      }
    }
  }

  let simTime = 0;
  let boostFrames = 0;
  let disposed = false;
  const checkAlive = (): void => {
    if (disposed) throw new Error('SpikeSim used after dispose()');
  };

  const sim: SpikeSimInternal = {
    bodies,
    options: o,
    joints,
    numCharacterBodies: numCharBodies,
    bodiesPerCharacter: P,
    jolt: { module: J, constraints: jointRecs.map((j) => j.constraint) },

    step(dt: number): void {
      checkAlive();
      let sub = o.substeps;
      if (boostFrames > 0 && o.impactBoost) {
        sub = Math.max(sub, o.impactBoost.substeps);
        boostFrames--;
      }
      jolt.Step(dt, sub);
      simTime += dt;
    },

    readFrame(out?: Float32Array): Float32Array {
      checkAlive();
      const n = allBodies.length;
      const f = out ?? new Float32Array(n * FRAME_STRIDE);
      for (let b = 0; b < n; b++) {
        const body = allBodies[b]!.body;
        const p = body.GetPosition();
        const q = body.GetRotation();
        const k = b * FRAME_STRIDE;
        f[k] = p.GetX();
        f[k + 1] = p.GetY();
        f[k + 2] = p.GetZ();
        f[k + 3] = q.GetX();
        f[k + 4] = q.GetY();
        f[k + 5] = q.GetZ();
        f[k + 6] = q.GetW();
      }
      return f;
    },

    applyImpulse(bodyId: number, impulse: Vec3, worldPoint?: Vec3): void {
      checkAlive();
      const r = recs[bodyId];
      if (!r) return; // static / unknown bodies ignore impulses
      if (o.impactBoost && Math.hypot(impulse[0], impulse[1], impulse[2]) / r.desc.mass > o.impactBoost.dvThreshold) {
        boostFrames = o.impactBoost.frames;
      }
      if (worldPoint) bi.AddImpulse(r.id, setV(impulse), setR(worldPoint));
      else bi.AddImpulse(r.id, setV(impulse));
    },

    setMuscleScale(scale: number): void {
      checkAlive();
      const s = clamp01(scale);
      if (s === muscle) return;
      muscle = s;
      for (const j of jointRecs) applyGains(j);
      for (const r of recs) bi.ActivateBody(r.id);
    },

    reset(): void {
      checkAlive();
      sV2.Set(0, 0, 0);
      for (const r of recs) {
        sV.Set(0, 0, 0);
        bi.SetPositionRotationAndVelocity(r.id, setR(r.restPos), setQ(r.restRot), sV, sV2);
        bi.InvalidateContactCache(r.id);
        bi.ActivateBody(r.id);
      }
      boostFrames = 0;
      for (const j of jointRecs) {
        j.constraint.ResetWarmStart();
        j.scale = 1;
        j.stiffMul = 1;
        j.targetRel = j.restRel;
        applyGains(j);
        pushTarget(j);
      }
    },

    diagnostics(): Record<string, number> {
      checkAlive();
      sample();
      computeJointMetrics();
      let maxLin = 0, maxAng = 0, hasNaN = 0;
      for (let b = 0; b < nb; b++) {
        const lv = Math.hypot(state.linVel[b * 3]!, state.linVel[b * 3 + 1]!, state.linVel[b * 3 + 2]!);
        const av = Math.hypot(state.angVel[b * 3]!, state.angVel[b * 3 + 1]!, state.angVel[b * 3 + 2]!);
        if (!Number.isFinite(lv) || !Number.isFinite(av) || !Number.isFinite(state.pos[b * 3 + 1]!)) hasNaN = 1;
        maxLin = Math.max(maxLin, lv);
        maxAng = Math.max(maxAng, av);
      }
      let maxSep = 0, maxErr = 0, sumErr2 = 0, maxLim = 0, maxHinge = 0;
      const nj = jointRecs.length;
      for (let ji = 0; ji < nj; ji++) {
        maxSep = Math.max(maxSep, metrics.separation[ji]!);
        maxErr = Math.max(maxErr, metrics.poseErrorDeg[ji]!);
        sumErr2 += metrics.poseErrorDeg[ji]! ** 2;
        maxLim = Math.max(maxLim, metrics.limitViolationDeg[ji]!);
        maxHinge = Math.max(maxHinge, metrics.hingeAxisErrorDeg[ji]!);
      }
      const com = comOf(0);
      return {
        comHeight: com[1],
        maxLinearSpeed: maxLin,
        maxAngularSpeed: maxAng,
        maxJointSeparation: maxSep,
        maxPoseErrorDeg: maxErr,
        rmsPoseErrorDeg: Math.sqrt(sumErr2 / Math.max(1, nj)),
        maxLimitViolationDeg: maxLim,
        maxHingeAxisErrorDeg: maxHinge,
        groundPenetration: Math.max(0, -lowest()),
        numActiveBodies: physicsSystem.GetNumActiveBodies(J.EBodyType_RigidBody),
        hasNaN,
        muscleScale: muscle,
        simTime,
      };
    },

    dispose(): void {
      if (disposed) return;
      disposed = true;
      for (const j of jointRecs) physicsSystem.RemoveConstraint(j.constraint); // drops the last reference
      for (const b of allBodies) {
        const id = b.body.GetID();
        bi.RemoveBody(id);
        bi.DestroyBody(id);
      }
      groupFilter.Release();
      J.destroy(sV);
      J.destroy(sV2);
      J.destroy(sR);
      J.destroy(sQ);
      J.destroy(jolt); // also frees the layer filters / broadphase interface it owns
    },

    jointIndex(character: number, name: string): number {
      const j = jointRecs.find((r) => r.info.character === character && r.info.name === name);
      if (!j) throw new Error(`no joint ${name} on character ${character}`);
      return j.info.index;
    },

    bodyIndex(character: number, name: string): number {
      const i = partIndex.get(name);
      if (i === undefined || character < 0 || character >= nChars) throw new Error(`no body ${name} on character ${character}`);
      return character * P + i;
    },

    setJointTarget(joint: number, d: Quat): void {
      checkAlive();
      const j = jointRecs[joint]!;
      // D is given in anatomical (world-at-rest) axes; convert into the parent's local frame.
      const dLocal = qMul(qMul(qConj(j.parentRestRot), d), j.parentRestRot);
      if (j.hinge) {
        const a = qTwistAngle(dLocal, j.hingeAxis1);
        j.targetRel = qMul(axisAngleQ(j.hingeAxis1, a), j.restRel);
      } else {
        j.targetRel = qMul(dLocal, j.restRel);
      }
      pushTarget(j);
      bi.ActivateConstraint(j.constraint);
    },

    setJointTargetDirection(joint: number, dir: Vec3, twist = 0): void {
      checkAlive();
      const j = jointRecs[joint]!;
      if (!j.st) throw new Error(`${j.info.name} is not a ball joint`);
      const dLocal = qRotate(qConj(j.parentRestRot), vNorm(dir));
      const dcs = qRotate(qConj(j.c1), dLocal);
      // Shortest arc from CS X to dcs (pure swing: axis perpendicular to X).
      const cosA = Math.max(-1, Math.min(1, dcs[0]));
      const axis = vCross([1, 0, 0], dcs);
      const al = vLen(axis);
      const swing: Q4 = al < 1e-9 ? (cosA > 0 ? [0, 0, 0, 1] : [0, 0, 1, 0]) : axisAngleQ(vScale(axis, 1 / al), Math.acos(cosA));
      const qcs = qMul(swing, axisAngleQ([1, 0, 0], twist));
      j.targetRel = qMul(qMul(j.c1, qcs), qConj(j.c2));
      pushTarget(j);
      bi.ActivateConstraint(j.constraint);
    },

    setHingeTarget(joint: number, angle: number): void {
      checkAlive();
      const j = jointRecs[joint]!;
      if (!j.hinge) throw new Error(`${j.info.name} is not a hinge`);
      j.targetRel = qMul(axisAngleQ(j.hingeAxis1, angle), j.restRel);
      pushTarget(j);
      bi.ActivateConstraint(j.constraint);
    },

    resetTargets(): void {
      checkAlive();
      for (const j of jointRecs) {
        j.targetRel = j.restRel;
        pushTarget(j);
        bi.ActivateConstraint(j.constraint);
      }
    },

    setJointScale(joint: number, scale: number): void {
      checkAlive();
      const j = jointRecs[joint]!;
      j.scale = Math.max(0, scale);
      applyGains(j);
      bi.ActivateConstraint(j.constraint);
    },

    setJointStiffnessMultiplier(joint: number, mult: number): void {
      checkAlive();
      const j = jointRecs[joint]!;
      j.stiffMul = Math.max(0, mult);
      applyGains(j);
      bi.ActivateConstraint(j.constraint);
    },

    targetClampDeg(joint: number): number {
      return jointRecs[joint]!.clampDeg;
    },

    jointMetrics(): JointMetrics {
      checkAlive();
      sample();
      computeJointMetrics();
      return metrics;
    },

    bodyState(): BodyState {
      checkAlive();
      sample();
      return state;
    },

    characterCom(character: number): V3 {
      checkAlive();
      sample();
      return comOf(character);
    },

    lowestPoint(): number {
      checkAlive();
      sample();
      return lowest();
    },
  };

  function comOf(character: number): V3 {
    let m = 0, x = 0, y = 0, z = 0;
    for (let i = 0; i < P; i++) {
      const b = character * P + i;
      const mass = recs[b]!.desc.mass;
      m += mass;
      x += mass * state.pos[b * 3]!;
      y += mass * state.pos[b * 3 + 1]!;
      z += mass * state.pos[b * 3 + 2]!;
    }
    return [x / m, y / m, z / m];
  }

  function lowest(): number {
    let low = Infinity;
    for (let b = 0; b < nb; b++) low = Math.min(low, shapeLowestY(recs[b]!.desc.shape, posOf(b), rotOf(b)));
    return low;
  }

  return sim;
}

function axisAngleQ(axis: readonly number[], angle: number): Q4 {
  const s = Math.sin(angle / 2);
  return [axis[0]! * s, axis[1]! * s, axis[2]! * s, Math.cos(angle / 2)];
}

function clamp01(x: number): number {
  return Number.isFinite(x) ? Math.min(1, Math.max(0, x)) : 0;
}

function makeShape(J: JoltModule, s: ShapeDesc): initJolt.Shape {
  switch (s.kind) {
    case 'capsule':
      return new J.CapsuleShape(s.halfHeight, s.radius);
    case 'sphere':
      return new J.SphereShape(s.radius);
    case 'box': {
      const he = new J.Vec3(s.halfExtents[0], s.halfExtents[1], s.halfExtents[2]);
      const convexRadius = Math.min(0.01, 0.5 * Math.min(...s.halfExtents));
      const shape = new J.BoxShape(he, convexRadius);
      J.destroy(he);
      return shape;
    }
  }
}

/** Same scheme as RagdollSettings::CalculateConstraintPriorities: increases toward the root. */
function computePriorities(parts: readonly PartDef[]): number[] {
  const idx = new Map(parts.map((p, i) => [p.name, i]));
  const pr = parts.map(() => 0);
  for (let i = parts.length - 1; i >= 0; i--) {
    let cur = 0;
    let j: number | undefined = i;
    while (j !== undefined) {
      pr[j] = Math.max(pr[j]!, cur);
      cur++;
      const parent: string | null = parts[j]!.parent;
      j = parent === null ? undefined : idx.get(parent);
    }
  }
  return pr;
}
