/**
 * World + Character runtime (see world/types.ts for the public contract).
 *
 * Per World.step(), for every character in spawn order:
 *   1. backend.readStates + this step's contacts mapped to parts  → sensors.update
 *   2. behaviours.update(sensors)                                  → ControlFrame
 *   3. muscles.apply(frame): joint targets/drives + assists
 * then the quality policy may raise the substep count, and the backend steps once.
 *
 * Substeps of that step = max(base, largest ControlFrame.minSubsteps of the characters,
 * quality-policy boost). The behaviour request raises the base for that one step only
 * (backend.requestSubsteps: no boost side effects such as extra position iterations) and
 * applies whether or not the quality policy is enabled. Reported in `timings.substeps` /
 * `timings.requestedSubsteps`. ControlFrame.minVelocityIterations works the same way for the
 * solver's velocity iterations per substep (backend.requestVelocityIterations; `timings.velocityIterations`
 * / `timings.requestedVelocityIterations`).
 *
 * Collision groups: each character gets its own group id (its parts collide with each
 * other except parent/child pairs; different characters always collide). Statics and
 * props have no group.
 *
 * Quality policy (impact substepping; all thresholds in `QualityPolicyOptions`). The
 * world keeps a small schedule and asks the backend for boostSubsteps(max level, 1)
 * every step (the Jolt backend also raises its position iterations while boosted):
 *   a) Character.applyImpulse with Δv = |J|/m_part above `impulseDv` → `impulseSubsteps`
 *      for `impulseFrames` steps; above `severeDv` additionally `severeSubsteps` for the
 *      first `severeFrames` steps.
 *   b) Every step, before physics, → `fastSubsteps` for `fastFrames` steps when
 *      - a character part moves faster than `flingSpeed`, or
 *      - a part moves faster than `fastPartSpeed` and a raycast along its velocity hits
 *        something within |v|·dt·lookaheadFrames + lookaheadMargin (impact imminent), or
 *      - a contact of a character part closed faster than `impactSpeed` in the last step.
 */
import type { Quat, Rng, Vec3 } from '../core/types.js';
import { FIXED_DT, POSE_STRIDE, STATE_STRIDE } from '../core/types.js';
import { CONTACT_STRIDE } from '../backend/types.js';
import type { BackendOptions, BodyId, CreateBackend, PhysicsBackend, QueryFilter, QueryHit } from '../backend/types.js';
import type { BehaviourStack, BehaviourWorld, ControlFrame, CreateBehaviourStack } from '../behaviours/types.js';
import type { RigDefinition, RigInfo } from '../rig/types.js';
import type { CreateSensorSystem, GroundProbe, PartContacts, SensorInput, SensorSystem } from '../sensors/types.js';
import { DEG, qAngleBetween, qAxisAngle, qConj, qMul, qTwistAngle, hypot3 } from '../core/math.js';
import { createJoltBackend } from '../backend/jolt/index.js';
import { defaultHumanoid } from '../rig/variants.js';
import { createRigInfo } from '../rig/rigInfo.js';
import { buildRig, restPose } from '../rig/build.js';
import { createLimitFrames, jointDelta, limitViolation, type JointLimitFrame } from '../rig/limits.js';
import { createMuscleSystem } from '../muscles/muscles.js';
import type { MuscleOptions, MuscleSystem } from '../muscles/types.js';
import { createControlFrame } from '../muscles/controlFrame.js';
import { GroundLoadEstimator } from './footLoad.js';
import type {
  BodyView, Character, CharacterDiagnostics, CreateWorld, PropDesc, QualityPolicyOptions, SpawnOptions, StaticDesc, World, WorldOptions,
} from './types.js';

export type { QualityPolicyOptions } from './types.js';

export interface WorldDeps {
  readonly createSensorSystem: CreateSensorSystem;
  readonly createBehaviourStack: CreateBehaviourStack;
  readonly createRng: (seed: number) => Rng;
  /** Default: the Jolt backend. Ignored when WorldOptions.backend is given. */
  readonly createBackend?: CreateBackend;
  /**
   * Extra options for the backend this world creates itself (penetration slop, iterations; not substeps, which
   * WorldOptions.substeps sets). Ignored when WorldOptions.backend is given.
   */
  readonly backendOptions?: Omit<BackendOptions, 'substeps'>;
  /** WorldDeps.quality / allowSleep / muscles / groundProbeRange are defaults; the same WorldOptions fields override them. */
  readonly quality?: QualityPolicyOptions;
  /** Let character parts sleep when at rest. Default true. */
  readonly allowSleep?: boolean;
  readonly muscles?: MuscleOptions;
  /** Ground probe range below `fromY` (m). Default 20. */
  readonly groundProbeRange?: number;
}

/** Spawned characters start this far above the requested point so no part starts in contact. */
const SPAWN_CLEARANCE = 0.002;
const CONTACTS_PER_CHARACTER = 512;
/**
 * A backend contact point counts as touching when its end-of-step separation
 * (ContactBuffer.separation) is at most this (m). Jolt reports manifolds up to its speculative
 * contact distance (2 cm, measured at the start of each substep) BEFORE the shapes touch, and keeps
 * reporting a manifold while the surfaces stay within it; those points have separation > 0 and are
 * kept out of PartContacts (so out of touching / contact evidence / support points / foot-load
 * weights). Resting contacts sit at separation <= 0 (the solver holds them at or inside the
 * surface; the penetration slop is DEFAULT_PENETRATION_SLOP, Jolt's 2 cm): standing still for 10 s
 * the largest foot-point separation measured is -0.16 mm passive and +0.17 mm under bodyBalanceB, so 1 mm leaves a 6x
 * margin and nothing flickers (tests/core/contacts.test.ts), while a gap larger than 1 mm (a foot
 * hovering 2 mm above the ground at the spawn clearance, a heel lifting) is not reported as
 * contact. A lifting foot passes 1 mm within one step above 0.06 m/s. Deterministic, no
 * hysteresis needed (FootSensor.contact keeps its own 50 ms hold, FOOT_SUPPORT_HOLD_TIME).
 */
export const CONTACT_TOUCH_TOLERANCE = 0.001;

interface QualityResolved {
  enabled: boolean;
  impulseDv: number;
  impulseSubsteps: number;
  impulseFrames: number;
  severeDv: number;
  severeSubsteps: number;
  severeFrames: number;
  fastPartSpeed: number;
  lookaheadFrames: number;
  lookaheadMargin: number;
  flingSpeed: number;
  impactSpeed: number;
  fastSubsteps: number;
  fastFrames: number;
}

function resolveQuality(q: QualityPolicyOptions | undefined): QualityResolved {
  return {
    enabled: q?.enabled ?? true,
    impulseDv: q?.impulseDv ?? 8,
    impulseSubsteps: q?.impulseSubsteps ?? 8,
    impulseFrames: q?.impulseFrames ?? 6,
    severeDv: q?.severeDv ?? 30,
    severeSubsteps: q?.severeSubsteps ?? 16,
    severeFrames: q?.severeFrames ?? 3,
    fastPartSpeed: q?.fastPartSpeed ?? 3.5,
    lookaheadFrames: q?.lookaheadFrames ?? 3,
    lookaheadMargin: q?.lookaheadMargin ?? 0.3,
    flingSpeed: q?.flingSpeed ?? 6,
    impactSpeed: q?.impactSpeed ?? 2,
    fastSubsteps: q?.fastSubsteps ?? 4,
    fastFrames: q?.fastFrames ?? 3,
  };
}

/** Copy `src` into `dst` at offset `o`; true when any value differed. Allocation-free. */
function syncInto(src: Float32Array, dst: Float32Array, o: number): boolean {
  let changed = false;
  for (let i = 0; i < src.length; i++) {
    const v = src[i]!;
    if (v !== dst[o + i]) { changed = true; dst[o + i] = v; }
  }
  return changed;
}

function makePartContacts(cap: number): PartContacts {
  return {
    count: 0, part: new Int32Array(cap), self: new Uint8Array(cap), data: new Float32Array(cap * CONTACT_STRIDE),
    other: new Int32Array(cap).fill(-1), otherVelocity: new Float32Array(cap * 3), separation: new Float32Array(cap),
    closingSpeed: new Float32Array(cap),
  };
}

/*
 * The sensor input and the behaviour queries of a character are class instances with prototype
 * methods, not per-character closures: every world then calls the same function at each call site
 * (sensor probe, behaviour raycasts), which TurboFan inlines. With one closure per character, the
 * call sites of a second world (or a second character) saw several targets, were not inlined, and
 * boxed every double argument (about 0.3 kB per step in the sensors alone).
 */

/** SensorInput of one character; groundProbe: straight down, ignoring every character (own rig and others' limbs). */
class CharacterSensorInput implements SensorInput {
  time = 0;
  dt = FIXED_DT;
  private readonly probeHit: QueryHit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 1, 0] };
  private readonly probeOrigin: [number, number, number] = [0, 0, 0];
  private readonly down: Vec3 = [0, -1, 0];
  private readonly probeFilter: QueryFilter;
  private readonly range: number;

  constructor(
    private readonly world: WorldImpl,
    group: number,
    public states: Float32Array,
    public contacts: PartContacts,
    readonly partCopRaw: Float64Array,
  ) {
    this.probeFilter = { excludeGroup: group, layers: ['world', 'prop'] };
    this.range = world.groundProbeRange;
  }

  groundProbe(x: number, z: number, fromY: number, out: Parameters<GroundProbe>[3]): boolean {
    const probeOrigin = this.probeOrigin, probeHit = this.probeHit;
    probeOrigin[0] = x;
    probeOrigin[1] = fromY;
    probeOrigin[2] = z;
    if (!this.world.backend.raycast(probeOrigin, this.down, this.range, this.probeFilter, probeHit)) return false;
    out.height = probeHit.point[1];
    out.normal[0] = probeHit.normal[0];
    out.normal[1] = probeHit.normal[1];
    out.normal[2] = probeHit.normal[2];
    out.body = probeHit.body;
    // the sensor passes its own 3-array: fill it in place (point velocity of the hit body, 0 for statics)
    if (out.velocity) this.world.pointVelocity(probeHit.body, probeHit.point[0], probeHit.point[1], probeHit.point[2], out.velocity, 0);
    return true;
  }
}

/** BehaviourWorld of one character: queries ignore the own rig unless the filter says otherwise. */
class CharacterQueries implements BehaviourWorld {
  readonly ownFilter: QueryFilter;
  private readonly merged = new WeakMap<QueryFilter, QueryFilter>();

  constructor(
    private readonly be: PhysicsBackend,
    private readonly group: number,
  ) {
    this.ownFilter = { excludeGroup: group };
  }

  private filterFor(f: QueryFilter | undefined): QueryFilter {
    if (!f) return this.ownFilter;
    if (f.excludeGroup !== undefined) return f;
    let m = this.merged.get(f);
    if (!m) {
      m = f.layers ? { excludeGroup: this.group, layers: f.layers } : this.ownFilter;
      this.merged.set(f, m);
    }
    return m;
  }

  raycast(origin: Vec3, direction: Vec3, maxDistance: number, out: QueryHit, filter?: QueryFilter): boolean {
    return this.be.raycast(origin, direction, maxDistance, this.filterFor(filter), out);
  }

  sphereCast(origin: Vec3, radius: number, direction: Vec3, maxDistance: number, out: QueryHit, filter?: QueryFilter): boolean {
    return this.be.sphereCast(origin, radius, direction, maxDistance, this.filterFor(filter), out);
  }
}

class CharacterImpl implements Character {
  readonly id: number;
  readonly rig: RigInfo;
  readonly bodies: Int32Array;
  readonly joints: Int32Array;
  readonly sensorSystem: SensorSystem;
  readonly behaviours: BehaviourStack;
  readonly muscles: MuscleSystem;
  control: ControlFrame;
  readonly group: number;
  readonly contacts = makePartContacts(CONTACTS_PER_CHARACTER);
  readonly states: Float32Array;
  readonly input: SensorInput;
  readonly bworld: BehaviourWorld;
  readonly limits: JointLimitFrame[];
  readonly pinned: Uint8Array;
  /** Ground reaction estimate of every touching part, written into the contacts' impulse slots when the backend has no contact impulses. */
  readonly footLoad: GroundLoadEstimator;
  readonly ownGroupFilter: QueryFilter;
  spawnPosition: Vec3;
  spawnHeading: number;
  private readonly rot: Float32Array;
  private readonly world: WorldImpl;

  constructor(world: WorldImpl, id: number, rig: RigInfo, group: number, position: Vec3, heading: number, rng: Rng) {
    this.world = world;
    this.id = id;
    this.rig = rig;
    this.group = group;
    this.spawnPosition = position;
    this.spawnHeading = heading;
    const be = world.backend;
    const built = buildRig(be, rig, {
      position: [position[0], position[1] + SPAWN_CLEARANCE, position[2]],
      heading,
      group,
      namePrefix: `c${id}.`,
      allowSleep: world.allowSleep,
    });
    this.bodies = built.bodies;
    this.joints = built.joints;
    this.muscles = createMuscleSystem(be, rig, this.bodies, this.joints, world.muscleOptions);
    this.sensorSystem = world.deps.createSensorSystem(rig);
    this.behaviours = world.deps.createBehaviourStack(rig, rng);
    this.control = createControlFrame(rig.jointCount);
    this.states = new Float32Array(rig.partCount * STATE_STRIDE);
    this.rot = new Float32Array(rig.jointCount * 4);
    this.limits = createLimitFrames(rig);
    this.pinned = new Uint8Array(rig.partCount);
    this.footLoad = new GroundLoadEstimator(rig, this.bodies, this.joints);

    this.input = new CharacterSensorInput(world, group, this.states, this.contacts, this.footLoad.partCopRaw);
    // behaviour queries ignore the own rig unless the filter says otherwise
    const queries = new CharacterQueries(be, group);
    this.ownGroupFilter = queries.ownFilter;
    this.bworld = queries;
  }

  get sensors() {
    return this.sensorSystem.frame;
  }

  private part(p: number | string): number {
    const i = typeof p === 'number' ? p : this.rig.partIndex(p);
    if (!(i >= 0 && i < this.rig.partCount) || !Number.isInteger(i)) throw new Error(`character ${this.id}: no part ${String(p)}`);
    return i;
  }

  applyImpulse(part: number | string, impulse: Vec3, worldPoint?: Vec3): void {
    this.world.checkAlive();
    const i = this.part(part);
    const q = this.world.quality;
    if (q.enabled) this.world.noteImpulse(hypot3(impulse[0], impulse[1], impulse[2]) / this.rig.partMass[i]!);
    this.world.backend.applyImpulse(this.bodies[i]!, impulse, worldPoint);
  }

  setPinned(part: number | string, pinned: boolean): void {
    this.world.checkAlive();
    const i = this.part(part);
    const be = this.world.backend;
    const b = this.bodies[i]!;
    be.setMotionType(b, pinned ? 'kinematic' : 'dynamic');
    if (pinned) be.setBodyVelocity(b, [0, 0, 0], [0, 0, 0]);
    else be.wake(b);
    this.pinned[i] = pinned ? 1 : 0;
    this.sleepState = -1; // re-apply the sleep policy to the body's new motion type
  }

  reset(position?: Vec3, heading?: number): void {
    this.world.checkAlive();
    if (position) this.spawnPosition = position;
    if (heading !== undefined) this.spawnHeading = heading;
    const rig = this.rig;
    const P = rig.partCount;
    const pos = new Float64Array(P * 3);
    const rot = new Float64Array(P * 4);
    const sp = this.spawnPosition;
    restPose(rig, [sp[0], sp[1] + SPAWN_CLEARANCE, sp[2]], this.spawnHeading, pos, rot);
    const be = this.world.backend;
    for (let i = 0; i < P; i++) {
      const b = this.bodies[i]!;
      be.setBodyPose(b, [pos[i * 3]!, pos[i * 3 + 1]!, pos[i * 3 + 2]!], [rot[i * 4]!, rot[i * 4 + 1]!, rot[i * 4 + 2]!, rot[i * 4 + 3]!]);
      be.setBodyVelocity(b, [0, 0, 0], [0, 0, 0]);
      be.wake(b);
    }
    this.behaviours.reset();
    this.sensorSystem.reset();
    this.footLoad.reset();
    this.muscles.reset();
    this.assistStats.force = 0;
    this.assistStats.torque = 0;
    this.assistStats.netForce = 0;
    this.assistStats.netTorque = 0;
    this.contacts.count = 0;
    this.control = createControlFrame(rig.jointCount);
  }

  /** Assist usage of the last step (live view, refreshed by World.step after the muscles applied the frame). */
  readonly assistStats = { force: 0, torque: 0, netForce: 0, netTorque: 0 };

  /** Sleep policy last applied to the bodies: 1 allowed, 0 disallowed, -1 not applied yet. */
  private sleepState = -1;

  /**
   * Sleep policy: a character's bodies may sleep only while it is limp, i.e. every joint motor is
   * off (effective tone below the muscles' minTone) and no assist acts: a dead ragdoll at rest.
   * Otherwise sleeping is disallowed. The engine zeroes a body's velocity when it puts it to sleep,
   * which glitches the sensors (ground load, smoothed COM acceleration) and would need a wake rule
   * for every command path; a character with live muscles is never truly at rest anyway. A layer that
   * holds tone 0 (the `limp` behaviour persists) counts as limp: the rule follows what the muscles
   * do, not which layers exist. The world-wide `allowSleep: false` still wins. Allocation-free.
   */
  applySleepPolicy(frame: ControlFrame): void {
    let limp = frame.assists.count === 0;
    if (limp) {
      const dr = this.muscles.drives;
      for (let j = 2; j < dr.length; j += 3) if (dr[j - 2]! !== 0) { limp = false; break; }
    }
    const want = limp && this.world.allowSleep ? 1 : 0;
    if (want === this.sleepState) return;
    this.sleepState = want;
    const be = this.world.backend;
    if (!be.setAllowSleep) return;
    for (let i = 0; i < this.bodies.length; i++) be.setAllowSleep(this.bodies[i]!, want === 1);
  }

  /** Last muscle command seen (pose 4/joint, then 6 per joint: poseWeight, tone, toneWeight, toneScale, torqueScale, ζ). */
  private lastCmd: Float32Array | null = null;
  private hasLastCmd = false;

  /**
   * Wake the character when its muscle command changed while its bodies sleep. The physics
   * engine does not wake a sleeping body for a changed motor target or stiffness, so without this
   * a limp body that came to rest (the only case that may sleep, see applySleepPolicy) would
   * ignore tone given back to it, a new pose or an assist. Commands that stay the same let it
   * keep sleeping. Allocation-free after the first call.
   */
  wakeOnCommandChange(frame: ControlFrame): void {
    const J = frame.poseWeight.length;
    let c = this.lastCmd;
    if (c === null || c.length !== 10 * J) { c = this.lastCmd = new Float32Array(10 * J); this.hasLastCmd = false; }
    let changed = !this.hasLastCmd || frame.assists.count > 0;
    if (syncInto(frame.pose, c, 0)) changed = true;
    if (syncInto(frame.poseWeight, c, 4 * J)) changed = true;
    if (syncInto(frame.tone, c, 5 * J)) changed = true;
    if (syncInto(frame.toneWeight, c, 6 * J)) changed = true;
    if (syncInto(frame.toneScale, c, 7 * J)) changed = true;
    if (syncInto(frame.torqueScale, c, 8 * J)) changed = true;
    if (syncInto(frame.dampingRatio, c, 9 * J)) changed = true;
    this.hasLastCmd = true;
    if (!changed) return;
    const be = this.world.backend;
    for (let i = 0; i < this.bodies.length; i++) {
      if (this.pinned[i] === 0 && !be.isActive(this.bodies[i]!)) {
        for (let k = 0; k < this.bodies.length; k++) if (this.pinned[k] === 0) be.wake(this.bodies[k]!);
        return;
      }
    }
  }

  /** Net force / net torque about the COM of the frame's assists, at the part states of this step. Allocation-free. */
  updateAssistStats(frame: ControlFrame): void {
    const st = this.states, rig = this.rig, a = frame.assists;
    const s = this.assistStats;
    s.force = this.muscles.assistForce;
    s.torque = this.muscles.assistTorque;
    if (a.count === 0) {
      s.netForce = 0;
      s.netTorque = 0;
      return;
    }
    let cx = 0, cy = 0, cz = 0;
    for (let k = 0; k < rig.partCount; k++) {
      const m = rig.partMass[k]!, o = k * STATE_STRIDE;
      cx += m * st[o]!; cy += m * st[o + 1]!; cz += m * st[o + 2]!;
    }
    cx /= rig.totalMass; cy /= rig.totalMass; cz /= rig.totalMass;
    let fx = 0, fy = 0, fz = 0, tx = 0, ty = 0, tz = 0;
    for (let i = 0; i < a.count; i++) {
      const part = a.part[i]!;
      if (part < 0 || part >= rig.partCount) continue;
      const vx = a.vector[i * 3]!, vy = a.vector[i * 3 + 1]!, vz = a.vector[i * 3 + 2]!;
      if (a.kind[i] === 1) {
        tx += vx; ty += vy; tz += vz;
        continue;
      }
      let px = a.point[i * 3]!, py: number, pz: number;
      if (Number.isNaN(px)) {
        const o = part * STATE_STRIDE;
        px = st[o]!; py = st[o + 1]!; pz = st[o + 2]!;
      } else {
        py = a.point[i * 3 + 1]!; pz = a.point[i * 3 + 2]!;
      }
      const rx = px - cx, ry = py - cy, rz = pz - cz;
      fx += vx; fy += vy; fz += vz;
      tx += ry * vz - rz * vy; ty += rz * vx - rx * vz; tz += rx * vy - ry * vx;
    }
    s.netForce = hypot3(fx, fy, fz);
    s.netTorque = hypot3(tx, ty, tz);
  }

  readJointTorques(out: Float32Array): boolean {
    this.world.checkAlive();
    const be = this.world.backend;
    if (!be.readJointMotorTorques) return false;
    be.readJointMotorTorques(this.joints, out);
    return true;
  }

  diagnostics(): CharacterDiagnostics {
    this.world.checkAlive();
    const be = this.world.backend;
    const rig = this.rig;
    const J = rig.jointCount;
    be.readStates(this.bodies, this.states);
    let hasNaN = false;
    for (let k = 0; k < this.states.length; k++) {
      if (!Number.isFinite(this.states[k]!)) {
        hasNaN = true;
        break;
      }
    }
    be.readJointRotations(this.joints, this.rot);
    const tgt = this.muscles.targets;
    let maxSep = 0, maxErr = 0, sumErr2 = 0, maxLim = 0;
    for (let j = 0; j < J; j++) {
      maxSep = Math.max(maxSep, be.jointSeparation(this.joints[j]!));
      const q = [this.rot[j * 4]!, this.rot[j * 4 + 1]!, this.rot[j * 4 + 2]!, this.rot[j * 4 + 3]!];
      const f = this.limits[j]!;
      let t = [tgt[j * 4]!, tgt[j * 4 + 1]!, tgt[j * 4 + 2]!, tgt[j * 4 + 3]!];
      if (t[0] === 0 && t[1] === 0 && t[2] === 0 && t[3] === 0) {
        // never driven: compare with the rest pose
        t = qMul(qConj(f.rp0), f.rc0);
      } else if (f.type === 'hinge') {
        // hinges follow only the component about their axis: compare with that projection
        const a = qTwistAngle(jointDelta(f, t), f.axis);
        t = qMul(qMul(qConj(f.rp0), qAxisAngle(f.axis, a)), f.rc0);
      }
      const e = qAngleBetween(q, t) / DEG;
      if (e > maxErr) maxErr = e;
      sumErr2 += e * e;
      const lv = limitViolation(f, q) / DEG;
      if (lv > maxLim) maxLim = lv;
    }
    // penetration: contacts of this character's parts with non-character bodies, last step
    const c = be.contacts;
    let pen = 0;
    for (let i = 0; i < c.count; i++) {
      const a = c.bodyA[i]!, b = c.bodyB[i]!;
      const ca = this.world.charOfBody(a), cb = this.world.charOfBody(b);
      const mine = (ca === this.id && cb < 0) || (cb === this.id && ca < 0);
      if (mine && !(c.separation !== undefined && c.separation[i]! > CONTACT_TOUCH_TOLERANCE)) pen = Math.max(pen, c.data[i * CONTACT_STRIDE + 6]!);
    }
    return {
      maxJointSeparation: maxSep,
      maxPoseErrorDeg: maxErr,
      rmsPoseErrorDeg: Math.sqrt(sumErr2 / Math.max(1, J)),
      maxLimitViolationDeg: maxLim,
      assistForce: this.muscles.assistForce,
      assistTorque: this.muscles.assistTorque,
      assistNetForce: this.assistStats.netForce,
      assistNetTorque: this.assistStats.netTorque,
      maxPenetration: pen,
      hasNaN,
    };
  }
}

class WorldImpl implements World {
  readonly backend: PhysicsBackend;
  readonly deps: WorldDeps;
  readonly quality: QualityResolved;
  readonly allowSleep: boolean;
  readonly muscleOptions: MuscleOptions;
  readonly groundProbeRange: number;
  time = 0;
  stepCount = 0;
  readonly characters: CharacterImpl[] = [];
  readonly timings = { sensors: 0, behaviours: 0, muscles: 0, physics: 0, total: 0, substeps: 0, requestedSubsteps: 0, velocityIterations: 0, requestedVelocityIterations: 0 };
  bodiesVersion = 0;
  private readonly ownsBackend: boolean;
  private readonly rng: Rng;
  private nextCharId = 0;
  private disposed = false;
  private readonly rigCache = new Map<RigDefinition, RigInfo>();
  // body handle -> character id / part (-1 = none); grown on demand
  private bodyChar = new Int32Array(256).fill(-1);
  private bodyPart = new Int32Array(256).fill(-1);
  private readonly charById = new Map<number, CharacterImpl>();
  private readonly others = new Map<BodyId, BodyView>(); // statics and props
  private readonly kinematicProps = new Set<BodyId>();
  private views: BodyView[] = [];
  private viewIds = new Int32Array(0);
  private viewsVersion = -1;
  private readonly partOfCache = new Map<BodyId, { character: Character; part: number }>();

  constructor(backend: PhysicsBackend, ownsBackend: boolean, deps: WorldDeps, options: WorldOptions) {
    this.backend = backend;
    this.ownsBackend = ownsBackend;
    this.deps = deps;
    this.quality = resolveQuality(options.quality ?? deps.quality);
    this.allowSleep = options.allowSleep ?? deps.allowSleep ?? true;
    this.muscleOptions = options.muscles ?? deps.muscles ?? {};
    this.groundProbeRange = options.groundProbeRange ?? deps.groundProbeRange ?? 20;
    this.rng = deps.createRng(options.seed ?? 1);
  }

  checkAlive(): void {
    if (this.disposed) throw new Error('world used after dispose()');
  }

  // quality policy schedule (frames left at each level)
  private impulseLeft = 0;
  private severeLeft = 0;
  private fastLeft = 0;

  noteImpulse(dv: number): void {
    const q = this.quality;
    if (dv > q.impulseDv) this.impulseLeft = Math.max(this.impulseLeft, q.impulseFrames);
    if (dv > q.severeDv) this.severeLeft = Math.max(this.severeLeft, q.severeFrames);
  }

  /** Substeps the policy asks for in the coming step (0 = base). */
  private policySubsteps(fast: boolean): number {
    const q = this.quality;
    if (fast) this.fastLeft = Math.max(this.fastLeft, q.fastFrames);
    let s = 0;
    if (this.severeLeft > 0) {
      s = Math.max(s, q.severeSubsteps);
      this.severeLeft--;
    }
    if (this.impulseLeft > 0) {
      s = Math.max(s, q.impulseSubsteps);
      this.impulseLeft--;
    }
    if (this.fastLeft > 0) {
      s = Math.max(s, q.fastSubsteps);
      this.fastLeft--;
    }
    return s;
  }

  charOfBody(b: number): number {
    return b >= 0 && b < this.bodyChar.length ? this.bodyChar[b]! : -1;
  }

  private mapBody(b: number, ch: number, part: number): void {
    if (b >= this.bodyChar.length) {
      let n = this.bodyChar.length;
      while (n <= b) n *= 2;
      const c = new Int32Array(n).fill(-1);
      const p = new Int32Array(n).fill(-1);
      c.set(this.bodyChar);
      p.set(this.bodyPart);
      this.bodyChar = c;
      this.bodyPart = p;
    }
    this.bodyChar[b] = ch;
    this.bodyPart[b] = part;
  }

  // ---- statics and props ---------------------------------------------------------------
  addStatic(desc: StaticDesc): BodyId {
    this.checkAlive();
    const name = desc.name ?? `static${this.others.size}`;
    const b = this.backend.createBody({
      name, motion: 'static', layer: 'world', shape: desc.shape,
      position: desc.position ?? [0, 0, 0], rotation: desc.rotation ?? [0, 0, 0, 1], friction: desc.friction ?? 0.8,
    });
    this.others.set(b, { body: b, name, role: 'static', character: -1, part: -1, shape: desc.shape, mass: 0 });
    this.bodiesVersion++;
    return b;
  }

  addProp(desc: PropDesc): BodyId {
    this.checkAlive();
    const name = desc.name ?? `prop${this.others.size}`;
    const b = this.backend.createBody({
      name, motion: desc.kinematic ? 'kinematic' : 'dynamic', layer: 'prop', shape: desc.shape,
      position: desc.position ?? [0, 0, 0], rotation: desc.rotation ?? [0, 0, 0, 1], friction: desc.friction ?? 0.8,
      mass: desc.mass, allowSleep: this.allowSleep,
    });
    this.others.set(b, { body: b, name, role: 'prop', character: -1, part: -1, shape: desc.shape, mass: desc.mass });
    if (desc.kinematic) this.kinematicProps.add(b);
    this.bodiesVersion++;
    return b;
  }

  moveProp(body: BodyId, position: Vec3, rotation: Quat): void {
    this.checkAlive();
    const v = this.others.get(body);
    if (!v || v.role !== 'prop') throw new Error(`moveProp: body ${body} is not a prop`);
    if (this.kinematicProps.has(body)) this.backend.moveKinematic(body, position, rotation, FIXED_DT);
    else this.backend.setBodyPose(body, position, rotation);
  }

  removeBody(body: BodyId): void {
    this.checkAlive();
    if (this.charOfBody(body) >= 0) throw new Error(`removeBody: body ${body} belongs to a character; use removeCharacter`);
    if (!this.others.delete(body)) throw new Error(`removeBody: unknown body ${body}`);
    this.kinematicProps.delete(body);
    this.backend.removeBody(body);
    this.bodiesVersion++;
  }

  // ---- characters ----------------------------------------------------------------------
  private rigInfo(def: RigDefinition): RigInfo {
    let r = this.rigCache.get(def);
    if (!r) {
      r = createRigInfo(def);
      this.rigCache.set(def, r);
    }
    return r;
  }

  spawnCharacter(options?: SpawnOptions): Character {
    this.checkAlive();
    const rig = this.rigInfo(options?.definition ?? defaultHumanoid());
    const id = this.nextCharId++;
    const ch = new CharacterImpl(this, id, rig, id, options?.position ?? [0, 0, 0], options?.heading ?? 0, this.rng.fork(id + 1));
    for (let i = 0; i < rig.partCount; i++) this.mapBody(ch.bodies[i]!, id, i);
    this.characters.push(ch);
    this.charById.set(id, ch);
    this.bodiesVersion++;
    return ch;
  }

  removeCharacter(character: Character): void {
    this.checkAlive();
    const ch = this.charById.get(character.id);
    if (!ch || ch !== character) throw new Error('removeCharacter: not a character of this world');
    for (let j = 0; j < ch.joints.length; j++) this.backend.removeJoint(ch.joints[j]!);
    for (let i = 0; i < ch.bodies.length; i++) {
      const b = ch.bodies[i]!;
      this.backend.removeBody(b);
      this.mapBody(b, -1, -1);
      this.partOfCache.delete(b);
    }
    this.characters.splice(this.characters.indexOf(ch), 1);
    this.charById.delete(ch.id);
    this.bodiesVersion++;
  }

  // ---- stepping ------------------------------------------------------------------------
  /** Split the backend's last-step contacts into per-character part contacts. */
  private mapContacts(): void {
    for (const ch of this.characters) ch.contacts.count = 0;
    const c = this.backend.contacts;
    const d = c.data;
    const sep = c.separation;
    for (let i = 0; i < c.count; i++) {
      // speculative points (not touching at the end of the step) are not contacts
      if (sep !== undefined && sep[i]! > CONTACT_TOUCH_TOLERANCE) continue;
      const a = c.bodyA[i]!, b = c.bodyB[i]!;
      const ca = this.charOfBody(a), cb = this.charOfBody(b);
      if (ca >= 0) this.pushContact(this.charById.get(ca)!, this.bodyPart[a]!, ca === cb, d, i, 1, b);
      if (cb >= 0) this.pushContact(this.charById.get(cb)!, this.bodyPart[b]!, ca === cb, d, i, -1, a);
    }
  }

  private readonly pvBody = new Int32Array(1);
  private readonly pvState = new Float32Array(STATE_STRIDE);

  /** Velocity of `body` at world point p into out[o..o+2] (0 for static bodies); allocation-free. */
  pointVelocity(body: number, px: number, py: number, pz: number, out: Float32Array | number[], o: number): void {
    const v = this.others.get(body);
    if (body < 0 || (v !== undefined && v.role === 'static')) {
      out[o] = 0;
      out[o + 1] = 0;
      out[o + 2] = 0;
      return;
    }
    this.pvBody[0] = body;
    this.backend.readStates(this.pvBody, this.pvState);
    const st = this.pvState;
    const rx = px - st[0]!, ry = py - st[1]!, rz = pz - st[2]!;
    const wx = st[10]!, wy = st[11]!, wz = st[12]!;
    out[o] = st[7]! + (wy * rz - wz * ry);
    out[o + 1] = st[8]! + (wz * rx - wx * rz);
    out[o + 2] = st[9]! + (wx * ry - wy * rx);
  }

  private pushContact(ch: CharacterImpl, part: number, self: boolean, d: Float32Array, i: number, sign: number, other: number): void {
    const pc = ch.contacts;
    const n = pc.count;
    if (n >= CONTACTS_PER_CHARACTER) return;
    (pc.part as Int32Array)[n] = part;
    (pc.self as Uint8Array)[n] = self ? 1 : 0;
    const o = n * CONTACT_STRIDE, s = i * CONTACT_STRIDE;
    const out = pc.data as Float32Array;
    out[o] = d[s]!;
    out[o + 1] = d[s + 1]!;
    out[o + 2] = d[s + 2]!;
    out[o + 3] = sign * d[s + 3]!;
    out[o + 4] = sign * d[s + 4]!;
    out[o + 5] = sign * d[s + 5]!;
    out[o + 6] = d[s + 6]!;
    out[o + 7] = d[s + 7]!;
    out[o + 8] = d[s + 8]!;
    const sep = this.backend.contacts.separation;
    (pc.separation as Float32Array)[n] = sep !== undefined ? sep[i]! : -d[s + 6]!;
    const cls = this.backend.contacts.closingSpeed;
    (pc.closingSpeed as Float32Array)[n] = cls !== undefined ? cls[i]! : d[s + 7]!;
    (pc.other as Int32Array)[n] = other;
    this.pointVelocity(other, d[s]!, d[s + 1]!, d[s + 2]!, pc.otherVelocity as Float32Array, 3 * n);
    pc.count = n + 1;
  }

  private readonly laOrigin: [number, number, number] = [0, 0, 0];
  private readonly laDir: [number, number, number] = [0, 0, 0];
  private readonly laHit: QueryHit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 1, 0] };

  /**
   * True when a part of `ch` moves faster than fastPartSpeed and (lookahead on) something
   * lies along its velocity within |v|·dt·lookaheadFrames + lookaheadMargin.
   */
  private impactImminent(ch: CharacterImpl): boolean {
    const q = this.quality;
    const s = ch.states;
    const lim2 = q.fastPartSpeed * q.fastPartSpeed;
    for (let k = 0; k < ch.rig.partCount; k++) {
      const o = k * STATE_STRIDE;
      const vx = s[o + 7]!, vy = s[o + 8]!, vz = s[o + 9]!;
      const v2 = vx * vx + vy * vy + vz * vz;
      if (!(v2 > lim2)) continue;
      if (q.lookaheadFrames <= 0 || v2 > q.flingSpeed * q.flingSpeed) return true;
      const v = Math.sqrt(v2);
      this.laOrigin[0] = s[o]!;
      this.laOrigin[1] = s[o + 1]!;
      this.laOrigin[2] = s[o + 2]!;
      this.laDir[0] = vx / v;
      this.laDir[1] = vy / v;
      this.laDir[2] = vz / v;
      if (this.backend.raycast(this.laOrigin, this.laDir, v * FIXED_DT * q.lookaheadFrames + q.lookaheadMargin, ch.ownGroupFilter, this.laHit)) return true;
    }
    return false;
  }

  step(): void {
    this.checkAlive();
    const t0 = performance.now();
    const be = this.backend;
    const dt = FIXED_DT;
    const q = this.quality;
    let tSens = 0, tBeh = 0, tMus = 0;
    let fast = false;
    let req = 0, reqVel = 0;
    this.mapContacts();
    if (q.enabled) {
      // Impact: a contact point (speculative ones included: about to hit) that was closing faster
      // than impactSpeed at the START of the last step (ContactBuffer.closingSpeed). The post-force
      // approach speed (data slot 7) is not used when closingSpeed exists: a drive torque pressing
      // a planted foot into the ground reads there as a 2+ m/s "approach" every frame.
      const c = be.contacts;
      const cs = c.closingSpeed;
      for (let i = 0; i < c.count; i++) {
        const v = cs !== undefined ? cs[i]! : c.data[i * CONTACT_STRIDE + 7]!;
        if (v > q.impactSpeed && (this.charOfBody(c.bodyA[i]!) >= 0 || this.charOfBody(c.bodyB[i]!) >= 0)) {
          fast = true;
          break;
        }
      }
    }
    for (const ch of this.characters) {
      const a = performance.now();
      be.readStates(ch.bodies, ch.states);
      if (!be.capabilities.contactImpulses) ch.footLoad.update(be, ch.states, ch.contacts, dt);
      if (q.enabled && !fast) fast = this.impactImminent(ch);
      ch.input.time = this.time;
      ch.input.dt = dt;
      ch.sensorSystem.update(ch.input);
      const b = performance.now();
      const frame = ch.behaviours.update(ch.sensorSystem.frame, ch.bworld, this.time, dt);
      ch.control = frame;
      const ms = frame.minSubsteps;
      if (ms !== undefined && ms > req) req = ms; // NaN: no request
      const mv = frame.minVelocityIterations;
      if (mv !== undefined && mv > reqVel) reqVel = mv;
      const c = performance.now();
      ch.muscles.apply(frame, ch.states, ch.contacts, dt);
      ch.applySleepPolicy(frame);
      ch.wakeOnCommandChange(frame);
      ch.updateAssistStats(frame);
      const d = performance.now();
      tSens += b - a;
      tBeh += c - b;
      tMus += d - c;
    }
    // Behaviours' substep request (ControlFrame.minSubsteps, max over characters) raises the
    // base of this one step; the policy's boost applies on top, the larger wins.
    req = req > 1e6 ? 1e6 : Math.ceil(req);
    if (req > 0) {
      if (be.requestSubsteps) be.requestSubsteps(req);
      else be.boostSubsteps(req, 1);
    }
    reqVel = reqVel > 1e6 ? 1e6 : Math.ceil(reqVel);
    if (reqVel > 0 && be.requestVelocityIterations) be.requestVelocityIterations(reqVel);
    if (q.enabled) {
      const s = this.policySubsteps(fast);
      if (s > 0) be.boostSubsteps(s, 1);
    }
    const p0 = performance.now();
    be.step(dt);
    const p1 = performance.now();
    this.time = ++this.stepCount * dt;
    const tm = this.timings;
    tm.substeps = be.lastSubsteps;
    tm.requestedSubsteps = req;
    tm.velocityIterations = be.lastVelocityIterations ?? 0;
    tm.requestedVelocityIterations = reqVel;
    tm.sensors = tSens;
    tm.behaviours = tBeh;
    tm.muscles = tMus;
    tm.physics = p1 - p0;
    tm.total = p1 - t0;
  }

  // ---- views and queries ---------------------------------------------------------------
  private refreshViews(): void {
    if (this.viewsVersion === this.bodiesVersion) return;
    const v: BodyView[] = [];
    for (const ch of this.characters) {
      for (let i = 0; i < ch.rig.partCount; i++) {
        const p = ch.rig.def.parts[i]!;
        v.push({ body: ch.bodies[i]!, name: `c${ch.id}.${p.name}`, role: 'character', character: ch.id, part: i, shape: p.shape, mass: p.mass });
      }
    }
    for (const o of this.others.values()) v.push(o);
    this.views = v;
    this.viewIds = Int32Array.from(v, (x) => x.body);
    this.viewsVersion = this.bodiesVersion;
  }

  get bodyViews(): readonly BodyView[] {
    this.refreshViews();
    return this.views;
  }

  readPoses(out?: Float32Array): Float32Array {
    this.checkAlive();
    this.refreshViews();
    const n = this.viewIds.length * POSE_STRIDE;
    const o = out && out.length >= n ? out : new Float32Array(n);
    this.backend.readPoses(this.viewIds, o);
    return o;
  }

  raycast(origin: Vec3, direction: Vec3, maxDistance: number, out: QueryHit, filter?: QueryFilter): boolean {
    this.checkAlive();
    return this.backend.raycast(origin, direction, maxDistance, filter ?? null, out);
  }

  partOf(body: BodyId): { character: Character; part: number } | null {
    const c = this.charOfBody(body);
    if (c < 0) return null;
    let r = this.partOfCache.get(body);
    if (!r || r.character !== this.charById.get(c)) {
      r = { character: this.charById.get(c)!, part: this.bodyPart[body]! };
      this.partOfCache.set(body, r);
    }
    return r;
  }

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    if (this.ownsBackend) this.backend.dispose();
    this.characters.length = 0;
    this.charById.clear();
    this.others.clear();
  }
}

/** Build a CreateWorld from the sensor / behaviour / RNG implementations to use. */
export function createWorldWith(deps: WorldDeps): CreateWorld {
  return async (options: WorldOptions = {}): Promise<World> => {
    let backend = options.backend;
    const owns = !backend;
    if (!backend) backend = await (deps.createBackend ?? createJoltBackend)({ ...deps.backendOptions, substeps: options.substeps ?? 2 });
    else if (options.substeps !== undefined) backend.setSubsteps(options.substeps);
    return new WorldImpl(backend, owns, deps, options);
  };
}
