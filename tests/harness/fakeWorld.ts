/**
 * FakeWorld: a deterministic stand-in for the real World with trivial kinematics.
 *
 *  - A 7-part "character" pivots about its feet by a single angle `theta` (about X).
 *    Standing: a stiff spring holds it upright. Fallen or limp (blended tone ~ 0):
 *    it topples like an inverted pendulum, bounces on the ground and settles lying
 *    prone (theta -> +pi/2) or supine (theta -> -pi/2).
 *    A push on a standing character kicks the angular velocity; a big one makes it fall.
 *  - Props fall under gravity, bounce (restitution 0.4) and settle. Statics stay put.
 *  - Sensors, diagnostics and timings are filled with simple derived values.
 *  - The behaviour stack really runs behaviour defs (so `goLimp` works) and blends tone.
 */
import { FIXED_DT, GRAVITY, POSE_STRIDE } from '../../src/core/types.js';
import type { Quat, Rng, ShapeDesc, Vec3 } from '../../src/core/types.js';
import type { BodyId, PhysicsBackend, QueryHit } from '../../src/backend/types.js';
import type {
  Behaviour,
  BehaviourContext,
  BehaviourDef,
  BehaviourEvent,
  BehaviourStack,
  BehaviourStatus,
  ControlFrame,
  LayerHandle,
  LayerOptions,
} from '../../src/behaviours/types.js';
import type { RigInfo } from '../../src/rig/types.js';
import { HUMANOID, createRigInfo } from '../../src/rig/index.js';
import type { FootSensor, Posture, SensorFrame } from '../../src/sensors/types.js';
import type { BodyView, Character, CharacterDiagnostics, PropDesc, SpawnOptions, StaticDesc, World, WorldOptions } from '../../src/world/types.js';

export interface FakeWorldOptions extends WorldOptions {
  /** Throw from `step()` when `stepCount` reaches this value (for error-capture tests). */
  readonly throwAtStep?: number;
  /** Throw from `dispose()`. */
  readonly throwOnDispose?: boolean;
  /** Reported max joint separation (m). Default ~0.002. */
  readonly jointSeparation?: number;
}

// ---- tiny helpers ----------------------------------------------------------------

function makeRng(seed: number): Rng {
  let s = (seed >>> 0) || 1;
  const next = (): number => {
    s = (s + 0x6d2b79f5) >>> 0;
    let t = s;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  const rng: Rng = {
    next,
    range: (a, b) => a + (b - a) * next(),
    gauss: () => {
      const u = Math.max(next(), 1e-12);
      return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * next());
    },
    fork: (salt) => makeRng(Math.imul(s ^ salt, 0x9e3779b1) >>> 0),
  };
  return rng;
}

const f64 = (n: number): Float64Array => new Float64Array(n);

/** Only the fields the harness reads are filled; the contract grows additively, so cast. */
function makeFoot(): FootSensor {
  return {
    position: f64(3),
    velocity: f64(3),
    contact: true,
    contactCount: 4,
    groundNormal: Float64Array.of(0, 1, 0),
    groundHeight: 0,
    clearance: 0,
    slipSpeed: 0,
    tilt: 0,
    load: 0.5,
  } as unknown as FootSensor;
}

function makeSensors(parts: number): SensorFrame {
  return {
    time: 0,
    dt: FIXED_DT,
    com: f64(3),
    comVel: f64(3),
    comAcc: f64(3),
    angularMomentum: f64(3),
    kineticEnergy: 0,
    maxPartSpeed: 0,
    pelvisForward: Float64Array.of(0, 0, 1),
    pelvisUp: Float64Array.of(0, 1, 0),
    pelvisLeft: Float64Array.of(1, 0, 0),
    chestForward: Float64Array.of(0, 0, 1),
    chestUp: Float64Array.of(0, 1, 0),
    chestLeft: Float64Array.of(1, 0, 0),
    facing: Float64Array.of(0, 0, 1),
    heading: 0,
    uprightness: 1,
    tilt: 0,
    tiltDirection: Float64Array.of(0, 0, 1),
    trunkAngVel: f64(3),
    groundHeight: 0,
    comHeight: 1,
    groundNormal: Float64Array.of(0, 1, 0),
    footL: makeFoot(),
    footR: makeFoot(),
    supportPolygon: f64(16),
    supportCount: 4,
    supportCenter: f64(3),
    omega0: 3,
    capturePoint: f64(3),
    stabilityMargin: 0.08,
    comMargin: 0.08,
    fallDirection: Float64Array.of(0, 0, 1),
    partContact: new Uint8Array(parts),
    partImpactSpeed: new Float32Array(parts),
    partContactNormal: new Float32Array(parts * 3),
    nonFootContact: false,
    airborne: false,
    airTime: 0,
    impactSpeed: 0,
    timeToImpact: Float64Array.of(Infinity, Infinity, Infinity),
    impactPoint: f64(3),
    posture: 'upright',
    postureTime: 0,
    restTime: 0,
    states: new Float32Array(parts * 13),
  } as unknown as SensorFrame;
}

// ---- rig -------------------------------------------------------------------------------

interface FakePart {
  readonly name: string;
  readonly rest: Vec3;
  readonly shape: ShapeDesc;
  readonly mass: number;
}
/** The fake uses the real humanoid rig (part names, hierarchy, joints, masses) so behaviours that need hips/knees/ankles run unmodified. */
const PARTS: readonly FakePart[] = HUMANOID.parts.map((p) => ({ name: p.name, rest: p.position, shape: p.shape, mass: p.mass }));
const TOTAL_MASS = PARTS.reduce((s, p) => s + p.mass, 0);
const P = PARTS.length;
const J = P - 1;
const RIG: RigInfo = createRigInfo(HUMANOID);

function makeRig(): RigInfo {
  return RIG;
}

// ---- behaviour stack -------------------------------------------------------------------

function makeFrame(): ControlFrame {
  const pose = new Float32Array(J * 4);
  for (let j = 0; j < J; j++) pose[j * 4 + 3] = 1;
  return {
    pose,
    poseWeight: new Float32Array(J),
    tone: new Float32Array(J).fill(1),
    toneWeight: new Float32Array(J),
    toneScale: new Float32Array(J).fill(1),
    torqueScale: new Float32Array(J).fill(1),
    dampingRatio: new Float32Array(J).fill(1),
    assists: {
      count: 0,
      part: new Int32Array(0),
      kind: new Uint8Array(0),
      vector: new Float32Array(0),
      point: new Float32Array(0),
      addForce() {},
      addTorque() {},
      clear() {},
    },
  };
}

function clearFrame(f: ControlFrame): void {
  f.poseWeight.fill(0);
  f.toneWeight.fill(0);
  f.tone.fill(1);
  f.toneScale.fill(1);
  f.torqueScale.fill(1);
  f.dampingRatio.fill(1);
}

class FakeLayer implements LayerHandle {
  status: LayerHandle['status'] = 'running';
  weight: number;
  readonly out = makeFrame();
  readonly startTime: number;
  constructor(readonly id: number, readonly def: BehaviourDef<object>, readonly impl: Behaviour, readonly behaviour: string, startTime: number, weight: number) {
    this.startTime = startTime;
    this.weight = weight;
  }
  setWeight(w: number): void {
    this.weight = w;
  }
  stop(): void {
    this.status = 'stopped';
  }
}

class FakeStack implements BehaviourStack {
  readonly layerList: FakeLayer[] = [];
  readonly events: BehaviourEvent[] = [];
  private nextId = 1;
  private readonly frame = makeFrame();
  private readonly below = makeFrame();
  constructor(private readonly rig: RigInfo, private readonly rng: Rng) {}
  get layers(): readonly LayerHandle[] {
    return this.layerList;
  }
  get blended(): ControlFrame {
    return this.frame;
  }
  start<P extends object>(def: BehaviourDef<P>, _params?: Partial<P>, options?: LayerOptions): LayerHandle {
    const b = def.create({ ...(Object.fromEntries(Object.entries(def.params).map(([k, v]) => [k, (v as { default: unknown }).default])) as P), ..._params }, this.rig);
    const layer = new FakeLayer(this.nextId++, def as unknown as BehaviourDef<object>, b, def.id, -1, options?.weight ?? 1);
    this.layerList.push(layer);
    return layer;
  }
  stop(id: string): void {
    for (const l of this.layerList) if (l.behaviour === id) l.status = 'stopped';
  }
  stopAll(): void {
    for (const l of this.layerList) l.status = 'stopped';
  }
  isRunning(id: string): boolean {
    return this.layerList.some((l) => l.behaviour === id && l.status === 'running');
  }
  update(sensors: SensorFrame, _world: unknown, time: number, dt: number): ControlFrame {
    this.events.length = 0;
    clearFrame(this.frame);
    for (let k = this.layerList.length - 1; k >= 0; k--) if (this.layerList[k]!.status === 'stopped') this.layerList.splice(k, 1);
    for (const layer of this.layerList) {
      clearFrame(layer.out);
      const ctx: BehaviourContext = {
        rig: this.rig,
        sensors,
        world: { raycast: () => false, sphereCast: () => false },
        rng: this.rng,
        time,
        dt,
        elapsed: 0,
        below: this.below,
        out: layer.out,
        emit: (type, data) => {
          this.events.push(data === undefined ? { type, behaviour: layer.behaviour, time } : { type, behaviour: layer.behaviour, time, data });
        },
      };
      const status: BehaviourStatus = layer.impl.update(ctx);
      if (status !== 'running') layer.status = 'stopped';
      for (let j = 0; j < J; j++) {
        const w = layer.weight * layer.out.toneWeight[j]!;
        this.frame.tone[j] = this.frame.tone[j]! + (layer.out.tone[j]! - this.frame.tone[j]!) * w;
        this.frame.toneWeight[j] = Math.max(this.frame.toneWeight[j]!, w);
      }
    }
    return this.frame;
  }
  reset(): void {
    this.layerList.length = 0;
    this.events.length = 0;
  }
}

// ---- character -------------------------------------------------------------------------

const PUSH_DIVISOR = 40; // N·s of impulse per rad/s of angular velocity kick
const FALL_ANGLE = 0.45;

class FakeCharacter implements Character {
  readonly rig = makeRig();
  readonly bodies: Int32Array;
  readonly joints = new Int32Array(J);
  readonly sensors = makeSensors(P);
  readonly behaviours: FakeStack;
  diagnosticsCalls = 0;

  // state
  x = 0;
  z = 0;
  vx = 0;
  vz = 0;
  heading = 0;
  theta = 0;
  omega = 0;
  fallen = false;
  private readonly prev = new Float64Array(P * 3);
  private readonly cur = new Float64Array(P * 3);
  private hasPrev = false;
  private postureSince = 0;
  private restSince = 0;
  private lastPosture: Posture = 'upright';
  private readonly prevCom = new Float64Array(3);

  constructor(readonly id: number, bodyIds: number[], private readonly rng: Rng, private readonly world: FakeWorld, private readonly jointSep: number) {
    this.bodies = Int32Array.from(bodyIds);
    this.behaviours = new FakeStack(this.rig, rng.fork(id));
  }
  get control(): ControlFrame {
    return this.behaviours.blended;
  }
  private isLimp(): boolean {
    const t = this.behaviours.blended.tone;
    let s = 0;
    for (let j = 0; j < J; j++) s += t[j]!;
    return s / J < 0.3;
  }
  private partIndexOf(part: number | string): number {
    const i = typeof part === 'number' ? part : this.rig.partIndex(part);
    if (i < 0 || i >= P) throw new Error(`FakeWorld: unknown part ${String(part)}`);
    return i;
  }
  applyImpulse(part: number | string, impulse: Vec3): void {
    this.partIndexOf(part);
    this.omega += impulse[2] / PUSH_DIVISOR;
    this.vx += impulse[0] / TOTAL_MASS;
    this.vz += (impulse[2] * 0.2) / TOTAL_MASS;
  }
  setPinned(part: number | string): void {
    this.partIndexOf(part);
  }
  reset(position: Vec3 = [0, 0, 0], heading = 0): void {
    this.x = position[0];
    this.z = position[2];
    this.heading = heading;
    this.theta = 0;
    this.omega = 0;
    this.vx = 0;
    this.vz = 0;
    this.fallen = false;
    this.hasPrev = false;
    this.behaviours.reset();
  }
  diagnostics(): CharacterDiagnostics {
    this.diagnosticsCalls++;
    return {
      maxJointSeparation: this.jointSep + 0.0005 * Math.abs(this.omega),
      maxPoseErrorDeg: Math.abs(this.theta) * 20,
      rmsPoseErrorDeg: Math.abs(this.theta) * 10,
      maxLimitViolationDeg: 0.2 + Math.abs(this.omega) * 0.1,
      assistForce: 0,
      assistTorque: 0,
      maxPenetration: 0.001,
      hasNaN: false,
    };
  }

  /** Fill `out` (POSE_STRIDE floats per part) and the position scratch. */
  writePoses(out: Float32Array, offset: number): void {
    const th = this.theta;
    const c = Math.cos(th);
    const s = Math.sin(th);
    const ch = Math.cos(this.heading);
    const sh = Math.sin(this.heading);
    // q = qy(heading) * qx(theta)
    const hx = Math.sin(th / 2);
    const hw = Math.cos(th / 2);
    const yw = Math.cos(this.heading / 2);
    const yy = Math.sin(this.heading / 2);
    const qx = yw * hx;
    const qy = yy * hw;
    const qz = -yy * hx;
    const qw = yw * hw;
    const lift = 0.07 * Math.abs(s);
    for (let p = 0; p < P; p++) {
      const r = PARTS[p]!.rest;
      const ry = r[1] * c - r[2] * s;
      const rz = r[1] * s + r[2] * c;
      const px = r[0];
      const wx = px * ch + rz * sh;
      const wz = -px * sh + rz * ch;
      const o = offset + p * POSE_STRIDE;
      const X = this.x + wx;
      const Y = ry + lift;
      const Z = this.z + wz;
      out[o] = X;
      out[o + 1] = Y;
      out[o + 2] = Z;
      out[o + 3] = qx;
      out[o + 4] = qy;
      out[o + 5] = qz;
      out[o + 6] = qw;
      this.cur[p * 3] = X;
      this.cur[p * 3 + 1] = Y;
      this.cur[p * 3 + 2] = Z;
    }
  }

  step(time: number, dt: number, scratch: Float32Array): void {
    const limp = this.isLimp();
    if (!limp && !this.fallen && Math.abs(this.theta) > FALL_ANGLE) this.fallen = true;
    const falling = limp || this.fallen;
    const dir = this.theta !== 0 ? Math.sign(this.theta) : this.omega !== 0 ? Math.sign(this.omega) : this.rng.next() < 0.5 ? -1 : 1;
    const sub = 4;
    const h = dt / sub;
    for (let k = 0; k < sub; k++) {
      let alpha: number;
      if (falling) alpha = dir * 10 * (Math.sin(Math.abs(this.theta)) + 0.02) - 0.8 * this.omega;
      else alpha = -80 * this.theta - 14 * this.omega;
      this.omega += alpha * h;
      this.theta += this.omega * h;
      const lim = Math.PI / 2;
      if (falling && Math.abs(this.theta) >= lim) {
        this.theta = Math.sign(this.theta) * lim;
        // Bounce: reverse and damp the angular velocity component into the ground.
        this.omega = Math.sign(this.theta) * this.omega > 0 ? -0.35 * this.omega : this.omega;
        if (Math.abs(this.omega) < 0.15) this.omega = 0;
      }
    }
    // Horizontal sliding friction.
    const damp = Math.exp(-3 * dt);
    this.x += this.vx * dt;
    this.z += this.vz * dt;
    this.vx *= damp;
    this.vz *= damp;

    this.writePoses(scratch, 0);
    this.updateSensors(time, dt);
  }

  private updateSensors(time: number, dt: number): void {
    const s = this.sensors;
    const at = Math.abs(this.theta);
    // COM
    let cx = 0, cy = 0, cz = 0;
    for (let p = 0; p < P; p++) {
      const m = PARTS[p]!.mass / TOTAL_MASS;
      cx += this.cur[p * 3]! * m;
      cy += this.cur[p * 3 + 1]! * m;
      cz += this.cur[p * 3 + 2]! * m;
    }
    s.time = time;
    s.dt = dt;
    s.com[0] = cx; s.com[1] = cy; s.com[2] = cz;
    if (this.hasPrev) {
      for (let a = 0; a < 3; a++) s.comVel[a] = (s.com[a]! - this.prevCom[a]!) / dt;
    } else {
      s.comVel.fill(0);
    }
    this.prevCom.set(s.com);
    let maxSpeed = 0;
    if (this.hasPrev) {
      for (let p = 0; p < P; p++) {
        const sp = Math.hypot(this.cur[p * 3]! - this.prev[p * 3]!, this.cur[p * 3 + 1]! - this.prev[p * 3 + 1]!, this.cur[p * 3 + 2]! - this.prev[p * 3 + 2]!) / dt;
        if (sp > maxSpeed) maxSpeed = sp;
      }
    }
    this.prev.set(this.cur);
    this.hasPrev = true;
    s.maxPartSpeed = maxSpeed;
    s.comHeight = cy;
    s.uprightness = Math.cos(this.theta);
    s.tilt = at;
    s.kineticEnergy = 0.5 * TOTAL_MASS * (s.comVel[0]! ** 2 + s.comVel[1]! ** 2 + s.comVel[2]! ** 2);
    s.stabilityMargin = 0.08 - 0.25 * at - 0.02 * Math.hypot(s.comVel[0]!, s.comVel[2]!);
    s.comMargin = s.stabilityMargin;
    const standing = at < 0.3;
    for (const f of [s.footL, s.footR]) {
      f.contact = at < 0.5;
      f.slipSpeed = Math.hypot(this.vx, this.vz);
      f.clearance = at * 0.3;
    }
    s.supportCount = standing ? 4 : 0;
    s.nonFootContact = at > 0.8;
    let posture: Posture = 'other';
    if (at < 0.35) posture = 'upright';
    else if (this.theta > 1.2) posture = 'prone';
    else if (this.theta < -1.2) posture = 'supine';
    if (posture !== this.lastPosture) {
      this.lastPosture = posture;
      this.postureSince = time;
    }
    s.posture = posture;
    s.postureTime = time - this.postureSince;
    if (maxSpeed < 0.05) this.restSince = this.restSince === 0 ? time : this.restSince;
    else this.restSince = 0;
    s.restTime = this.restSince === 0 ? 0 : time - this.restSince;
    s.heading = this.heading;
  }
}

// ---- world ----------------------------------------------------------------------------

interface FakeBody {
  view: BodyView;
  pos: [number, number, number];
  rot: [number, number, number, number];
  vy: number;
  radius: number;
  dynamic: boolean;
}

export class FakeWorld implements World {
  readonly backend = {} as PhysicsBackend;
  time = 0;
  stepCount = 0;
  readonly timings = { sensors: 0.01, behaviours: 0.01, muscles: 0.01, physics: 0.02, total: 0.05 };
  bodiesVersion = 0;
  disposed = false;
  disposeCount = 0;
  private readonly chars: FakeCharacter[] = [];
  private readonly others: FakeBody[] = [];
  private views: BodyView[] = [];
  private nextBody = 0;
  private readonly rng: Rng;
  private readonly scratch = new Float32Array(P * POSE_STRIDE);

  constructor(readonly options: FakeWorldOptions = {}) {
    this.rng = makeRng(options.seed ?? 1);
  }

  get characters(): readonly Character[] {
    return this.chars;
  }
  get bodyViews(): readonly BodyView[] {
    return this.views;
  }
  /** Direct access for tests. */
  get fakeCharacters(): readonly FakeCharacter[] {
    return this.chars;
  }

  private rebuildViews(): void {
    this.views = [...this.chars.flatMap((c) => c.bodies.length ? PARTS.map((p, i) => this.partView(c, p, i)) : []), ...this.others.map((b) => b.view)];
    this.bodiesVersion++;
  }
  private partView(c: FakeCharacter, p: FakePart, i: number): BodyView {
    return { body: c.bodies[i]!, name: `c${c.id}.${p.name}`, role: 'character', character: c.id, part: i, shape: p.shape, mass: p.mass };
  }

  private addOther(name: string, role: 'static' | 'prop', shape: ShapeDesc, mass: number, position: Vec3, rotation: Quat, dynamic: boolean): BodyId {
    const id = this.nextBody++;
    const radius = shape.kind === 'sphere' ? shape.radius : shape.kind === 'box' ? shape.halfExtents[1] : shape.kind === 'capsule' ? shape.radius + shape.halfHeight : 0.1;
    this.others.push({ view: { body: id, name, role, character: -1, part: -1, shape, mass }, pos: [...position], rot: [...rotation], vy: 0, radius, dynamic });
    this.rebuildViews();
    return id;
  }
  addStatic(desc: StaticDesc): BodyId {
    return this.addOther(desc.name ?? 'static', 'static', desc.shape, 0, desc.position ?? [0, 0, 0], desc.rotation ?? [0, 0, 0, 1], false);
  }
  addProp(desc: PropDesc): BodyId {
    return this.addOther(desc.name ?? 'prop', 'prop', desc.shape, desc.mass, desc.position ?? [0, 1, 0], desc.rotation ?? [0, 0, 0, 1], !desc.kinematic);
  }
  moveProp(body: BodyId, position: Vec3, rotation: Quat): void {
    const b = this.others.find((o) => o.view.body === body);
    if (!b) throw new Error(`FakeWorld: unknown body ${body}`);
    b.pos = [...position];
    b.rot = [...rotation];
  }
  removeBody(body: BodyId): void {
    const i = this.others.findIndex((o) => o.view.body === body);
    if (i >= 0) this.others.splice(i, 1);
    this.rebuildViews();
  }
  spawnCharacter(options: SpawnOptions = {}): Character {
    const id = this.chars.length;
    const ids = PARTS.map(() => this.nextBody++);
    const c = new FakeCharacter(id, ids, this.rng.fork(id + 1), this, this.options.jointSeparation ?? 0.002);
    const pos = options.position ?? [0, 0, 0];
    c.reset(pos, options.heading ?? 0);
    c.omega = (this.rng.next() - 0.5) * 0.02; // seed-dependent tiny perturbation
    c.writePoses(this.scratch, 0);
    this.chars.push(c);
    this.rebuildViews();
    return c;
  }
  removeCharacter(character: Character): void {
    const i = this.chars.indexOf(character as FakeCharacter);
    if (i >= 0) this.chars.splice(i, 1);
    this.rebuildViews();
  }

  step(): void {
    if (this.disposed) throw new Error('FakeWorld: step() after dispose()');
    if (this.options.throwAtStep !== undefined && this.stepCount === this.options.throwAtStep) throw new Error(`FakeWorld: injected failure at step ${this.stepCount}`);
    const dt = FIXED_DT;
    for (const c of this.chars) {
      c.behaviours.update(c.sensors, undefined, this.time, dt);
      c.step(this.time + dt, dt, this.scratch);
    }
    for (const b of this.others) {
      if (!b.dynamic) continue;
      b.vy -= GRAVITY * dt;
      b.pos[1] += b.vy * dt;
      if (b.pos[1] < b.radius) {
        b.pos[1] = b.radius;
        b.vy = Math.abs(b.vy) > 0.3 ? -0.4 * b.vy : 0;
      }
    }
    this.time += dt;
    this.stepCount++;
  }

  readPoses(out?: Float32Array): Float32Array {
    const n = this.views.length;
    const dst = out ?? new Float32Array(n * POSE_STRIDE);
    let o = 0;
    for (const c of this.chars) {
      c.writePoses(dst, o);
      o += P * POSE_STRIDE;
    }
    for (const b of this.others) {
      dst[o] = b.pos[0]; dst[o + 1] = b.pos[1]; dst[o + 2] = b.pos[2];
      dst[o + 3] = b.rot[0]; dst[o + 4] = b.rot[1]; dst[o + 5] = b.rot[2]; dst[o + 6] = b.rot[3];
      o += POSE_STRIDE;
    }
    return dst;
  }

  raycast(_o: Vec3, _d: Vec3, _m: number, _out: QueryHit): boolean {
    return false;
  }
  partOf(body: BodyId): { character: Character; part: number } | null {
    for (const c of this.chars) {
      const p = c.bodies.indexOf(body);
      if (p >= 0) return { character: c, part: p };
    }
    return null;
  }

  dispose(): void {
    this.disposeCount++;
    this.disposed = true;
    if (this.options.throwOnDispose) throw new Error('FakeWorld: injected dispose failure');
  }
}

/** `CreateWorld`-compatible factory. */
export async function createFakeWorld(options: FakeWorldOptions = {}): Promise<FakeWorld> {
  return new FakeWorld(options);
}
