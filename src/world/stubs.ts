/**
 * Minimal stand-ins for the sensor system, behaviour stack and RNG so the world can
 * be built and tested before the real modules are wired in. NOT for production.
 *
 *  - Sensor stub: fills `time`, `dt`, `states`, `com`, `comVel`, `maxPartSpeed`; every
 *    other field keeps a neutral default (zeros, NaN ground heights, Infinity times).
 *  - Behaviour stub: `update` returns `frame` (rest pose, tone 1 by default), which tests
 *    may modify directly; assists in it are applied every step until cleared. `start`
 *    throws "not available in stub".
 *  - RNG stub: mulberry32.
 */
import type { Rng } from '../core/types.js';
import { STATE_STRIDE } from '../core/types.js';
import type { BehaviourStack, ControlFrame, CreateBehaviourStack, LayerHandle } from '../behaviours/types.js';
import type { RigInfo } from '../rig/types.js';
import type { CreateSensorSystem, FootSensor, SensorFrame, SensorInput, SensorSystem } from '../sensors/types.js';
import { createControlFrame, resetControlFrame } from '../muscles/controlFrame.js';

function neutralFoot(): FootSensor {
  return {
    position: new Float64Array(3),
    velocity: new Float64Array(3),
    contact: false,
    contactCount: 0,
    groundNormal: Float64Array.of(0, 1, 0),
    groundHeight: NaN,
    clearance: NaN,
    slipSpeed: 0,
    tilt: 0,
    load: 0.5,
  };
}

export function createNeutralSensorFrame(rig: RigInfo): SensorFrame {
  const P = rig.partCount;
  return {
    time: 0,
    dt: 0,
    com: new Float64Array(3),
    comVel: new Float64Array(3),
    comAcc: new Float64Array(3),
    angularMomentum: new Float64Array(3),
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
    tiltDirection: new Float64Array(3),
    trunkAngVel: new Float64Array(3),
    groundHeight: NaN,
    comHeight: NaN,
    groundNormal: Float64Array.of(0, 1, 0),
    footL: neutralFoot(),
    footR: neutralFoot(),
    supportPolygon: new Float64Array(32),
    supportCount: 0,
    supportCenter: new Float64Array(3),
    omega0: 0,
    capturePoint: new Float64Array(3),
    stabilityMargin: -Infinity,
    comMargin: -Infinity,
    fallDirection: new Float64Array(3),
    partContact: new Uint8Array(P),
    partImpactSpeed: new Float32Array(P),
    partContactNormal: new Float32Array(P * 3),
    nonFootContact: false,
    airborne: false,
    airTime: 0,
    impactSpeed: 0,
    timeToImpact: Float64Array.of(Infinity, Infinity, Infinity),
    impactPoint: new Float64Array(3),
    posture: 'other',
    postureTime: 0,
    restTime: 0,
    states: new Float32Array(P * STATE_STRIDE),
  };
}

export const createStubSensorSystem: CreateSensorSystem = (rig: RigInfo): SensorSystem => {
  const frame = createNeutralSensorFrame(rig);
  const P = rig.partCount;
  const mass = rig.partMass;
  const total = rig.totalMass;
  return {
    frame,
    update(input: SensorInput): void {
      frame.time = input.time;
      frame.dt = input.dt;
      frame.states.set(input.states.subarray(0, P * STATE_STRIDE));
      let cx = 0, cy = 0, cz = 0, vx = 0, vy = 0, vz = 0, vmax = 0;
      for (let i = 0; i < P; i++) {
        const k = i * STATE_STRIDE;
        const m = mass[i]!;
        const s = input.states;
        cx += m * s[k]!; cy += m * s[k + 1]!; cz += m * s[k + 2]!;
        vx += m * s[k + 7]!; vy += m * s[k + 8]!; vz += m * s[k + 9]!;
        const sp = Math.hypot(s[k + 7]!, s[k + 8]!, s[k + 9]!);
        if (sp > vmax) vmax = sp;
      }
      frame.com[0] = cx / total; frame.com[1] = cy / total; frame.com[2] = cz / total;
      frame.comVel[0] = vx / total; frame.comVel[1] = vy / total; frame.comVel[2] = vz / total;
      frame.maxPartSpeed = vmax;
    },
    reset(): void {
      frame.maxPartSpeed = 0;
      frame.com.fill(0);
      frame.comVel.fill(0);
    },
  };
};

export interface StubBehaviourStack extends BehaviourStack {
  /** The frame `update` returns; modify it directly. */
  readonly frame: ControlFrame;
  /** Number of `update` calls since creation / reset. */
  readonly updates: number;
}

export const createStubBehaviourStack: CreateBehaviourStack = (rig: RigInfo, _rng: Rng): StubBehaviourStack => {
  const frame = createControlFrame(rig.jointCount);
  const stack = {
    frame,
    updates: 0,
    layers: [] as readonly LayerHandle[],
    events: [],
    start(): LayerHandle {
      throw new Error('not available in stub');
    },
    stop(): void {},
    stopAll(): void {},
    isRunning(): boolean {
      return false;
    },
    update(): ControlFrame {
      stack.updates++;
      return frame;
    },
    reset(): void {
      stack.updates = 0;
      resetControlFrame(frame);
      frame.minSubsteps = 0;
      frame.minVelocityIterations = 0;
    },
  };
  return stack;
};

/** Small seeded RNG (mulberry32) with deterministic forks. */
export function createStubRng(seed: number): Rng {
  let s = seed >>> 0;
  let spare: number | null = null;
  const next = (): number => {
    s = (s + 0x6d2b79f5) >>> 0;
    let t = s;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  const rng: Rng = {
    next,
    range: (min: number, max: number): number => min + (max - min) * next(),
    gauss(): number {
      if (spare !== null) {
        const v = spare;
        spare = null;
        return v;
      }
      let u = 0;
      while (u <= 1e-12) u = next();
      const v = next();
      const r = Math.sqrt(-2 * Math.log(u));
      spare = r * Math.sin(2 * Math.PI * v);
      return r * Math.cos(2 * Math.PI * v);
    },
    fork: (salt: number): Rng => createStubRng((Math.imul(s ^ 0x9e3779b9, 0x85ebca6b) + Math.imul(salt | 0, 0xc2b2ae35)) >>> 0),
  };
  return rng;
}
