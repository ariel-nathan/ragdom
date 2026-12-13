/**
 * Public runtime API: World and Character. FROZEN CONTRACT — owned by the
 * coordinator. Do not edit; propose changes in your report instead.
 *
 * Per fixed step, `World.step()` does, for every character:
 *   1. read part states + contacts from the backend  → sensors.update
 *   2. behaviours.update(sensors)                     → blended ControlFrame
 *   3. muscles: ControlFrame → joint targets/drives; assist forces applied
 * then steps the backend once.
 */
import type { Quat, ShapeDesc, Vec3 } from '../core/types.js';
import type { BodyId, PhysicsBackend, QueryFilter, QueryHit } from '../backend/types.js';
import type { BehaviourStack, ControlFrame } from '../behaviours/types.js';
import type { RigDefinition, RigInfo } from '../rig/types.js';
import type { SensorFrame } from '../sensors/types.js';
import type { MuscleOptions } from '../muscles/types.js';

export interface WorldOptions {
  /** Seed for all randomness. Same seed + same inputs = same simulation. Default 1. */
  readonly seed?: number;
  /** Base physics substeps per step. Default 2. */
  readonly substeps?: number;
  /** Physics backend to use. Default: Jolt. */
  readonly backend?: PhysicsBackend;
  /** Let character parts and props sleep when at rest. Default true. */
  readonly allowSleep?: boolean;
  /** Automatic substep boost around impacts (see QualityPolicyOptions). Default: enabled, default thresholds. */
  readonly quality?: QualityPolicyOptions;
  /** Muscle-system options (passive friction, motor-off tone). */
  readonly muscles?: MuscleOptions;
  /** Range (m) of the sensors' downward ground probe below its start point. Default 20. */
  readonly groundProbeRange?: number;
}

/** Thresholds of the automatic substep boost. */
export interface QualityPolicyOptions {
  /** false disables the policy entirely (plain base substeps). Default true. */
  readonly enabled?: boolean;
  /** (a) Δv (m/s) of a Character.applyImpulse that triggers a boost. Default 8. */
  readonly impulseDv?: number;
  readonly impulseSubsteps?: number; // default 8
  readonly impulseFrames?: number; // default 20
  /** (a') Δv (m/s) above which the first `severeFrames` steps use `severeSubsteps`. Default 30. */
  readonly severeDv?: number;
  readonly severeSubsteps?: number; // default 16
  readonly severeFrames?: number; // default 6
  /** (b) Part speed (m/s) above which an impact is looked for. Default 3.5. */
  readonly fastPartSpeed?: number;
  /**
   * (b) A fast part triggers the boost only if a raycast along its velocity hits
   * something within |v|·dt·lookaheadFrames + lookaheadMargin (m). 0 = any fast part
   * triggers. Defaults 3 and 0.3.
   */
  readonly lookaheadFrames?: number;
  readonly lookaheadMargin?: number;
  /** (b) Part speed (m/s) that triggers the boost without looking ahead (limbs flung against their limits). Default 6. */
  readonly flingSpeed?: number;
  /** (b) Contact approach speed (m/s) in the last step above which the next step is boosted. Default 2. */
  readonly impactSpeed?: number;
  readonly fastSubsteps?: number; // default 4
  readonly fastFrames?: number; // default 3
}


export interface StaticDesc {
  readonly name?: string;
  readonly shape: ShapeDesc;
  readonly position?: Vec3;
  readonly rotation?: Quat;
  readonly friction?: number;
}

export interface PropDesc extends StaticDesc {
  readonly mass: number;
  /** Kinematic props are moved with `World.moveProp` (platforms, doors, vehicles). */
  readonly kinematic?: boolean;
}

/** Description of a body for viewers and recorders. */
export interface BodyView {
  readonly body: BodyId;
  readonly name: string;
  readonly role: 'character' | 'static' | 'prop';
  /** Character id, or -1. */
  readonly character: number;
  /** Part index within the character, or -1. */
  readonly part: number;
  readonly shape: ShapeDesc;
  readonly mass: number;
}

export interface SpawnOptions {
  /** Default: the standard humanoid. */
  readonly definition?: RigDefinition;
  /** Where the point between the feet goes (rest pose is placed standing on it). */
  readonly position?: Vec3;
  /** Heading about +Y in radians; 0 faces +Z. */
  readonly heading?: number;
}

/** Health check numbers for one character, refreshed on demand (not free: don't call every step in production). */
export interface CharacterDiagnostics {
  /** Worst distance between joint anchor points (m). */
  maxJointSeparation: number;
  /** Worst / RMS angle between joint targets and actual joint rotations (deg). */
  maxPoseErrorDeg: number;
  rmsPoseErrorDeg: number;
  /** Worst joint-limit exceedance (deg). */
  maxLimitViolationDeg: number;
  /** Sum of assist force magnitudes (N) and torque magnitudes (N·m) applied last step. */
  assistForce: number;
  assistTorque: number;
  /**
   * Net external effect of the assists applied last step: |Σ F_i| (N) and |Σ τ_i + Σ (p_i − com) × F_i| (N·m,
   * about the character's COM at the start of the step). Internal pairs (addTorque(child, τ) +
   * addTorque(parent, −τ)) give ≈ 0 for both. Optional only for hand-built fakes; the world fills them.
   */
  assistNetForce?: number;
  assistNetTorque?: number;
  /** Deepest penetration of any part into the world last step (m). */
  maxPenetration: number;
  hasNaN: boolean;
}

/** Assist usage of the last step (see CharacterDiagnostics); a live view refreshed every World.step(). */
export interface AssistStats {
  readonly force: number;
  readonly torque: number;
  readonly netForce: number;
  readonly netTorque: number;
}

export interface Character {
  readonly id: number;
  readonly rig: RigInfo;
  /** Backend body id per part. */
  readonly bodies: Int32Array;
  /** Backend joint id per joint. */
  readonly joints: Int32Array;
  /** Latest sensor frame (updated at the start of every world step). */
  readonly sensors: SensorFrame;
  readonly behaviours: BehaviourStack;
  /** The control frame applied to the muscles in the last step. */
  readonly control: ControlFrame;
  /** Optional (feature-detect): assist usage of the last step, updated every step at negligible cost. Do not mutate. */
  readonly assistStats?: AssistStats;
  /**
   * Optional (feature-detect), debug telemetry with a small cost per call: per joint, the torque the
   * muscle drive (joint motor) applied in the last substep of the last step, 4 floats per joint:
   * world torque on the child part xyz (N·m) and 1 if the drive was saturated at its max torque
   * (0 otherwise; zeros when the motor is off). Returns false when the backend cannot report it.
   */
  readJointTorques?(out: Float32Array): boolean;

  /** Impulse (N·s) on a part, at a world point or at its centre of mass. */
  applyImpulse(part: number | string, impulse: Vec3, worldPoint?: Vec3): void;
  /** Hold a part kinematically where it is (or release it). For tests and attachments. */
  setPinned(part: number | string, pinned: boolean): void;
  /** Put the character back in its rest pose at a position/heading with zero velocity; clears behaviours and sensor history. */
  reset(position?: Vec3, heading?: number): void;
  diagnostics(): CharacterDiagnostics;
}

export interface World {
  readonly backend: PhysicsBackend;
  /** Simulation time in seconds and number of steps taken. */
  readonly time: number;
  readonly stepCount: number;
  readonly characters: readonly Character[];

  addStatic(desc: StaticDesc): BodyId;
  addProp(desc: PropDesc): BodyId;
  moveProp(body: BodyId, position: Vec3, rotation: Quat): void;
  removeBody(body: BodyId): void;

  spawnCharacter(options?: SpawnOptions): Character;
  removeCharacter(character: Character): void;

  /** Advance one fixed step (FIXED_DT). */
  step(): void;

  /** Every body currently in the world, characters first. Changes when bodies are added/removed (`bodiesVersion` increments). */
  readonly bodyViews: readonly BodyView[];
  readonly bodiesVersion: number;
  /** POSE_STRIDE floats per entry of `bodyViews`, in order. */
  readPoses(out?: Float32Array): Float32Array;

  raycast(origin: Vec3, direction: Vec3, maxDistance: number, out: QueryHit, filter?: QueryFilter): boolean;
  /** Which character/part a body belongs to; null for non-character bodies. */
  partOf(body: BodyId): { character: Character; part: number } | null;

  /**
   * Time spent in the last `step`, split by phase (ms), plus its substeps:
   * `substeps` = what the physics step used (base, behaviour request and boosts
   * combined by max); `requestedSubsteps` = the largest ControlFrame.minSubsteps
   * of the characters that step (0 = no request); `velocityIterations` /
   * `requestedVelocityIterations` the same for solver velocity iterations per
   * substep (0 = backend does not report). All always filled by the built-in
   * world; optional only for hand-made worlds.
   */
  readonly timings: {
    sensors: number; behaviours: number; muscles: number; physics: number; total: number;
    substeps?: number; requestedSubsteps?: number; velocityIterations?: number; requestedVelocityIterations?: number;
  };

  dispose(): void;
}

export type CreateWorld = (options?: WorldOptions) => Promise<World>;
