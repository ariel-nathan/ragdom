/**
 * Behaviour system: composable controllers that turn sensor data into muscle
 * commands. FROZEN CONTRACT — owned by the coordinator. Do not edit; propose
 * changes in your report instead.
 *
 * Model: a character runs a stack of behaviour layers at once (balance, arm
 * reflexes, reach-for-wound, ...), like concurrent messages in classic
 * behaviour-driven ragdoll systems. Each layer writes a ControlFrame; the stack
 * blends layers bottom-to-top into one final ControlFrame which the muscle
 * system applies.
 */
import type { Rng, Vec3 } from '../core/types.js';
import type { QueryFilter, QueryHit } from '../backend/types.js';
import type { PoseArray, Region, RigInfo } from '../rig/types.js';
import type { SensorFrame } from '../sensors/types.js';

/** Highest tone a behaviour may request (stiffness multiple of the joint's nominal value). */
export const TONE_MAX = 4;

/**
 * Muscle commands for every joint (J = rig.jointCount) plus helper forces.
 *
 * Per joint j:
 *  - pose[4j..4j+3]  target joint delta D_j (see POSE CONVENTION in rig/types.ts)
 *  - poseWeight[j]   0..1: how much this layer overrides the layers below
 *  - tone[j]         stiffness multiple, 0 (limp) .. TONE_MAX; 1 = nominal
 *  - toneWeight[j]   0..1 override weight for tone
 *  - toneScale[j]    multiplier applied to the blended tone (looseness, weakness); default 1
 *  - torqueScale[j]  multiplier on the joint's peak torque (strength); default 1
 *  - dampingRatio[j] damping ratio ζ of the drive; default 1 (critically damped)
 *
 * Blending, bottom layer first, with w = layerWeight · weight[j]:
 *   pose  = slerp(pose_below, pose_layer, w)       tone = lerp(tone_below, tone_layer, w)
 *   dampingRatio blends like tone (using toneWeight); toneScale and torqueScale
 *   multiply: scale = scale_below · lerp(1, scale_layer, layerWeight).
 */
export interface ControlFrame {
  readonly pose: PoseArray;
  readonly poseWeight: Float32Array;
  readonly tone: Float32Array;
  readonly toneWeight: Float32Array;
  readonly toneScale: Float32Array;
  readonly torqueScale: Float32Array;
  readonly dampingRatio: Float32Array;
  readonly assists: AssistBuffer;
  /**
   * Physics substeps this layer asks for in the step that follows the
   * behaviour update (a request for accuracy, e.g. stiff balance control).
   * 0 = no request. Blending takes the maximum over the layers whose effective
   * weight is > 0 (sanitised: NaN/negative → 0, fractions rounded up); the
   * world then steps with max(quality-policy base, the largest request of its
   * characters), and impact/fast-motion boosts still apply on top as a max.
   * Frames made by the framework always carry it (createControlFrame /
   * clearToNeutral set 0); optional only so that older hand-made frames still
   * type-check.
   */
  minSubsteps?: number;
  /**
   * Solver velocity iterations per substep this layer asks for in the following
   * step (solver convergence, e.g. load transfer through a closed leg chain).
   * Same rules as `minSubsteps`: 0 = no request, max over layers with weight
   * > 0, sanitised; the world steps with max(backend base, largest request).
   */
  minVelocityIterations?: number;
  /**
   * Per PART (rig.partCount = jointCount + 1 floats, part order): multiplier on the friction coefficient of
   * that part's contacts, default 1 (e.g. the feet at 0.4 during a controlled descent so they can slide back).
   * Blends like toneScale: scale = scale_below · lerp(1, scale_layer, layerWeight); sanitised to >= 0 (NaN →
   * no influence); parts outside a layer's region mask get 1. So it is restored as the layer that set it fades
   * out or stops. The muscle system sets the part's body friction to rigFriction · scale², which with the
   * physics engine's geometric-mean combine (Jolt: sqrt(f1·f2)) scales the contact coefficient against any
   * unscaled surface by exactly `scale`. Nothing is sent while every value stays 1. Frames made by the framework
   * always carry it; optional only so that older hand-made frames still type-check.
   */
  readonly frictionScale?: Float32Array;
  /**
   * Per JOINT: multiplier on the muscle layer's gravity-compensation feed-forward of that joint
   * (MuscleOptions.gravityCompensation; no effect while that option is off), default 1. 0 lets a layer switch the
   * feed-forward off where gravity is meant to act (a controlled descent, a fall). Blends like toneScale:
   * scale = scale_below · lerp(1, scale_layer, layerWeight); sanitised to >= 0 (NaN → no influence); joints outside
   * a layer's region mask get 1, so it is restored as the layer fades out or stops. Optional only so that older
   * hand-made frames still type-check.
   */
  readonly gravityScale?: Float32Array;
}

/**
 * Helper ("assist") forces: external forces/torques a behaviour applies to its
 * own parts on top of muscle action, e.g. a fading lift on the pelvis during a
 * get-up. They are a deliberate, limited cheat: every one is recorded so that
 * tests and diagnostics can measure how much non-physical help a motion needed.
 */
export interface AssistBuffer {
  count: number;
  readonly part: Int32Array;
  /** 0 = force (N) at `point`, 1 = torque (N·m; `point` unused). */
  readonly kind: Uint8Array;
  /** xyz per entry (world). */
  readonly vector: Float32Array;
  /** World application point per entry; NaN x means the part's centre of mass. */
  readonly point: Float32Array;
  addForce(part: number, force: Vec3, worldPoint?: Vec3): void;
  addTorque(part: number, torque: Vec3): void;
  clear(): void;
  /**
   * Maximum number of entries. Always present on buffers made by the behaviour
   * framework (stack frames, createAssistBuffer); optional only so that older
   * hand-made buffers still type-check.
   */
  readonly capacity?: number;
  /** Entries dropped since the last `clear()` because the buffer was full (same presence rule as `capacity`). */
  dropped?: number;
}

/** World access for behaviours. Queries ignore the character's own rig unless told otherwise. */
export interface BehaviourWorld {
  raycast(origin: Vec3, direction: Vec3, maxDistance: number, out: QueryHit, filter?: QueryFilter): boolean;
  sphereCast(origin: Vec3, radius: number, direction: Vec3, maxDistance: number, out: QueryHit, filter?: QueryFilter): boolean;
}

export interface BehaviourEvent {
  readonly type: string;
  readonly behaviour: string;
  readonly time: number;
  readonly data?: Readonly<Record<string, number | string | boolean>>;
  /**
   * Id of the layer that produced the event (LayerHandle.id). The behaviour
   * stack sets it on EVERY event; optional only so that older hand-made fakes
   * still type-check.
   */
  readonly layer?: number;
}

export interface BehaviourContext {
  readonly rig: RigInfo;
  readonly sensors: SensorFrame;
  readonly world: BehaviourWorld;
  readonly rng: Rng;
  /** Simulation time (s) and fixed step (s). */
  readonly time: number;
  readonly dt: number;
  /** Seconds since this behaviour instance started. */
  readonly elapsed: number;
  /** The frame blended from all layers below this one (read-only), for behaviours that modify rather than replace. */
  readonly below: ControlFrame;
  /** This layer's output. Cleared to "no influence" (weights 0, scales 1) before each update. */
  readonly out: ControlFrame;
  emit(type: string, data?: Readonly<Record<string, number | string | boolean>>): void;
  /**
   * A running (not fading out) layer of this behaviour id is blended below this one (e.g. 'locomotion': the walking
   * controller owns the arm swing there). Allocation-free. Optional only so that hand-made fakes still type-check.
   */
  layerBelow?(behaviourId: string): boolean;
}

export type BehaviourStatus = 'running' | 'succeeded' | 'failed';

/** One running behaviour. Created by a BehaviourDef; holds its own state. */
export interface Behaviour<P extends object = object> {
  onStart?(ctx: BehaviourContext): void;
  /**
   * Live parameters: called once before the next update after
   * `LayerHandle.setParams` changed them (after onStart on the first step).
   * `params` is the same object `create` received, already updated (the stack
   * writes validated values into it), so behaviours that simply keep reading
   * `params.x` need no hook; use it to recompute derived state.
   */
  onParams?(params: Readonly<P>): void;
  /** Called every fixed step while active. Write commands to `ctx.out`. */
  update(ctx: BehaviourContext): BehaviourStatus;
  onStop?(ctx: BehaviourContext): void;
}

/** Declarative description of a tunable parameter (drives validation, docs and the tuning UI). */
export interface ParamSpec {
  readonly default: number | boolean | string;
  readonly min?: number;
  readonly max?: number;
  readonly options?: readonly string[];
  readonly unit?: string;
  readonly doc: string;
}

export interface BehaviourDef<P extends object = Record<string, never>> {
  /** Unique id, e.g. "bodyBalance". */
  readonly id: string;
  readonly doc: string;
  readonly params: { readonly [K in keyof P]: ParamSpec };
  /**
   * `params` is complete and validated. With the behaviour stack it is a stable
   * object that `LayerHandle.setParams` updates in place (live parameters), so
   * keep reading it rather than copying values out once.
   */
  create(params: Readonly<P>, rig: RigInfo): Behaviour<P>;
}

export interface LayerOptions {
  /** Higher layers are blended later (override lower ones). Default 0; ties keep start order. */
  readonly priority?: number;
  /** Overall weight 0..1. Default 1. */
  readonly weight?: number;
  /** Seconds to fade the layer weight in on start / out on stop. Default 0.15 / 0.25. */
  readonly fadeIn?: number;
  readonly fadeOut?: number;
  /** Restrict the layer to joints in these regions (other joints keep weight 0). Default: all. */
  readonly regions?: readonly Region[];
}

export interface LayerHandle<P extends object = object> {
  readonly id: number;
  readonly behaviour: string;
  readonly status: BehaviourStatus | 'stopped';
  /** LayerOptions.priority it was started with (always present on the real stack; optional for hand-made fakes). */
  readonly priority?: number;
  /** Current effective weight including fades. */
  readonly weight: number;
  setWeight(weight: number): void;
  /** Begin fading out; the layer is removed when the fade completes. */
  stop(fadeOut?: number): void;
  /**
   * Live parameters: validate `params` like `start` does (unknown keys throw,
   * out-of-range numbers are clamped with a `paramClamped` event, or throw with
   * strictParams) and write them into the layer's params object; the
   * behaviour's `onParams` hook runs before its next update. Missing keys keep
   * their current values. A no-op once the layer has been removed. Always
   * present on layers of the real behaviour stack; optional only so that older
   * hand-made fakes still type-check.
   */
  setParams?(params: Partial<P>): void;
  /**
   * End a running fade-in now: the layer has its full weight from the next update on (no-op while fading out or once
   * removed). For a host that learns late that the layers below must not drive the body any more (e.g. bodyFall given
   * an impaired limb after it started). Optional for the same reason as setParams.
   */
  completeFadeIn?(): void;
}

/**
 * Suggested layer priority bands (LayerOptions.priority). Condition layers
 * (injury / health / exhaustion scaling of toneScale and torqueScale) run at the
 * LOWEST priority so that every controller above can read them from `ctx.below`.
 */
export const PRIORITY = Object.freeze({
  /** Injury, health, exhaustion: scale tone/torque, read by everything above. */
  condition: -100,
  /** Locomotion and balance (bodyBalance). */
  locomotion: 0,
  balance: 0,
  /** Idle life (breathe) that modifies the posture below. */
  idle: 5,
  /** Upper-body controllers and reflexes (headLook, armsCounterbalance, armReach): 10..20. */
  upperBody: 10,
  upperBodyHigh: 20,
  /** Reactions (hits, flinch): 30..40. */
  reaction: 30,
  reactionHigh: 40,
  /** Overrides (limp, death). */
  override: 100,
} as const);

/** Options of the behaviour stack. */
export interface StackOptions {
  /** Rethrow the first behaviour exception at the end of update(), after cleanup. Default false. */
  readonly debug?: boolean;
  /** Throw on out-of-range numeric params instead of clamping + `paramClamped` event. Default false. */
  readonly strictParams?: boolean;
  /** Assist capacity of each layer's frame. Default 32. */
  readonly layerAssists?: number;
  /** Assist capacity of the final blended frame. Default 128. */
  readonly totalAssists?: number;
}

export interface BehaviourStack {
  /** Start a behaviour as a new layer. Unknown params throw; missing ones take defaults. */
  start<P extends object>(def: BehaviourDef<P>, params?: Partial<P>, options?: LayerOptions): LayerHandle<P>;
  /** Stop every layer running the behaviour with this id. */
  stop(behaviourId: string, fadeOut?: number): void;
  stopAll(fadeOut?: number): void;
  isRunning(behaviourId: string): boolean;
  readonly layers: readonly LayerHandle[];
  /**
   * Run all layers for one step and blend them. With no layers the result is
   * the rest pose at tone 1. Layers that return succeeded/failed fade out and
   * are removed automatically.
   */
  update(sensors: SensorFrame, world: BehaviourWorld, time: number, dt: number): ControlFrame;
  /** Events emitted during the last `update`. */
  readonly events: readonly BehaviourEvent[];
  /** Remove all layers immediately (no fades) and clear state. */
  reset(): void;
}

export type CreateBehaviourStack = (rig: RigInfo, rng: Rng, options?: StackOptions) => BehaviourStack;
