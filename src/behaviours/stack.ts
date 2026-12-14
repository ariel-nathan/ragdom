/**
 * The behaviour stack: runs layers bottom-to-top and blends them into one frame.
 *
 * Semantics (contract + decisions where it is silent):
 *  - Order: ascending priority; equal priorities keep start order.
 *  - start() validates params (unknown keys throw; out-of-range numbers are
 *    clamped and reported as `paramClamped` events, or throw with
 *    `strictParams`), validates options and calls `def.create(params, rig)`
 *    synchronously, so creation errors reach the caller. The layer begins on the
 *    next update().
 *  - Per update, for each layer: (1) advance its fade, (2) clear ctx.out to "no
 *    influence", (3) on the first update call onStart, (4) call update, (5) force
 *    joints outside `regions` to weight 0 / scale 1 and drop assists on parts
 *    outside `regions`, (6) blend into the running result with the layer weight.
 *    ctx.below is that running result (all layers under this one, already
 *    blended this step); it is the same object for every layer and is only valid
 *    during the call.
 *  - Time: ctx.elapsed is the time since start at the END of the step being
 *    computed: 0 in onStart, dt in the first update, 2·dt in the second, ...
 *  - Fades: a linear fade parameter u advances by dt/fadeIn per update (from 0)
 *    and the effective weight is weight · smoothstep(u). So after k updates the
 *    weight is weight · smoothstep(k·dt/fadeIn), exactly 1 once k·dt >= fadeIn
 *    (1e-9 tolerance). Fading out runs u back down at dt/fadeOut per update,
 *    starting from its current value (so stopping during fade-in is smooth and
 *    takes u·fadeOut). The update on which u reaches 0 removes the layer
 *    instead of running it. fadeIn/fadeOut 0 mean instant.
 *  - A behaviour returning 'succeeded'/'failed': that step's output is still
 *    blended; then status is set on the handle, a `finished` event
 *    {status, layer} is emitted, update() is no longer called and the layer's
 *    last output (minus assists) is held while it fades out with its fadeOut.
 *  - stop(): status becomes 'stopped' (unless already finished); the behaviour
 *    keeps being updated while it fades out.
 *  - onStart/onStop pairing: onStop is called exactly once for every layer whose
 *    onStart was called (when it is removed, fails, or on reset()). A layer
 *    stopped/reset before its first update gets neither callback.
 *  - Errors: if onStart/update throws (or update returns something that is not a
 *    BehaviourStatus) the layer's output for that step is discarded, status
 *    becomes 'failed', events `error` {message, layer} and `finished` are
 *    emitted, onStop runs (its own exceptions are caught and reported), and the
 *    layer is removed immediately. Other layers are unaffected. With
 *    `{ debug: true }` the stack completes the whole update (frame and state
 *    consistent) and then rethrows the FIRST such error.
 *  - Events: `stack.events` holds the events of the last update (plus any
 *    queued by start()/reset() since the previous update). Event objects are
 *    pooled and overwritten by the next update: copy what you need to keep.
 *    Built-in types: started, finished, removed, error, paramClamped,
 *    assistOverflow. The `data` object passed to ctx.emit is stored by
 *    reference: reuse a constant object or don't mutate it until the next update.
 *  - Live parameters: create() receives a stable, unfrozen params object.
 *    handle.setParams(partial) validates the partial merged over the current
 *    values (same policy as start: unknown keys throw, clamps → paramClamped),
 *    writes the result into that object immediately and marks the layer; its
 *    onParams(params) runs once before its next update (after onStart). Errors
 *    in onParams fail the layer like errors in update. No-op after removal.
 *  - Every event carries `layer` (the producing layer's id).
 *  - Randomness: the stack forks a private root stream from `rng` at creation
 *    and never draws from it. Each layer gets root.fork(salt) with the salt from
 *    (behaviour id, n-th start of that id), so a layer's random stream does not
 *    depend on which other layers exist. reset() restarts the counters.
 *    A `started` event is emitted just before onStart.
 *  - Allocation: update() allocates nothing in steady state (verified by test:
 *    several layers, partial weights, masks, an event every step). Frames,
 *    contexts and event records are pooled; numbers are never passed as call
 *    arguments on the hot path (V8 would box them). start(), finishing, errors
 *    and a CHANGE in the number of events between consecutive updates may
 *    allocate (shrinking the events array to 0 drops its backing store).
 */
import { hashString } from '../core/rng.js';
import type { Rng } from '../core/types.js';
import { REGIONS, type Region, type RigInfo } from '../rig/types.js';
import type { SensorFrame } from '../sensors/types.js';
import {
  assistDroppedCount, BLEND_SCRATCH, blendCore, clearToNeutral, createControlFrame, setToRest,
} from './controlFrame.js';
import { validateParams } from './params.js';
import { validateAnatomy } from './anatomy.js';
import type {
  Behaviour, BehaviourContext, BehaviourDef, BehaviourEvent, BehaviourStack, BehaviourStatus, BehaviourWorld,
  ControlFrame, CreateBehaviourStack, LayerHandle, LayerOptions, StackOptions,
} from './types.js';

export type { StackOptions } from './types.js';

/** LayerHandle of the real stack: `setParams` is always present. */
export interface LiveLayerHandle<P extends object = object> extends LayerHandle<P> {
  setParams(params: Partial<P>): void;
  completeFadeIn(): void;
}

/** The real stack's type: like BehaviourStack, but `start` returns a LiveLayerHandle. */
export interface LiveBehaviourStack extends BehaviourStack {
  start<P extends object>(def: BehaviourDef<P>, params?: Partial<P>, options?: LayerOptions): LiveLayerHandle<P>;
}

export const DEFAULT_FADE_IN = 0.15;
export const DEFAULT_FADE_OUT = 0.25;
const EPS = 1e-9;
const STATUS_DATA: Readonly<Record<string, Readonly<Record<string, string>>>> = Object.freeze({
  succeeded: Object.freeze({ status: 'succeeded' }),
  failed: Object.freeze({ status: 'failed' }),
  stopped: Object.freeze({ status: 'stopped' }),
  running: Object.freeze({ status: 'running' }),
});

type EventData = Readonly<Record<string, number | string | boolean>>;

interface MutableEvent {
  type: string;
  behaviour: string;
  time: number;
  data: EventData | undefined;
  layer: number;
}

class LayerContext implements BehaviourContext {
  readonly rig: RigInfo;
  sensors!: SensorFrame;
  world!: BehaviourWorld;
  rng!: Rng;
  /**
   * time and dt are passed through from the caller unchanged. They start as
   * undefined so V8 gives the fields the general (tagged) representation: the
   * caller's number object is stored and handed out as is, so a behaviour passing
   * ctx.dt on to a helper does not make V8 box a fresh double (16 B) every step,
   * as it does for a field with the unboxed-double representation.
   */
  time: number = undefined as unknown as number;
  dt: number = undefined as unknown as number;
  elapsed = 0;
  readonly below: ControlFrame;
  readonly out: ControlFrame;
  layer: Layer | null = null;
  /** The stack's layers in blend order (shared, read-only): for layerBelow. */
  list: readonly Layer[] = [];
  readonly emit: (type: string, data?: EventData) => void;

  layerBelow(behaviourId: string): boolean {
    const list = this.list, me = this.layer;
    for (let i = 0; i < list.length; i++) {
      const L = list[i]!;
      if (L === me) return false;
      if (L.behaviour === behaviourId && !L.fadingOut && !L.removed) return true;
    }
    return false;
  }

  constructor(rig: RigInfo, below: ControlFrame, out: ControlFrame, push: (type: string, behaviour: string, layer: number, data?: EventData) => void) {
    this.rig = rig;
    this.below = below;
    this.out = out;
    // Bound once per pooled context so `const { emit } = ctx` works and costs nothing per step.
    this.emit = (type: string, data?: EventData): void => {
      if (typeof type !== 'string') throw new TypeError('emit: type must be a string');
      const L = this.layer;
      push(type, L ? L.behaviour : '?', L ? L.id : 0, data);
    };
  }
}

interface Slot {
  readonly frame: ControlFrame;
  readonly ctx: LayerContext;
}

class Layer implements LiveLayerHandle<object> {
  readonly id: number;
  readonly behaviour: string;
  status: BehaviourStatus | 'stopped' = 'running';
  baseWeight: number;
  effective = 0;
  u = 0;
  fadingOut = false;
  fadeOutTime: number;
  started = false;
  frozen = false;
  removed = false;
  elapsed = 0;
  paramsDirty = false;
  slot: Slot | null;

  constructor(
    id: number,
    readonly def: BehaviourDef<object>,
    readonly impl: Behaviour,
    readonly params: Record<string, unknown>,
    readonly owner: Stack,
    readonly priority: number,
    readonly order: number,
    weight: number,
    readonly fadeIn: number,
    readonly fadeOut: number,
    readonly jointMask: Uint8Array | null,
    readonly partMask: Uint8Array | null,
    readonly rng: Rng,
    slot: Slot,
  ) {
    this.id = id;
    this.behaviour = def.id;
    this.baseWeight = weight;
    this.fadeOutTime = fadeOut;
    this.slot = slot;
  }

  setParams(params: Partial<object>): void {
    if (this.removed) return;
    this.owner.applyParams(this, params);
  }

  get weight(): number {
    return this.removed ? 0 : this.effective;
  }

  completeFadeIn(): void {
    if (this.removed || this.fadingOut) return;
    this.u = 1;
  }

  setWeight(weight: number): void {
    if (typeof weight !== 'number' || Number.isNaN(weight)) throw new TypeError(`setWeight: weight must be a number, got ${weight}`);
    this.baseWeight = weight < 0 ? 0 : weight > 1 ? 1 : weight;
  }

  stop(fadeOut?: number): void {
    if (this.removed || this.fadingOut) return;
    if (fadeOut !== undefined) checkDuration(fadeOut, 'fadeOut');
    this.fadingOut = true;
    this.fadeOutTime = fadeOut ?? this.fadeOut;
    if (this.status === 'running') this.status = 'stopped';
  }
}

function checkDuration(x: unknown, name: string): number {
  if (typeof x !== 'number' || !Number.isFinite(x) || x < 0) throw new RangeError(`${name} must be a finite number >= 0, got ${String(x)}`);
  return x;
}

class Stack implements LiveBehaviourStack {
  private readonly rig: RigInfo;
  private readonly root: Rng;
  private readonly result: ControlFrame;
  private readonly opts: Required<StackOptions>;
  private readonly list: Layer[] = [];
  private readonly pool: Slot[] = [];
  private readonly eventPool: MutableEvent[] = [];
  private readonly eventList: BehaviourEvent[] = [];
  private readonly pending: MutableEvent[] = [];
  private readonly counts = new Map<string, number>();
  private nextId = 1;
  private nextOrder = 0;
  private eventCount = 0;
  private firstError: unknown = undefined;
  private inUpdate = false;
  /** Time of the current update (events read it here rather than taking a double argument). */
  private now = 0;
  private readonly push: (type: string, behaviour: string, layer: number, data?: EventData) => void;

  constructor(rig: RigInfo, rng: Rng, options: StackOptions) {
    this.rig = rig;
    this.root = rng.fork(0x57ac4b3d);
    this.opts = {
      debug: options.debug ?? false,
      strictParams: options.strictParams ?? false,
      layerAssists: options.layerAssists ?? 32,
      totalAssists: options.totalAssists ?? 128,
    };
    this.result = createControlFrame(rig.jointCount, this.opts.totalAssists);
    setToRest(this.result);
    this.push = (type, behaviour, layer, data) => this.pushEvent(type, behaviour, layer, data);
  }

  get layers(): readonly LayerHandle[] {
    return this.list;
  }

  get events(): readonly BehaviourEvent[] {
    return this.eventList;
  }

  start<P extends object>(def: BehaviourDef<P>, params?: Partial<P>, options: LayerOptions = {}): LiveLayerHandle<P> {
    if (this.inUpdate) throw new Error('BehaviourStack.start() cannot be called from inside update()');
    if (!def || typeof def.id !== 'string' || typeof def.create !== 'function') throw new TypeError('start: not a BehaviourDef');
    const { values, clamped } = validateParams(def, params, { strict: this.opts.strictParams });

    const priority = options.priority ?? 0;
    if (typeof priority !== 'number' || !Number.isFinite(priority)) throw new RangeError(`priority must be finite, got ${priority}`);
    const weight = options.weight ?? 1;
    if (typeof weight !== 'number' || !(weight >= 0 && weight <= 1)) throw new RangeError(`weight must be in [0, 1], got ${weight}`);
    const fadeIn = checkDuration(options.fadeIn ?? DEFAULT_FADE_IN, 'fadeIn');
    const fadeOut = checkDuration(options.fadeOut ?? DEFAULT_FADE_OUT, 'fadeOut');
    let jointMask: Uint8Array | null = null;
    let partMask: Uint8Array | null = null;
    if (options.regions !== undefined) {
      const regions = options.regions;
      if (regions.length === 0) throw new RangeError('regions must not be empty (omit it for all joints)');
      for (const r of regions) if (!REGIONS.includes(r)) throw new RangeError(`unknown region '${String(r)}'. Valid: ${REGIONS.join(', ')}`);
      const set = new Set<Region>(regions);
      jointMask = new Uint8Array(this.rig.jointCount);
      for (let j = 0; j < this.rig.jointCount; j++) jointMask[j] = set.has(this.rig.jointRegion[j]!) ? 1 : 0;
      partMask = new Uint8Array(this.rig.partCount);
      for (let i = 0; i < this.rig.partCount; i++) partMask[i] = set.has(this.rig.partRegion[i]!) ? 1 : 0;
    }

    // A stable, unfrozen copy: setParams() writes validated values into it (live parameters).
    const live: Record<string, unknown> = { ...(values as Record<string, unknown>) };
    const impl = def.create(live as unknown as Readonly<P>, this.rig);
    if (!impl || typeof impl.update !== 'function') throw new TypeError(`behaviour '${def.id}': create() must return an object with update()`);

    const n = this.counts.get(def.id) ?? 0;
    this.counts.set(def.id, n + 1);
    const rng = this.root.fork((hashString(def.id) ^ Math.imul(n + 1, 0x9e3779b1)) >>> 0);

    const slot = this.pool.pop() ?? this.newSlot();
    const layer = new Layer(
      this.nextId++, def as unknown as BehaviourDef<object>, impl as Behaviour, live, this, priority, this.nextOrder++, weight, fadeIn, fadeOut,
      jointMask, partMask, rng, slot,
    );
    slot.ctx.layer = layer;
    slot.ctx.rng = rng;

    let at = this.list.length;
    for (let i = 0; i < this.list.length; i++) {
      if (this.list[i]!.priority > priority) {
        at = i;
        break;
      }
    }
    this.list.splice(at, 0, layer);

    for (const c of clamped) {
      this.queue('paramClamped', def.id, layer.id, { param: c.param, requested: c.requested, value: c.value, layer: layer.id });
    }
    return layer as unknown as LiveLayerHandle<P>;
  }

  /** LayerHandle.setParams: validate against the spec (merged over the current values) and write in place. */
  applyParams(L: Layer, params: Partial<object>): void {
    if (params === null || typeof params !== 'object') throw new TypeError(`setParams: expected an object, got ${String(params)}`);
    const merged = { ...L.params, ...(params as Record<string, unknown>) };
    // Unknown keys in `params` are keys of `merged`, so validateParams throws on them.
    const { values, clamped } = validateParams(L.def, merged as Partial<object>, { strict: this.opts.strictParams });
    const v = values as Record<string, unknown>;
    for (const k in v) L.params[k] = v[k];
    L.paramsDirty = true;
    for (const c of clamped) {
      const data = { param: c.param, requested: c.requested, value: c.value, layer: L.id };
      if (this.inUpdate) this.pushEvent('paramClamped', L.behaviour, L.id, data);
      else this.queue('paramClamped', L.behaviour, L.id, data);
    }
  }

  stop(behaviourId: string, fadeOut?: number): void {
    for (const l of this.list) if (l.behaviour === behaviourId) l.stop(fadeOut);
  }

  stopAll(fadeOut?: number): void {
    for (const l of this.list) l.stop(fadeOut);
  }

  isRunning(behaviourId: string): boolean {
    for (const l of this.list) if (l.behaviour === behaviourId && !l.fadingOut && !l.removed) return true;
    return false;
  }

  update(sensors: SensorFrame, world: BehaviourWorld, time: number, dt: number): ControlFrame {
    if (this.inUpdate) throw new Error('BehaviourStack.update() is not re-entrant');
    if (!(dt >= 0) || !Number.isFinite(dt)) throw new RangeError(`dt must be finite and >= 0, got ${dt}`);
    this.inUpdate = true;
    this.firstError = undefined;
    this.now = time;
    try {
      this.beginEvents();
      const result = this.result;
      setToRest(result);
      const list = this.list;
      let anyRemoved = false;
      for (let i = 0; i < list.length; i++) {
        const L = list[i]!;
        const slot = L.slot!;
        const ctx = slot.ctx;
        ctx.sensors = sensors;
        ctx.world = world;
        ctx.time = time;
        ctx.dt = dt;

        // (1) fade
        if (!L.fadingOut) {
          L.u = L.fadeIn <= 0 ? 1 : L.u + dt / L.fadeIn;
          if (L.u > 1 - EPS) L.u = 1;
        } else {
          L.u = L.fadeOutTime <= 0 ? 0 : L.u - dt / L.fadeOutTime;
          if (L.u < EPS) {
            L.u = 0;
            this.removeLayer(L, time, true);
            anyRemoved = true;
            continue;
          }
        }
        const u = L.u; // smoothstep, inlined (a call taking a double would box it)
        L.effective = L.baseWeight * (u * u * (3 - 2 * u));

        // (2)-(5) run the behaviour
        if (!L.frozen) {
          const out = slot.frame;
          clearToNeutral(out);
          let status: unknown;
          try {
            if (!L.started) {
              L.started = true;
              ctx.elapsed = 0;
              this.pushEvent('started', L.behaviour, L.id, undefined);
              L.impl.onStart?.(ctx);
            }
            if (L.paramsDirty) {
              L.paramsDirty = false;
              L.impl.onParams?.(L.params);
            }
            L.elapsed += dt;
            ctx.elapsed = L.elapsed;
            status = L.impl.update(ctx);
            if (status !== 'running' && status !== 'succeeded' && status !== 'failed') {
              throw new TypeError(`update() returned ${String(status)}; expected 'running' | 'succeeded' | 'failed'`);
            }
          } catch (err) {
            this.failLayer(L, err, time);
            anyRemoved = true;
            continue;
          }
          if (L.jointMask) applyMask(out, L.jointMask, L.partMask!);
          if (status !== 'running') {
            L.frozen = true;
            if (L.status === 'running') {
              L.status = status as BehaviourStatus;
              this.pushEvent('finished', L.behaviour, L.id, { status: status as string, layer: L.id });
            }
            if (!L.fadingOut) {
              L.fadingOut = true;
              L.fadeOutTime = L.fadeOut;
            }
          }
          const dropped = assistDroppedCount(out.assists);
          if (dropped > 0) this.pushEvent('assistOverflow', L.behaviour, L.id, { dropped, layer: L.id });
        }

        // (6) blend
        BLEND_SCRATCH[0] = L.effective;
        blendCore(result, slot.frame, result);
        if (L.frozen) slot.frame.assists.clear(); // assists are one-shot; a held frame does not repeat them
      }
      if (anyRemoved) this.compact();
    } finally {
      this.endEvents();
      this.inUpdate = false;
    }
    if (this.opts.debug && this.firstError !== undefined) {
      const e = this.firstError;
      this.firstError = undefined;
      throw e;
    }
    return this.result;
  }

  reset(): void {
    if (this.inUpdate) throw new Error('BehaviourStack.reset() cannot be called from inside update()');
    this.eventCount = 0;
    this.eventList.length = 0;
    this.pending.length = 0;
    for (const L of this.list) {
      if (L.status === 'running') L.status = 'stopped';
      this.removeLayer(L, L.slot?.ctx.time ?? 0, false);
    }
    this.list.length = 0;
    this.counts.clear();
    setToRest(this.result);
  }

  // ---- internals ------------------------------------------------------------

  private newSlot(): Slot {
    const frame = createControlFrame(this.rig.jointCount, this.opts.layerAssists);
    const ctx = new LayerContext(this.rig, this.result, frame, this.push);
    ctx.list = this.list;
    return { frame, ctx };
  }

  /** onStop (if started), release the slot, mark removed. Does not touch `list`. */
  private removeLayer(L: Layer, time: number, emitRemoved: boolean): void {
    if (L.removed) return;
    const slot = L.slot;
    if (L.started && slot) {
      try {
        L.impl.onStop?.(slot.ctx);
      } catch (err) {
        this.reportError(L, err, time, 'onStop');
      }
    }
    L.removed = true;
    L.effective = 0;
    if (emitRemoved) this.pushEvent('removed', L.behaviour, L.id, STATUS_DATA[L.status]);
    if (slot) {
      slot.ctx.layer = null;
      clearToNeutral(slot.frame);
      this.pool.push(slot);
      L.slot = null;
    }
  }

  private failLayer(L: Layer, err: unknown, time: number): void {
    this.reportError(L, err, time, 'update');
    if (L.status === 'running' || L.status === 'stopped') {
      L.status = 'failed';
      this.pushEvent('finished', L.behaviour, L.id, { status: 'failed', layer: L.id });
    }
    this.removeLayer(L, time, true);
  }

  private reportError(L: Layer, err: unknown, time: number, where: string): void {
    const message = err instanceof Error ? err.message : String(err);
    if (this.firstError === undefined) this.firstError = err;
    const data = { message, where, layer: L.id };
    if (this.inUpdate) this.pushEvent('error', L.behaviour, L.id, data);
    else this.queue('error', L.behaviour, L.id, data, time);
  }

  private compact(): void {
    const list = this.list;
    let w = 0;
    for (let r = 0; r < list.length; r++) {
      const L = list[r]!;
      if (!L.removed) list[w++] = L;
    }
    list.length = w;
  }

  private beginEvents(): void {
    this.eventCount = 0;
    for (let i = 0; i < this.pending.length; i++) {
      const p = this.pending[i]!;
      this.pushEvent(p.type, p.behaviour, p.layer, p.data);
      if (p.time === p.time) this.eventPool[this.eventCount - 1]!.time = p.time; // NaN = "now" (queued by start())
    }
    if (this.pending.length > 0) this.pending.length = 0;
  }

  /**
   * Trim the visible event list to this update's events. Done at the END of
   * update (not the start) so that an unchanged event count from one step to
   * the next never changes the array length: shrinking a JS array to 0 drops its
   * backing store, and the next push would reallocate it.
   */
  private endEvents(): void {
    if (this.eventList.length !== this.eventCount) this.eventList.length = this.eventCount;
  }

  private pushEvent(type: string, behaviour: string, layer: number, data: EventData | undefined): void {
    const i = this.eventCount++;
    let e = this.eventPool[i];
    const time = this.now;
    if (!e) {
      e = { type, behaviour, time, data, layer };
      this.eventPool.push(e);
    } else {
      e.type = type;
      e.behaviour = behaviour;
      e.time = time;
      e.data = data;
      e.layer = layer;
    }
    const list = this.eventList;
    if (i < list.length) list[i] = e;
    else list.push(e);
  }

  /** Queue an event emitted outside update(); it appears in the next update's events. */
  private queue(type: string, behaviour: string, layer: number, data: EventData | undefined, time = NaN): void {
    this.pending.push({ type, behaviour, time, data, layer });
  }
}

/** Mask: joints outside → no influence; assists on parts outside → removed. */
function applyMask(f: ControlFrame, jointMask: Uint8Array, partMask: Uint8Array): void {
  const J = jointMask.length;
  for (let j = 0; j < J; j++) {
    if (jointMask[j]) continue;
    f.pose[4 * j] = 0;
    f.pose[4 * j + 1] = 0;
    f.pose[4 * j + 2] = 0;
    f.pose[4 * j + 3] = 1;
    f.poseWeight[j] = 0;
    f.tone[j] = 1;
    f.toneWeight[j] = 0;
    f.toneScale[j] = 1;
    f.torqueScale[j] = 1;
    f.dampingRatio[j] = 1;
  }
  const gs = f.gravityScale;
  if (gs !== undefined) for (let j = 0; j < gs.length && j < J; j++) if (!jointMask[j]) gs[j] = 1;
  const fs = f.frictionScale;
  if (fs !== undefined) for (let p = 0; p < fs.length && p < partMask.length; p++) if (!partMask[p]) fs[p] = 1;
  const a = f.assists;
  let w = 0;
  for (let r = 0; r < a.count; r++) {
    const part = a.part[r]!;
    if (!(part >= 0 && part < partMask.length && partMask[part])) continue;
    if (w !== r) {
      a.part[w] = part;
      a.kind[w] = a.kind[r]!;
      for (let k = 0; k < 3; k++) {
        a.vector[3 * w + k] = a.vector[3 * r + k]!;
        a.point[3 * w + k] = a.point[3 * r + k]!;
      }
    }
    w++;
  }
  a.count = w;
}

/**
 * Create a behaviour stack for one character (implements CreateBehaviourStack;
 * the optional third argument is an extension — see StackOptions).
 */
export function createBehaviourStack(rig: RigInfo, rng: Rng, options: StackOptions = {}): LiveBehaviourStack {
  return new Stack(rig, rng, options);
}

// Compile-time check that the extended signature still satisfies the contract.
const _contractCheck: CreateBehaviourStack = createBehaviourStack;
void _contractCheck;
