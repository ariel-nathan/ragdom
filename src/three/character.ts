/**
 * RagdomCharacter: one simulated character as a game uses it. Wraps a core `Character` with the standard stack of the
 * playground (bodyBalanceB + natural arms + InjuryDirector with protective falls), the per-step bookkeeping that stack
 * needs, typed events, and the pose buffers that render interpolation reads.
 *
 * Engine-agnostic: nothing here imports Three.js (the Three.js parts are `RagdomSkin`, `RagdomDebugView`, input helpers).
 *
 * Obtain one with `RagdomSim.spawn`. A character does not step the world itself; `RagdomSim.update(dt)` does, for all
 * characters at once. `character.update(dt)` is a convenience for the common one-character case (see `update`).
 */
import { FIXED_DT, POSE_STRIDE } from '../core/types.js';
import type { Vec3 } from '../core/types.js';
import { PRIORITY } from '../behaviours/types.js';
import type { LayerHandle } from '../behaviours/types.js';
import { armsCounterbalance } from '../behaviours/library/armsCounterbalance.js';
import { bodyBalanceB } from '../behaviours/library/balance2/index.js';
import { startFall } from '../behaviours/library/falls/index.js';
import { InjuryDirector } from '../behaviours/library/injury/index.js';
import type { HitKind, InjuryConfig, InjuryDirectorOptions, InjuryEvent, InjuryStage, Wound } from '../behaviours/library/injury/index.js';
import type { Character, World } from '../world/types.js';
import type { RigInfo } from '../rig/types.js';
import { RagdomEmitter } from './events.js';
import type { RagdomEventMap, RagdomEventType, RagdomListener } from './events.js';
import { lerpPoseFrame } from './interpolate.js';
import type { RagdomSim } from './sim.js';

/** bodyBalanceB params of "tire in long staggers" (on) and their defaults (off): legs tire on each recovery step. */
const TIRE_ON = { staggerFatigue: 0.15, hipsLow: 0.8 } as const;
/** A pelvis that moves further than this in one step was teleported (reset, host placement): do not interpolate across it. */
const TELEPORT_DISTANCE = 1.0;

export interface SpawnCharacterOptions {
  /** Where the point between the feet goes. Default [0, 0, 0] (standing on y = 0). */
  readonly position?: Vec3;
  /** Heading about +Y in radians; 0 faces +Z, positive turns toward +X (the character's left). Default 0. */
  readonly heading?: number;
  /** Trunk segments of the default humanoid: 2 (19 parts, default) or 4 (21 parts). Ignored when `definition` is given. */
  readonly spineSegments?: 2 | 4;
  /** A rig definition (default: the standard humanoid). The rig's dimensions are read at runtime by everything in the binding. */
  readonly definition?: import('../rig/types.js').RigDefinition;
  /** Start bodyBalanceB (standing balance, steps, staggers). Default true. False: the character holds its rest pose. */
  readonly balance?: boolean;
  /** Arms over the balance: 'natural' (default), 'classic' (held, windmill when threatened) or 'off'. */
  readonly arms?: 'natural' | 'classic' | 'off';
  /** Legs tire on each recovery step of a stagger, so a long stagger ends in a fall (default false). */
  readonly tire?: boolean;
  /**
   * Injury (wounds, bleeding, weakening, collapse). Default true. An object sets the bleed speed: `timeScale` multiplies
   * the bleed rate of wounds made from then on (1 = physiological, minutes; the playground uses 10), `config` is the
   * model's InjuryConfig, `director` the director's options. False: no director; `hit()` throws.
   */
  readonly injury?: boolean | { readonly timeScale?: number; readonly config?: Partial<InjuryConfig>; readonly director?: InjuryDirectorOptions };
  /** Going down: 'protective' (default: the injury director hands over to bodyFall) or 'old' (give-up pose, limp when out). */
  readonly falls?: 'protective' | 'old';
}

/** A hit on a character, as the injury module takes it (see InjuryDirector.applyHit). */
export interface RagdomHitRequest {
  /** Part name or index. */
  readonly part: string | number;
  /** World point of entry. Default: the surface point facing the hit. */
  readonly point?: Vec3;
  /** World direction of travel (need not be unit). */
  readonly direction: Vec3;
  /** Impulse (N·s) delivered to the part. */
  readonly impulse: number;
  /** 'bullet' | 'blunt' | 'blade' | 'blast'. Default 'bullet'. */
  readonly kind?: HitKind;
  /** Severity 0..1; default from impulse and kind. */
  readonly damage?: number;
  readonly lethal?: boolean;
}

/** Something that wants to run before / after each fixed step of a character (walking, get-up, host logic). */
export interface RagdomPlugin {
  /** Before the world step. */
  beforeStep?(): void;
  /** After the world step, before the character's events are read (so it may add events through `character.emit`). */
  afterStep?(): void;
  /** The character is about to be reset (release what the plugin holds on the bodies: kinematic control, layers). */
  beforeReset?(): void;
  /** The character was reset (its layers are gone; start again). */
  reset?(): void;
  dispose?(): void;
}

/** Receives the interpolated pose of a character every render frame (the skin and the debug view are RagdomViews). */
export interface RagdomView {
  /** `frame`: POSE_STRIDE floats per rig part (px py pz qx qy qz qw), the interpolated pose to draw. */
  update(frame: Float32Array, character: RagdomCharacter): void;
  dispose(): void;
}

interface FallTrack { handle: LayerHandle; phase: 'falling' | 'down' }

const NO_EVENTS: readonly InjuryEvent[] = [];

export class RagdomCharacter {
  /** The core character (behaviours, sensors, applyImpulse, ...). */
  readonly core: Character;
  readonly rig: RigInfo;
  readonly sim: RagdomSim;
  readonly world: World;
  /** The injury director, or undefined when spawned with `injury: false`. */
  director: InjuryDirector | undefined;
  /** Interpolated pose to draw, POSE_STRIDE floats per rig part. Valid after `RagdomSim.update`. */
  readonly frame: Float32Array;
  /** Pose after the last step and the one before it (what `frame` is interpolated between). */
  readonly poseCurr: Float32Array;
  readonly posePrev: Float32Array;

  private readonly emitter = new RagdomEmitter();
  private readonly options: SpawnCharacterOptions;
  private readonly views: RagdomView[] = [];
  private readonly plugins: RagdomPlugin[] = [];
  private fall: FallTrack | undefined;
  private lost = false;
  private sustained: { part: number | string; fx: number; fy: number; fz: number } | undefined;
  private disposed = false;
  private tireOn: boolean;
  private snapNext = true;

  /** @internal use `RagdomSim.spawn`. */
  constructor(sim: RagdomSim, core: Character, options: SpawnCharacterOptions) {
    this.sim = sim;
    this.world = sim.world;
    this.core = core;
    this.rig = core.rig;
    this.options = options;
    this.tireOn = options.tire ?? false;
    const n = core.rig.partCount * POSE_STRIDE;
    this.frame = new Float32Array(n);
    this.poseCurr = new Float32Array(n);
    this.posePrev = new Float32Array(n);
    this.startBase();
    this.startInjury();
    this.readPose(this.poseCurr);
    this.posePrev.set(this.poseCurr);
    this.frame.set(this.poseCurr);
  }

  get id(): number { return this.core.id; }
  get time(): number { return this.world.time; }
  /** Number of parts of the rig (19 for the standard humanoid, 21 for the four-segment spine). */
  get partCount(): number { return this.rig.partCount; }
  partIndex(name: string): number { return this.rig.partIndex(name); }
  /** True once `dispose` ran. */
  get isDisposed(): boolean { return this.disposed; }

  // ---- stepping -------------------------------------------------------------------------------------------

  /**
   * Advance the simulation by a render frame of `dt` seconds and refresh every view. This is `sim.update(dt)`: the
   * character that drives the sim (the first one spawned, or the one spawned with the sim's driver role passed on when it
   * is removed) steps the world; any other character's `update` only refreshes its own views, so calling `update` on
   * every character each frame is safe and steps the world once. With several characters, call `sim.update(dt)` instead.
   */
  update(dt: number): void {
    if (this.sim.driver === this) this.sim.update(dt);
    else this.syncViews();
  }

  // ---- hits and pushes -------------------------------------------------------------------------------------

  /**
   * Inflict a hit: wound, physical impulse and the reaction. Returns the wound (its severity is what the hit did).
   * Needs the injury director (the default).
   */
  hit(request: RagdomHitRequest): Wound {
    const d = this.director;
    if (!d) throw new Error('RagdomCharacter.hit: this character was spawned with injury: false; use push()');
    return d.applyHit({
      part: request.part, direction: request.direction, impulse: request.impulse, kind: request.kind ?? 'bullet',
      ...(request.point ? { point: request.point } : {}),
      ...(request.damage !== undefined ? { damage: request.damage } : {}),
      ...(request.lethal !== undefined ? { lethal: request.lethal } : {}),
    });
  }

  /** A plain push: impulse (N·s, a world vector) on a part, at a world point or its centre of mass. No wound. */
  push(part: number | string, impulse: Vec3, worldPoint?: Vec3): void {
    this.core.applyImpulse(part, impulse, worldPoint);
  }

  /** A sustained push: a force (N, world vector) on a part, applied every step until cleared with `null`. */
  setSustainedForce(part: number | string, force: Vec3 | null): void {
    this.sustained = force ? { part, fx: force[0], fy: force[1], fz: force[2] } : undefined;
  }

  /** Bandage every wound: slows the bleeding a lot. */
  bandage(): void { this.director?.bandage(); }

  /** Close all wounds, restore the blood and revive. It does not stand the body up: use `reset` for that. */
  heal(): void { this.director?.heal({ blood: Infinity, closeWounds: true, revive: true, pain: true }); }

  get wounds(): readonly Wound[] { return this.director?.wounds ?? [];  }
  /** Health stage ('healthy' without a director). */
  get stage(): InjuryStage { return this.director?.stage ?? 'healthy'; }
  get isDead(): boolean { return this.director?.stage === 'dead'; }
  /** Blood lost as a share of a fatal loss, 0..1. */
  get bloodShare(): number {
    const d = this.director;
    return d ? Math.min(1, d.bloodLoss / d.model.config.deathLoss) : 0;
  }

  /** Legs tire on each recovery step of a stagger (live). */
  setTire(on: boolean): void {
    this.tireOn = on;
    const p = on ? TIRE_ON : { staggerFatigue: 0, hipsLow: 0 };
    for (const h of this.core.behaviours.layers) if (h.behaviour === bodyBalanceB.id && h.status !== 'stopped') h.setParams?.(p);
  }

  /** Put the character back standing at a position / heading with zero velocity; wounds, falls and plugins start over. */
  reset(position?: Vec3, heading?: number): void {
    for (const p of this.plugins) p.beforeReset?.();
    this.director?.dispose();
    this.core.reset(position, heading);
    this.fall = undefined;
    this.lost = false;
    this.sustained = undefined;
    this.startBase();
    this.startInjury();
    this.readPose(this.poseCurr);
    this.posePrev.set(this.poseCurr);
    this.frame.set(this.poseCurr);
    this.snapNext = true;
    for (const p of this.plugins) p.reset?.();
    this.syncViews();
  }

  // ---- events ---------------------------------------------------------------------------------------------------

  /** Listen to one event type of this character. Returns the function that removes the listener. */
  on<K extends RagdomEventType>(type: K, listener: RagdomListener<K>): () => void { return this.emitter.on(type, listener); }
  once<K extends RagdomEventType>(type: K, listener: RagdomListener<K>): () => void { return this.emitter.once(type, listener); }
  off<K extends RagdomEventType>(type: K, listener: RagdomListener<K>): void { this.emitter.off(type, listener); }

  /** Raise an event (for plugins; also reaches the sim's listeners). */
  emit<K extends RagdomEventType>(type: K, event: RagdomEventMap[K]): void {
    this.emitter.emit(type, event);
    this.sim.emitFrom(type, event);
  }

  // ---- plugins and views ---------------------------------------------------------------------------------------

  /** Run a plugin around every step of this character. Returns the function that removes it. */
  use(plugin: RagdomPlugin): () => void {
    this.plugins.push(plugin);
    return () => { const i = this.plugins.indexOf(plugin); if (i >= 0) this.plugins.splice(i, 1); };
  }

  /** Attach a view (RagdomSkin, RagdomDebugView or your own): it gets the interpolated pose every `sim.update`. */
  addView(view: RagdomView): void {
    if (!this.views.includes(view)) this.views.push(view);
    view.update(this.frame, this);
  }

  removeView(view: RagdomView): void {
    const i = this.views.indexOf(view);
    if (i >= 0) this.views.splice(i, 1);
  }

  // ---- pose -----------------------------------------------------------------------------------------------------

  /** Write the position of part `part` of the drawn (interpolated) pose into out[0..2]. */
  partPosition(part: number, out: { [i: number]: number }): void {
    const o = part * POSE_STRIDE;
    out[0] = this.frame[o]!; out[1] = this.frame[o + 1]!; out[2] = this.frame[o + 2]!;
  }

  // ---- sim hooks (called by RagdomSim) ----------------------------------------------------------------------------

  /** @internal */
  beforeStep(): void {
    const s = this.sustained;
    if (s) this.core.applyImpulse(s.part, [s.fx * FIXED_DT, s.fy * FIXED_DT, s.fz * FIXED_DT]);
    for (let i = 0; i < this.plugins.length; i++) this.plugins[i]!.beforeStep?.();
  }

  /**
   * @internal Before the last step of a frame: the pose now is the one `posePrev` must hold. With a single step in the
   * frame that is the previous result (`poseCurr`, no read needed); with several it is read from the backend.
   */
  capturePrev(single: boolean): void {
    if (single) this.posePrev.set(this.poseCurr);
    else this.readPose(this.posePrev);
  }

  /** @internal After the world step: injury, plugins, events, falls. */
  afterStep(): void {
    const d = this.director;
    let injuryEvents: readonly InjuryEvent[] = NO_EVENTS;
    if (d) { d.update(); injuryEvents = d.events; }
    for (let i = 0; i < injuryEvents.length; i++) this.forwardInjury(injuryEvents[i]!);
    for (let i = 0; i < this.plugins.length; i++) this.plugins[i]!.afterStep?.();
    const evs = this.core.behaviours.events;
    let lostNow = false;
    for (let i = 0; i < evs.length; i++) {
      const e = evs[i]!;
      if (e.type === 'balanceLost') { this.lost = true; lostNow = true; this.emit('balanceLost', { character: this, time: e.time }); }
      else if (e.type === 'balanceRecovered') { this.lost = false; this.emit('balanceRecovered', { character: this, time: e.time }); }
      else if ((e.type === 'step' || e.type === 'footDown') && e.data) {
        const x = e.data.x, z = e.data.z;
        if (typeof x === 'number' && typeof z === 'number') this.emit('footstep', { character: this, time: e.time, foot: e.data.foot === 'r' ? 'r' : 'l', x, z, kind: e.type });
      }
    }
    this.manageFalls(lostNow);
  }

  /** @internal Read the pose after the last step of a frame; flags a teleport (no interpolation across it). */
  captureCurr(): void {
    this.readPose(this.poseCurr);
    this.detectTeleport();
  }

  /** @internal Interpolate and refresh the views. */
  sample(alpha: number): void {
    if (this.snapNext) { this.frame.set(this.poseCurr); this.snapNext = false; }
    else lerpPoseFrame(this.posePrev, this.poseCurr, alpha, this.frame, this.rig.partCount);
    this.syncViews();
  }

  /** @internal */
  syncViews(): void {
    for (let i = 0; i < this.views.length; i++) this.views[i]!.update(this.frame, this);
  }

  /** Pelvis moved implausibly far between the two stored poses: show the newest one as is. */
  private detectTeleport(): void {
    const p = this.rig.pelvis * POSE_STRIDE, a = this.posePrev, b = this.poseCurr;
    const dx = b[p]! - a[p]!, dy = b[p + 1]! - a[p + 1]!, dz = b[p + 2]! - a[p + 2]!;
    if (dx * dx + dy * dy + dz * dz > TELEPORT_DISTANCE * TELEPORT_DISTANCE) this.snapNext = true;
  }

  /** Remove the character from the sim and the world; views are disposed too. */
  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    this.sim.detach(this);
    for (const p of this.plugins) p.dispose?.();
    this.plugins.length = 0;
    for (const v of [...this.views]) v.dispose();
    this.views.length = 0;
    this.director?.dispose();
    this.emitter.clear();
    this.world.removeCharacter(this.core);
  }

  // ---- internals ------------------------------------------------------------------------------------------------

  private readPose(out: Float32Array): void {
    this.world.backend.readPoses(this.core.bodies, out);
  }

  private startBase(): void {
    const o = this.options;
    const c = this.core;
    if (o.balance !== false) {
      c.behaviours.start(bodyBalanceB, this.tireOn ? TIRE_ON : {}, { priority: 0, fadeIn: 0 });
      const arms = o.arms ?? 'natural';
      if (arms !== 'off') c.behaviours.start(armsCounterbalance, { style: arms }, { priority: PRIORITY.upperBody, fadeIn: 0 });
    }
  }

  private startInjury(): void {
    const o = this.options.injury;
    if (o === false) { this.director = undefined; return; }
    const cfg = typeof o === 'object' ? o : {};
    const config: Partial<InjuryConfig> = { ...(cfg.config ?? {}), ...(cfg.timeScale !== undefined ? { timeScale: cfg.timeScale } : {}) };
    this.director = new InjuryDirector(this.core, { ...(cfg.director ?? {}), config, collapse: this.options.falls === 'old' ? 'limp' : 'falls' });
  }

  private forwardInjury(e: InjuryEvent): void {
    const t = e.time;
    switch (e.type) {
      case 'hit': this.emit('hit', { character: this, time: t, woundId: e.woundId, part: e.part, zone: e.zone, kind: e.kind, impulse: e.impulse, severity: e.severity }); break;
      case 'wound': this.emit('wound', { character: this, time: t, wound: e.wound }); break;
      case 'bleedStart': this.emit('bleedStart', { character: this, time: t, woundId: e.woundId, part: e.part, rate: e.rate }); break;
      case 'bleedStop': this.emit('bleedStop', { character: this, time: t, woundId: e.woundId, reason: e.reason }); break;
      case 'stageChanged': this.emit('stage', { character: this, time: t, from: e.from, to: e.to, bloodLoss: e.bloodLoss }); break;
      case 'unconscious': this.emit('unconscious', { character: this, time: t, cause: e.cause }); break;
      case 'conscious': this.emit('conscious', { character: this, time: t }); break;
      case 'dead': this.emit('death', { character: this, time: t, cause: e.cause, woundId: e.woundId }); break;
      default: break;
    }
  }

  /**
   * Once per step after the events. With an injury director the director owns going down (it starts bodyFall when sinking, on
   * balanceLost or on losing consciousness); this only follows its fall layer for the events. Without one (injury: false)
   * the character starts a plain fall itself at balanceLost: one owner per character, never two.
   */
  private manageFalls(lostNow: boolean): void {
    if (this.options.falls === 'old') return;
    if (this.fall?.handle.status === 'stopped') this.fall = undefined;
    const d = this.director;
    if (d) {
      const h = d.fall;
      if (!h) this.fall = undefined;
      else if (this.fall?.handle !== h) {
        this.fall = { handle: h, phase: 'falling' };
        this.emit('fallStart', { character: this, time: this.world.time, owner: 'injury' });
      }
    } else if (!this.fall && lostNow) {
      this.fall = { handle: startFall(this.core), phase: 'falling' };
      this.emit('fallStart', { character: this, time: this.world.time, owner: 'binding' });
    }
    const cur = this.fall;
    if (!cur) return;
    const evs = this.core.behaviours.events;
    for (let i = 0; i < evs.length; i++) {
      const e = evs[i]!;
      if (e.layer === cur.handle.id && (e.type === 'settling' || e.type === 'atRest') && cur.phase !== 'down') {
        cur.phase = 'down';
        this.emit('fallSettled', { character: this, time: e.time });
      }
    }
  }
}
