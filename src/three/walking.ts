/**
 * Animated walking and get-up as opt-in plugins of a RagdomCharacter. They live in their own module so a game that does
 * not use them does not bundle the baked animation clips (about 140 kB of source).
 *
 *   const walker = enableWalking(hero);       // animation poses the body; a hit hands it to physics, it blends back
 *   enableGetUp(hero, { walker });            // a fallen body that has come to rest gets up
 *   walker.walk(1.4);                         // m/s along the walk heading; walker.stop(); walker.turn(Math.PI / 8)
 *
 * Both reproduce the playground's wiring (sandbox LiveSession): the walker is enabled after half a second of standing,
 * comes back to animation after a fall once a balance has stood quietly for 1.5 s, and the injury director slows a
 * wounded walker and hands it to physics when it is too weak. Needs the standard stack (balance on, injury director).
 */
import { FIXED_DT } from '../core/types.js';
import { bodyBalanceB } from '../behaviours/library/balance2/index.js';
import { AnimatedLocomotion, createClipGait } from '../behaviours/library/locomotion/animated/index.js';
import type { AnimatedLocomotionOptions, AnimMode } from '../behaviours/library/locomotion/animated/index.js';
import { AnimatedGetUp } from '../behaviours/library/getup/index.js';
import type { AnimatedGetUpOptions } from '../behaviours/library/getup/index.js';
import type { RagdomCharacter, RagdomPlugin } from './character.js';

export interface WalkingOptions {
  /** Pose source: 'clip' (default: baked Quaternius clips fitted to the rig) or 'procedural' (the library's stand-in gait). */
  readonly gait?: 'clip' | 'procedural';
  /** Seconds of standing before animation takes over after a spawn or reset. Default 0.5. */
  readonly startDelay?: number;
  /** Seconds a balance must have stood quietly after a fall before animation resumes. Default 1.5. */
  readonly resumeAfter?: number;
  /** Extra options for AnimatedLocomotion (handleFalls is always false: the injury director owns falls). */
  readonly locomotion?: Omit<AnimatedLocomotionOptions, 'handleFalls'>;
}

export class RagdomWalker implements RagdomPlugin {
  /** The core controller (modes, params, playClip ...). Replaced on reset: do not keep a reference across resets. */
  loco!: AnimatedLocomotion;
  private heading = 0;
  private speed = 0;
  private t0 = 0;
  private fallenFor = 0;
  private readonly startDelay: number;
  private readonly resumeAfter: number;

  constructor(readonly character: RagdomCharacter, private readonly options: WalkingOptions = {}) {
    this.startDelay = options.startDelay ?? 0.5;
    this.resumeAfter = options.resumeAfter ?? 1.5;
    this.create();
  }

  /** off / animated / blending / physical / fallen. */
  get mode(): AnimMode { return this.loco.mode; }
  /** The commanded speed (m/s). */
  get commandedSpeed(): number { return this.speed; }
  /** The walk heading (rad; 0 = +Z, positive toward +X). */
  get walkHeading(): number { return this.heading; }

  /** Walk along the walk heading at `speed` m/s (0 = stop). Optionally set the heading first. */
  walk(speed: number, heading?: number): void {
    if (heading !== undefined) this.heading = heading;
    this.speed = speed;
    this.loco.setVelocity(Math.sin(this.heading) * speed, Math.cos(this.heading) * speed);
    this.loco.setFacing(this.heading);
  }

  stop(): void { this.walk(0); }

  /** Turn the walk heading by `dh` rad (positive toward +X, the character's left when facing +Z). */
  turn(dh: number): void {
    this.heading += dh;
    this.walk(this.speed);
  }

  beforeReset(): void { this.loco.dispose(); } // bodies dynamic again before the reset

  reset(): void { this.create(); }

  dispose(): void { this.loco.dispose(); }

  afterStep(): void {
    const w = this.loco, c = this.character, core = c.core;
    if (w.mode === 'off' && c.time - this.t0 > this.startDelay) w.enable();
    if (w.mode === 'fallen') {
      const standing = core.behaviours.layers.some((l) => l.status === 'running' && l.behaviour === bodyBalanceB.id)
        && !core.sensors.airborne && core.sensors.footL.contact && core.sensors.footR.contact;
      this.fallenFor = standing ? this.fallenFor + FIXED_DT : 0;
      if (this.fallenFor > this.resumeAfter) { w.resumeAnimation(); this.fallenFor = 0; }
    }
    w.update();
    for (let i = 0; i < w.events.length; i++) {
      const e = w.events[i]!;
      if (e.type === 'takeover') c.emit('walkTakeover', { character: c, time: e.time, reason: e.reason, part: e.part });
      else if (e.type === 'animated') c.emit('walkResumed', { character: c, time: e.time });
    }
  }

  private create(): void {
    const c = this.character;
    const rig = c.rig;
    this.loco = new AnimatedLocomotion(c.world, c.core, {
      ...(this.options.locomotion ?? {}),
      handleFalls: false,
      ...(this.options.gait === 'procedural' || this.options.locomotion?.source ? {} : { source: createClipGait(rig) }),
    });
    c.director?.setLocomotion(this.loco);
    this.heading = Number.isFinite(c.core.sensors.heading) ? c.core.sensors.heading : 0;
    this.speed = 0;
    this.fallenFor = 0;
    this.t0 = c.time;
  }
}

/** Make a character walk with animation (physics takes over on a hit). Returns the walker to command. */
export function enableWalking(character: RagdomCharacter, options: WalkingOptions = {}): RagdomWalker {
  const w = new RagdomWalker(character, options);
  character.use(w);
  return w;
}

export interface GetUpOptions extends Omit<AnimatedGetUpOptions, 'anim' | 'condition' | 'handleFalls'> {
  /** The character's walker: the get-up then ends in the walk animation. Without it the get-up ends on the balance. */
  readonly walker?: RagdomWalker;
}

export class RagdomGetUp implements RagdomPlugin {
  /** The core get-up controller. Replaced on reset. */
  getUp!: AnimatedGetUp;

  constructor(readonly character: RagdomCharacter, private readonly options: GetUpOptions = {}) {
    this.create();
  }

  beforeReset(): void { this.getUp.disable(); this.getUp.dispose(); }
  reset(): void { this.create(); }
  dispose(): void { this.getUp.disable(); this.getUp.dispose(); }

  afterStep(): void {
    const g = this.getUp, c = this.character;
    g.update();
    for (let i = 0; i < g.events.length; i++) {
      const e = g.events[i]!;
      const detail: Record<string, string | number | boolean> = {};
      for (const k of Object.keys(e)) if (k !== 'type' && k !== 'time') detail[k] = e[k]!;
      c.emit('getUp', { character: c, time: e.time, phase: e.type, detail });
    }
  }

  private create(): void {
    const c = this.character;
    const d = c.director;
    const { walker, ...rest } = this.options;
    this.getUp = new AnimatedGetUp(c.world, c.core, {
      ...rest,
      ...(walker ? { anim: walker.loco } : {}),
      handleFalls: !d,
      // unconscious, too weak, dead or downed by blood loss: stays down
      condition: () => (d ? { consciousness: d.consciousness, strength: d.strength, dying: d.stage === 'dead', bleeding: d.stage === 'downed' } : {}),
    });
  }
}

/** A fallen character that has come to rest gets up (the clip matching how it lies). Enable walking first when both are wanted. */
export function enableGetUp(character: RagdomCharacter, options: GetUpOptions = {}): RagdomGetUp {
  const g = new RagdomGetUp(character, options);
  character.use(g);
  return g;
}
