/**
 * RagdomSim: the world, a fixed-step accumulator and the characters of a game scene.
 *
 *   const sim = await RagdomSim.create({ seed: 1 });
 *   const hero = sim.spawn({ position: [0, 0, 0] });
 *   // every rendered frame:
 *   sim.update(frameSeconds);        // runs 0..n fixed steps, then hands each character its interpolated pose
 *
 * The step order per fixed step is the one of the playground: pre-step hooks (sustained forces, walking commands),
 * `world.step()`, post-step hooks (injury director, walking, get-up, events, falls). Everything random draws from the
 * world's seed; the same seed and the same inputs per step give the same simulation whatever the frame rate.
 *
 * Engine-agnostic (no Three.js import).
 */
import { createWorld } from '../world/index.js';
import type { Character, World, WorldOptions, SpawnOptions } from '../world/types.js';
import { createHumanoid } from '../rig/variants.js';
import { RagdomCharacter } from './character.js';
import type { SpawnCharacterOptions } from './character.js';
import { RagdomEmitter } from './events.js';
import type { RagdomEventMap, RagdomEventType, RagdomListener } from './events.js';
import { FixedStepper } from './interpolate.js';
import type { FixedStepperOptions } from './interpolate.js';

export interface RagdomSimOptions extends FixedStepperOptions {
  /** Seed of the world's randomness (used when the sim creates the world). Default 1. */
  readonly seed?: number;
  /** Options passed to `createWorld` (substeps, quality policy, muscles ...). `seed` above wins. */
  readonly world?: WorldOptions;
}

export class RagdomSim {
  readonly world: World;
  readonly stepper: FixedStepper;
  /** Fixed steps run so far through `update` / `step`. */
  steps = 0;
  private readonly list: RagdomCharacter[] = [];
  private readonly emitter = new RagdomEmitter();
  private driverChar: RagdomCharacter | undefined;
  private ownsWorld = false;
  private disposed = false;

  /** Wrap an existing world. The sim does not dispose a world it did not create. */
  constructor(world: World, options: FixedStepperOptions = {}) {
    this.world = world;
    this.stepper = new FixedStepper(options);
  }

  /** Create a world (Jolt, loaded on first use) and a sim around it. */
  static async create(options: RagdomSimOptions = {}): Promise<RagdomSim> {
    const world = await createWorld({ ...(options.world ?? {}), seed: options.seed ?? options.world?.seed ?? 1 });
    const sim = new RagdomSim(world, options);
    sim.ownsWorld = true;
    return sim;
  }

  /** The characters, in spawn order. Do not mutate. */
  get characters(): readonly RagdomCharacter[] { return this.list; }
  /** The character whose `update(dt)` steps the sim (the first one that was spawned and is alive). */
  get driver(): RagdomCharacter | undefined { return this.driverChar; }
  /** Where the render time lies between the last two steps, 0..1. */
  get alpha(): number { return this.stepper.alpha; }
  /** Simulation time (s). */
  get time(): number { return this.world.time; }

  /** Spawn a character standing at `options.position` and start its standard behaviours. */
  spawn(options: SpawnCharacterOptions = {}): RagdomCharacter {
    this.checkAlive();
    const definition = options.definition ?? (options.spineSegments === 4 ? createHumanoid({ spineSegments: 4 }) : undefined);
    const spawn: SpawnOptions = {
      ...(definition ? { definition } : {}),
      ...(options.position ? { position: options.position } : {}),
      ...(options.heading !== undefined ? { heading: options.heading } : {}),
    };
    const core = this.world.spawnCharacter(spawn);
    const ch = new RagdomCharacter(this, core, options);
    this.list.push(ch);
    this.driverChar ??= ch;
    return ch;
  }

  /** The binding character wrapping a core character (what `world.partOf` returns), or undefined. */
  characterOf(core: Character): RagdomCharacter | undefined {
    for (let i = 0; i < this.list.length; i++) if (this.list[i]!.core === core) return this.list[i];
    return undefined;
  }

  /** @internal Called by `RagdomCharacter.dispose`. */
  detach(ch: RagdomCharacter): void {
    const i = this.list.indexOf(ch);
    if (i >= 0) this.list.splice(i, 1);
    if (this.driverChar === ch) this.driverChar = this.list[0];
  }

  /** @internal */
  emitFrom<K extends RagdomEventType>(type: K, event: RagdomEventMap[K]): void {
    this.emitter.emit(type, event);
  }

  /** Listen to an event type of every character of the sim. */
  on<K extends RagdomEventType>(type: K, listener: RagdomListener<K>): () => void { return this.emitter.on(type, listener); }
  once<K extends RagdomEventType>(type: K, listener: RagdomListener<K>): () => void { return this.emitter.once(type, listener); }
  off<K extends RagdomEventType>(type: K, listener: RagdomListener<K>): void { this.emitter.off(type, listener); }

  /**
   * One render frame of `frameDt` seconds: run the fixed steps that fit, then pose every character's views at the
   * interpolated state. Returns the number of steps run (0 on a frame shorter than a step).
   */
  update(frameDt: number): number {
    this.checkAlive();
    const n = this.stepper.advance(frameDt);
    const chars = this.list;
    for (let i = 0; i < n; i++) {
      const last = i === n - 1;
      for (let c = 0; c < chars.length; c++) chars[c]!.beforeStep();
      if (last) for (let c = 0; c < chars.length; c++) chars[c]!.capturePrev(n === 1);
      this.world.step();
      this.steps++;
      for (let c = 0; c < chars.length; c++) chars[c]!.afterStep();
    }
    if (n > 0) for (let c = 0; c < chars.length; c++) chars[c]!.captureCurr();
    const alpha = this.stepper.alpha;
    for (let c = 0; c < chars.length; c++) chars[c]!.sample(alpha);
    return n;
  }

  /**
   * Run exactly one fixed step, outside the accumulator (tests, tools, replays). The drawn pose is the new state
   * (alpha 1). Mixing `step` and `update` is allowed but `update`'s leftover time is not touched.
   */
  step(): void {
    this.checkAlive();
    const chars = this.list;
    for (let c = 0; c < chars.length; c++) chars[c]!.beforeStep();
    for (let c = 0; c < chars.length; c++) chars[c]!.capturePrev(true);
    this.world.step();
    this.steps++;
    for (let c = 0; c < chars.length; c++) chars[c]!.afterStep();
    for (let c = 0; c < chars.length; c++) chars[c]!.captureCurr();
    for (let c = 0; c < chars.length; c++) chars[c]!.sample(1);
  }

  /** Dispose the characters (and the world, if the sim created it). */
  dispose(): void {
    if (this.disposed) return;
    for (const c of [...this.list]) c.dispose();
    this.emitter.clear();
    this.disposed = true;
    if (this.ownsWorld) this.world.dispose();
  }

  private checkAlive(): void {
    if (this.disposed) throw new Error('RagdomSim: disposed');
  }
}
