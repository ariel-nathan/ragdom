/**
 * Scenario harness: scripted, headless, repeatable tests of character motion.
 * FROZEN CONTRACT — owned by the coordinator. Do not edit; propose changes in
 * your report instead.
 *
 * A scenario builds a world, scripts events over time and is judged by
 * metrics computed from the recording. Recordings can be replayed in the
 * sandbox viewer.
 */
import type { BodyView, Character, World } from '../world/types.js';
import type { Posture } from '../sensors/types.js';

/** Per-step scalar tracks sampled for character 0 unless a scenario says otherwise. */
export interface RecordingTracks {
  readonly comHeight: Float32Array;
  readonly comSpeed: Float32Array;
  readonly uprightness: Float32Array;
  readonly stabilityMargin: Float32Array;
  readonly maxPartSpeed: Float32Array;
  readonly maxJointSeparation: Float32Array;
  readonly maxLimitViolationDeg: Float32Array;
  readonly assistForce: Float32Array;
  readonly stepMs: Float32Array;
  /** Any further named tracks a scenario adds. */
  readonly extra: Readonly<Record<string, Float32Array>>;
}

export interface RecordedEvent {
  readonly step: number;
  readonly type: string;
  readonly source: string;
  readonly data?: Readonly<Record<string, number | string | boolean>>;
}

export interface Recording {
  readonly scenario: string;
  readonly seed: number;
  readonly dt: number;
  readonly steps: number;
  /** Bodies as they were at the start (scenarios must not add/remove bodies while recording). */
  readonly bodies: readonly BodyView[];
  /** steps × bodies.length × POSE_STRIDE floats. */
  readonly poses: Float32Array;
  /** Posture of character 0 at every step. */
  readonly posture: readonly Posture[];
  readonly tracks: RecordingTracks;
  readonly events: readonly RecordedEvent[];
  /** Free-form facts about the run (scenario parameters such as push strength, hit part, etc.). */
  readonly meta?: Readonly<Record<string, number | string | boolean>>;
}

export interface ScenarioContext {
  readonly world: World;
  /** Character 0 (scenarios spawn at least one). */
  readonly character: Character;
  readonly step: number;
  readonly time: number;
  /** Record an extra scalar for this step under `name`. */
  track(name: string, value: number): void;
  /** Add a marker to the recording's event list. */
  mark(type: string, data?: Readonly<Record<string, number | string | boolean>>): void;
}

export interface Check {
  readonly name: string;
  readonly pass: boolean;
  /** Measured value and the limit it was compared against, for the report. */
  readonly value: number;
  readonly limit: number;
  readonly unit: string;
  /** How the value was compared, e.g. "<=", ">=". */
  readonly op: '<=' | '>=' | '==' | '<' | '>';
}

export interface Scenario {
  readonly name: string;
  readonly description: string;
  /** Tags for filtering, e.g. "balance", "shot", "fall", "getup". */
  readonly tags: readonly string[];
  /** Seconds to simulate. */
  readonly duration: number;
  /** Build the world contents (ground, obstacles, characters, initial behaviours). */
  setup(world: World): void | Promise<void>;
  /** Called before every step: apply scripted pushes, hits, parameter changes. */
  onStep?(ctx: ScenarioContext): void;
  /** Judge the finished recording. */
  evaluate(recording: Recording): readonly Check[];
}

export interface ScenarioResult {
  readonly scenario: string;
  readonly seed: number;
  readonly pass: boolean;
  readonly checks: readonly Check[];
  readonly recording: Recording;
  /** Wall-clock milliseconds for the whole run. */
  readonly wallMs: number;
}

export interface RunOptions {
  /** Seeds to run each scenario with. Default [1]. */
  readonly seeds?: readonly number[];
  /** Keep full pose data in results (large). Default true. */
  readonly keepPoses?: boolean;
}

export type RunScenario = (scenario: Scenario, createWorld: (seed: number) => Promise<World>, options?: RunOptions) => Promise<ScenarioResult[]>;
