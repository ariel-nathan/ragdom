/**
 * Scenario runner: builds a world per seed, scripts it, records it, judges it.
 * A scenario that throws becomes a failed result (the error is a failing Check);
 * the world is always disposed.
 */
import { FIXED_DT } from '../core/types.js';
import type { Character, World } from '../world/types.js';
import { Recorder } from './recorder.js';
import type { Check, RecordedEvent, Recording, RunOptions, RunScenario, Scenario, ScenarioContext, ScenarioResult } from './types.js';

export interface HarnessRunOptions extends RunOptions {
  /** Call `character.diagnostics()` every N steps (hold-last in between). Default 1. */
  readonly diagnosticsEvery?: number;
}

export interface SuiteOptions extends HarnessRunOptions {
  /** Keep scenarios having ANY of these tags. */
  readonly tags?: readonly string[];
  /** Keep scenarios whose name matches ANY pattern: substring (case-insensitive) or `/regex/flags`. */
  readonly names?: readonly string[];
  /** Stop after the first failing result. */
  readonly bail?: boolean;
  /** Progress callback, called after each result. */
  readonly onResult?: (result: ScenarioResult) => void;
}

function errorCheck(what: string, err: unknown): Check {
  const msg = err instanceof Error ? err.message : String(err);
  return { name: `${what}: ${msg.replace(/\s+/g, ' ').slice(0, 300)}`, pass: false, value: Number.NaN, limit: 0, unit: '', op: '==' };
}

function emptyRecording(scenario: string, seed: number): Recording {
  return Object.freeze({
    scenario,
    seed,
    dt: FIXED_DT,
    steps: 0,
    bodies: [],
    poses: new Float32Array(0),
    posture: [],
    tracks: {
      comHeight: new Float32Array(0),
      comSpeed: new Float32Array(0),
      uprightness: new Float32Array(0),
      stabilityMargin: new Float32Array(0),
      maxPartSpeed: new Float32Array(0),
      maxJointSeparation: new Float32Array(0),
      maxLimitViolationDeg: new Float32Array(0),
      assistForce: new Float32Array(0),
      stepMs: new Float32Array(0),
      extra: {},
    },
    events: [] as RecordedEvent[],
  });
}

class RunContext implements ScenarioContext {
  step = 0;
  time = 0;
  constructor(readonly world: World, private readonly recorder: Recorder) {}
  get character(): Character {
    const c = this.world.characters[0];
    if (!c) throw new Error('character 0 no longer exists');
    return c;
  }
  readonly track = (name: string, value: number): void => this.recorder.track(name, value);
  readonly mark = (type: string, data?: Readonly<Record<string, number | string | boolean>>): void => this.recorder.mark(type, data);
}

/** A scenario may also sample sensors after the step (the `Scenario` type itself only has `onStep`, before it). */
export interface AfterStepScenario extends Scenario {
  onAfterStep?(ctx: ScenarioContext): void;
}

async function runOne(scenario: Scenario, createWorld: (seed: number) => Promise<World>, seed: number, options: HarnessRunOptions): Promise<ScenarioResult> {
  const t0 = performance.now();
  const errors: Check[] = [];
  let world: World | undefined;
  let recorder: Recorder | undefined;
  let recording: Recording | undefined;
  const steps = Math.max(0, Math.round(scenario.duration / FIXED_DT));
  try {
    world = await createWorld(seed);
    await scenario.setup(world);
    if (world.characters.length === 0) throw new Error('scenario.setup did not spawn a character');
    recorder = new Recorder(world, {
      scenario: scenario.name,
      seed,
      dt: FIXED_DT,
      expectedSteps: steps + 1,
      diagnosticsEvery: options.diagnosticsEvery ?? 1,
      keepPoses: options.keepPoses ?? true,
    });
    const ctx = new RunContext(world, recorder);
    for (let i = 0; i < steps; i++) {
      ctx.step = i;
      ctx.time = world.time;
      scenario.onStep?.(ctx);
      world.step();
      // Sensor-derived tracks are written HERE (after the step, before capture files them under sample i), so they read the same frame as the
      // recorder's own standard tracks: every sensor track then lags the poses by the same single frame.
      (scenario as AfterStepScenario).onAfterStep?.(ctx);
      recorder.capture();
    }
  } catch (err) {
    errors.push(errorCheck('scenario error', err));
  }
  try {
    if (recorder) recording = recorder.finish();
  } catch (err) {
    errors.push(errorCheck('recorder error', err));
  }
  const rec = recording ?? emptyRecording(scenario.name, seed);
  let checks: readonly Check[] = [];
  if (recording && errors.length === 0) {
    try {
      checks = scenario.evaluate(rec);
    } catch (err) {
      errors.push(errorCheck('evaluate error', err));
    }
  }
  try {
    world?.dispose();
  } catch (err) {
    errors.push(errorCheck('world.dispose error', err));
  }
  const all = [...errors, ...checks];
  return { scenario: scenario.name, seed, pass: all.every((c) => c.pass), checks: all, recording: rec, wallMs: performance.now() - t0 };
}

/** Run one scenario for every seed (default [1]); one result per seed. */
export const runScenario = async (
  scenario: Scenario,
  createWorld: (seed: number) => Promise<World>,
  options: HarnessRunOptions = {},
): Promise<ScenarioResult[]> => {
  const out: ScenarioResult[] = [];
  for (const seed of options.seeds ?? [1]) out.push(await runOne(scenario, createWorld, seed, options));
  return out;
};
// Compile-time proof that the richer signature still satisfies the frozen contract.
export const _runScenarioMatchesContract: RunScenario = runScenario;

function nameMatcher(pattern: string): (name: string) => boolean {
  const m = /^\/(.*)\/([a-z]*)$/.exec(pattern);
  if (m) {
    const re = new RegExp(m[1]!, m[2]);
    return (name) => re.test(name);
  }
  const needle = pattern.toLowerCase();
  return (name) => name.toLowerCase().includes(needle);
}

/** Apply tag / name filters. */
export function filterScenarios(scenarios: readonly Scenario[], options: Pick<SuiteOptions, 'tags' | 'names'> = {}): Scenario[] {
  const matchers = (options.names ?? []).map(nameMatcher);
  return scenarios.filter((s) => {
    if (options.tags && options.tags.length > 0 && !options.tags.some((t) => s.tags.includes(t))) return false;
    if (matchers.length > 0 && !matchers.some((m) => m(s.name))) return false;
    return true;
  });
}

/** Scenarios carrying one of these tags run with the first seed only (they vary by their own index instead). */
export const SINGLE_SEED_TAGS: readonly string[] = ['random'];

/** The (scenario, seed) pairs a suite run executes, in order. */
export function planRuns(scenarios: readonly Scenario[], seeds: readonly number[]): { readonly scenario: Scenario; readonly seed: number }[] {
  const out: { scenario: Scenario; seed: number }[] = [];
  for (const scenario of scenarios) {
    const single = scenario.tags.some((t) => SINGLE_SEED_TAGS.includes(t));
    for (const seed of single ? seeds.slice(0, 1) : seeds) out.push({ scenario, seed });
  }
  return out;
}

/** Run many scenarios (filtered), sequentially; returns every result. */
export async function runSuite(
  scenarios: readonly Scenario[],
  createWorld: (seed: number) => Promise<World>,
  options: SuiteOptions = {},
): Promise<ScenarioResult[]> {
  const selected = filterScenarios(scenarios, options);
  const results: ScenarioResult[] = [];
  for (const { scenario, seed } of planRuns(selected, options.seeds ?? [1])) {
    const [r] = await runScenario(scenario, createWorld, { ...options, seeds: [seed] });
    if (!r) continue;
    results.push(r);
    options.onResult?.(r);
    if (options.bail && !r.pass) break;
  }
  return results;
}
