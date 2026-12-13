import { describe, expect, it } from 'vitest';
import { expectAtLeast, flatGround, runScenario, runSuite, spawnStanding, filterScenarios, sanityChecks } from '../../src/harness/index.js';
import type { Scenario } from '../../src/harness/index.js';
import type { World } from '../../src/world/types.js';
import { FakeWorld, createFakeWorld } from './fakeWorld.js';

const base: Scenario = {
  name: 'base',
  description: 'd',
  tags: ['a'],
  duration: 0.5,
  setup(w) {
    flatGround(w);
    spawnStanding(w);
  },
  evaluate: (rec) => [expectAtLeast('steps', rec.steps, 30, 'steps'), ...sanityChecks(rec)],
};

describe('runScenario', () => {
  it('runs one result per seed, with that seed in the world and recording', async () => {
    const seen: number[] = [];
    const res = await runScenario(base, (seed) => {
      seen.push(seed);
      return createFakeWorld({ seed });
    }, { seeds: [4, 5, 6] });
    expect(seen).toEqual([4, 5, 6]);
    expect(res.map((r) => r.seed)).toEqual([4, 5, 6]);
    expect(res.every((r) => r.pass)).toBe(true);
    expect(res[0]!.recording.steps).toBe(30);
    expect(res[0]!.recording.seed).toBe(4);
    expect(res[0]!.wallMs).toBeGreaterThanOrEqual(0);
  });

  it('defaults to seed 1 and is deterministic for a given seed', async () => {
    const a = await runScenario(base, (s) => createFakeWorld({ seed: s }));
    const b = await runScenario(base, (s) => createFakeWorld({ seed: s }));
    expect(a).toHaveLength(1);
    expect(a[0]!.seed).toBe(1);
    expect(Buffer.from(a[0]!.recording.poses.buffer).equals(Buffer.from(b[0]!.recording.poses.buffer))).toBe(true);
  });

  it('calls onStep before each step with increasing step/time and supports track/mark', async () => {
    const calls: [number, number, number][] = [];
    const s: Scenario = {
      ...base,
      onStep(ctx) {
        calls.push([ctx.step, ctx.time, ctx.world.stepCount]);
        ctx.track('probe', ctx.step * 2);
        if (ctx.step === 3) ctx.mark('m', { a: 1 });
      },
    };
    const [r] = await runScenario(s, (seed) => createFakeWorld({ seed }));
    expect(calls).toHaveLength(30);
    expect(calls[0]).toEqual([0, 0, 0]);
    expect(calls[10]![0]).toBe(10);
    expect(calls[10]![1]).toBeCloseTo(10 / 60);
    expect(calls[10]![2]).toBe(10); // before the step
    expect(r!.recording.tracks.extra.probe![7]).toBe(14);
    expect(r!.recording.events.find((e) => e.type === 'm')?.step).toBe(3);
  });

  it('turns a throwing onStep into a failed result, keeps the partial recording and disposes the world', async () => {
    let created: FakeWorld | undefined;
    const s: Scenario = { ...base, onStep: (ctx) => { if (ctx.step === 5) throw new Error('boom in onStep'); } };
    const [r] = await runScenario(s, async (seed) => (created = await createFakeWorld({ seed })));
    expect(r!.pass).toBe(false);
    expect(r!.checks[0]!.pass).toBe(false);
    expect(r!.checks[0]!.name).toContain('boom in onStep');
    expect(r!.recording.steps).toBe(5);
    expect(created!.disposeCount).toBe(1);
  });

  it('captures failures in setup, evaluate, world.step and world creation', async () => {
    const mk = (over: Partial<Scenario>): Scenario => ({ ...base, ...over });
    let w1: FakeWorld | undefined;
    const [setupFail] = await runScenario(mk({ setup: () => { throw new Error('bad setup'); } }), async (s) => (w1 = await createFakeWorld({ seed: s })));
    expect(setupFail!.pass).toBe(false);
    expect(setupFail!.checks[0]!.name).toContain('bad setup');
    expect(setupFail!.recording.steps).toBe(0);
    expect(w1!.disposeCount).toBe(1);

    const [asyncSetupFail] = await runScenario(mk({ setup: async () => { throw new Error('async setup'); } }), (s) => createFakeWorld({ seed: s }));
    expect(asyncSetupFail!.checks[0]!.name).toContain('async setup');

    const [noChar] = await runScenario(mk({ setup: () => {} }), (s) => createFakeWorld({ seed: s }));
    expect(noChar!.checks[0]!.name).toContain('did not spawn a character');

    let w2: FakeWorld | undefined;
    const [evalFail] = await runScenario(mk({ evaluate: () => { throw new Error('bad eval'); } }), async (s) => (w2 = await createFakeWorld({ seed: s })));
    expect(evalFail!.checks[0]!.name).toContain('bad eval');
    expect(evalFail!.recording.steps).toBe(30);
    expect(w2!.disposeCount).toBe(1);

    const [stepFail] = await runScenario(base, (s) => createFakeWorld({ seed: s, throwAtStep: 7 }));
    expect(stepFail!.pass).toBe(false);
    expect(stepFail!.checks[0]!.name).toContain('injected failure');
    expect(stepFail!.recording.steps).toBe(7);

    const [createFail] = await runScenario(base, () => Promise.reject(new Error('no world')));
    expect(createFail!.pass).toBe(false);
    expect(createFail!.checks[0]!.name).toContain('no world');
  });

  it('reports bodies added mid-run as a recorder error', async () => {
    const s: Scenario = { ...base, onStep: (ctx) => { if (ctx.step === 2) ctx.world.addProp({ shape: { kind: 'sphere', radius: 0.1 }, mass: 1 }); } };
    const [r] = await runScenario(s, (seed) => createFakeWorld({ seed }));
    expect(r!.pass).toBe(false);
    expect(r!.checks[0]!.name).toContain('bodies changed while recording');
  });

  it('a failing dispose becomes a failing check but does not crash', async () => {
    const [r] = await runScenario(base, (seed) => createFakeWorld({ seed, throwOnDispose: true }));
    expect(r!.pass).toBe(false);
    expect(r!.checks.some((c) => c.name.includes('world.dispose'))).toBe(true);
  });

  it('keepPoses=false drops pose data but keeps tracks', async () => {
    const [r] = await runScenario(base, (seed) => createFakeWorld({ seed }), { keepPoses: false });
    expect(r!.recording.poses.length).toBe(0);
    expect(r!.recording.tracks.comHeight.length).toBe(30);
    expect(r!.checks.find((c) => c.name.includes('lowest body'))?.pass).toBe(true);
  });

  it('sampling diagnostics less often still records every step', async () => {
    let w: FakeWorld | undefined;
    const [r] = await runScenario(base, async (seed) => (w = await createFakeWorld({ seed })), { diagnosticsEvery: 10 });
    expect(w!.fakeCharacters[0]!.diagnosticsCalls).toBe(3);
    expect(r!.recording.steps).toBe(30);
  });
});

describe('runSuite and filters', () => {
  const mk = (name: string, tags: string[], pass = true): Scenario => ({
    ...base,
    name,
    tags,
    duration: 0.1,
    evaluate: () => [expectAtLeast('c', pass ? 1 : 0, 1)],
  });
  const all = [mk('balance-push-small', ['balance']), mk('balance-push-big', ['balance', 'push'], false), mk('fall-high', ['fall']), mk('getup-prone', ['getup'])];
  const create = (seed: number): Promise<World> => createFakeWorld({ seed });

  it('filters by tag (any-of) and name (substring, case-insensitive, regex)', () => {
    expect(filterScenarios(all, { tags: ['fall', 'getup'] }).map((s) => s.name)).toEqual(['fall-high', 'getup-prone']);
    expect(filterScenarios(all, { names: ['PUSH'] }).map((s) => s.name)).toEqual(['balance-push-small', 'balance-push-big']);
    expect(filterScenarios(all, { names: ['/^get/'] }).map((s) => s.name)).toEqual(['getup-prone']);
    expect(filterScenarios(all, { tags: ['balance'], names: ['big'] }).map((s) => s.name)).toEqual(['balance-push-big']);
    expect(filterScenarios(all, {})).toHaveLength(4);
  });

  it('runs every scenario x seed and reports each result', async () => {
    const seen: string[] = [];
    const res = await runSuite(all, create, { seeds: [1, 2], onResult: (r) => seen.push(`${r.scenario}#${r.seed}`) });
    expect(res).toHaveLength(8);
    expect(seen[0]).toBe('balance-push-small#1');
    expect(res.filter((r) => !r.pass).map((r) => r.scenario)).toEqual(['balance-push-big', 'balance-push-big']);
  });

  it('applies filters and bails after the first failure', async () => {
    expect((await runSuite(all, create, { tags: ['balance'] })).map((r) => r.scenario)).toEqual(['balance-push-small', 'balance-push-big']);
    const bailed = await runSuite(all, create, { seeds: [1, 2], bail: true });
    expect(bailed.map((r) => `${r.scenario}#${r.seed}`)).toEqual(['balance-push-small#1', 'balance-push-small#2', 'balance-push-big#1']);
  });
});
