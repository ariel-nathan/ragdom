import { describe, expect, it } from 'vitest';
import { ALL_SCENARIOS, sanityChecks, at, between, flatGround, goLimp, limpCollapse, pushAt, rigRolesOf, runScenario, runSuite, spawnStanding, standStill, stepOfTime, stepScript } from '../../src/harness/index.js';
import type { Scenario, ScenarioContext } from '../../src/harness/index.js';
import { createFakeWorld } from './fakeWorld.js';
import { createToneController, holdTone, metaAt0, setMeta, trackOtherCharacters } from '../../src/harness/index.js';

const create = (seed: number) => createFakeWorld({ seed });

describe('sample scenarios against the FakeWorld', () => {
  it('are registered', () => {
    const names = ALL_SCENARIOS.map((s) => s.name);
    expect(names).toEqual(expect.arrayContaining(['stand-still', 'limp-collapse', 'pinned-hold', 'push-topple', 'two-characters-collide', 'impact-chest-20Ns-tone1', 'impact-foot_l-60Ns-tone0.3']));
    expect(ALL_SCENARIOS.filter((s) => s.tags.includes('phase1'))).toHaveLength(4 + 16 + 1);
    expect(ALL_SCENARIOS.every((s) => s.tags.includes('phase1') || s.tags.includes('phase2'))).toBe(true);
    expect(new Set(ALL_SCENARIOS.map((s) => s.name)).size).toBe(ALL_SCENARIOS.length);
  });

  it('stand-still passes for several seeds', async () => {
    const res = await runScenario(standStill, create, { seeds: [1, 2, 3] });
    for (const r of res) expect(r.checks.filter((c) => !c.pass), `seed ${r.seed}`).toEqual([]);
    expect(res[0]!.recording.steps).toBe(300);
    expect(rigRolesOf(res[0]!.recording)).toMatchObject({ footL: 'foot_l', footR: 'foot_r', pelvis: 'pelvis' });
  });

  it('limp-collapse passes for several seeds (lying at rest within 4 s)', async () => {
    const res = await runScenario(limpCollapse, create, { seeds: [1, 2, 3, 4] });
    for (const r of res) expect(r.checks.filter((c) => !c.pass), `seed ${r.seed}`).toEqual([]);
  });

  it('limp-collapse fails when the character is not limp (the check has teeth)', async () => {
    const stiff: Scenario = { ...limpCollapse, name: 'not-limp', setup: (w) => { flatGround(w); spawnStanding(w); } };
    const [r] = await runScenario(stiff, create);
    expect(r!.pass).toBe(false);
    expect(r!.checks.filter((c) => !c.pass).map((c) => c.name).join('|')).toMatch(/final posture/);
  });

  it('a big push makes the standing fake fall; a small one does not (scenario kit pushAt)', async () => {
    const mk = (z: number): Scenario => ({
      ...standStill,
      name: `push-${z}`,
      duration: 4,
      onStep: pushAt(0.5, 'spine_upper', [0, 0, z]),
      evaluate: () => [],
    });
    const [small] = await runScenario(mk(60), create);
    const [big] = await runScenario(mk(400), create);
    expect(small!.recording.posture[239]).toBe('upright');
    expect(big!.recording.posture[239]).toBe('prone');
    expect(big!.recording.events.find((e) => e.type === 'push')).toMatchObject({ step: 30, data: { part: 'spine_upper', magnitude: 400, z: 400 } });
  });

  it('every registered scenario runs to completion against the fake (pass/fail of physics aside)', async () => {
    // The fake uses the full humanoid rig, so every scenario (phase 1 and the phase 2 suite against the real balancer) runs.
    const runnable = ALL_SCENARIOS;
    const res = await runSuite(runnable, create, { seeds: [1] });
    expect(res).toHaveLength(runnable.length);
    for (const r of res) expect(r.checks.filter((c) => /^(scenario|evaluate|recorder|world.dispose) error/.test(c.name)), r.scenario).toEqual([]);
  }, 30_000); // 1.2 s alone; the 5 s default is exceeded when other suites load the machine
  it('stand-still and limp-collapse run as a suite', async () => {
    const res = await runSuite([standStill, limpCollapse], create, { seeds: [1, 2] });
    expect(res).toHaveLength(4);
    expect(res.every((r) => r.pass)).toBe(true);
  });
});

describe('scenario kit', () => {
  const fakeCtx = (step: number): ScenarioContext => ({ step, time: step / 60 }) as ScenarioContext;
  it('at fires exactly once at the right step; between covers [t0, t1)', () => {
    const fired: number[] = [];
    const a = at(1, (c) => fired.push(c.step));
    const b = between(0.5, 1, (c) => fired.push(-c.step));
    for (let s = 0; s < 120; s++) {
      a(fakeCtx(s));
      b(fakeCtx(s));
    }
    expect(fired.filter((x) => x > 0)).toEqual([60]);
    const bs = fired.filter((x) => x < 0).map((x) => -x);
    expect(bs[0]).toBe(30);
    expect(bs[bs.length - 1]).toBe(59);
    expect(bs).toHaveLength(30);
    expect(stepOfTime(2)).toBe(120);
  });
  it('stepScript runs actions in order and is reusable across runs', () => {
    const log: string[] = [];
    const s = stepScript(() => log.push('a'), at(0, () => log.push('b')));
    s(fakeCtx(0));
    s(fakeCtx(0));
    expect(log).toEqual(['a', 'b', 'a', 'b']);
  });
  it('goLimp (library relax) drives the blended tone to 0; holdTone sets a constant tone', async () => {
    const w = await createFakeWorld();
    const c = spawnStanding(w);
    goLimp(c);
    w.step();
    expect(Math.max(...Array.from(c.control.tone))).toBe(0);
    const w2 = await createFakeWorld();
    const c2 = spawnStanding(w2);
    holdTone(c2, 0.3);
    w2.step();
    expect(c2.control.tone[0]).toBeCloseTo(0.3);
    const tc = createToneController(1);
    tc.tone = 0.5;
    expect(tc.tone).toBe(0.5);
  });
  it('setMeta goes through ctx.mark and ends up in Recording.meta, not in events', async () => {
    const s: Scenario = { ...standStill, name: 'meta', duration: 0.2, onStep: stepScript(metaAt0({ a: 1, b: 'x' }), (ctx) => ctx.step === 3 && setMeta(ctx, { c: true })) };
    const [r] = await runScenario(s, create);
    expect(r!.recording.meta).toEqual({ a: 1, b: 'x', c: true });
    expect(r!.recording.events.some((e) => e.type === 'meta')).toBe(false);
  });
  it('trackOtherCharacters + sanityChecks cover a second character', async () => {
    const s: Scenario = { ...standStill, name: 'two', duration: 0.3, setup: (w) => { flatGround(w); spawnStanding(w); spawnStanding(w, { position: [1, 0, 0] }); }, onStep: trackOtherCharacters, evaluate: (rec) => sanityChecks(rec) };
    const [r] = await runScenario(s, create);
    expect(Object.keys(r!.recording.tracks.extra)).toContain('c1.maxJointSeparation');
    expect(r!.checks.filter((c) => c.name.startsWith('sanity[c1]'))).toHaveLength(3);
  });
  it('flatGround puts the top surface at the requested height', async () => {
    const w = await createFakeWorld();
    flatGround(w, { height: 0.2 });
    const view = w.bodyViews[0]!;
    expect(view.role).toBe('static');
    const poses = w.readPoses();
    expect(poses[1]! + (view.shape.kind === 'box' ? view.shape.halfExtents[1] : 0)).toBeCloseTo(0.2);
  });
});
