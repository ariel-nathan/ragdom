/**
 * bodyBalanceB stagger endings: staggerFatigue (legs weaker on every recovery step), the step budget (maxRecoverySteps /
 * maxRecoveryTime -> balanceLost 'stepBudget') and the hips-too-low give-up (hipsLow -> balanceLost 'hipsLow'), which must
 * not fire on a commanded sink. Official phase 2 scenarios through the bodyBalanceB substitution.
 */
import { describe, expect, it } from 'vitest';
import { runOfficial } from '../../integration/balance2/official.js';

const T = 60_000;

async function run(scenario: string, seed: number, params: Record<string, number | boolean>, sinkFrom = -1) {
  let lost = '', fatMax = 0, minH = 9, k = 0;
  const r = await runOfficial(scenario, seed, {
    params,
    onStep: (c, ctrl) => {
      k++;
      if (!ctrl) return;
      const st = c.behaviours as unknown as { events: { type: string; data: { reason?: string } }[]; layers: { behaviour: string; setParams(p: object): void }[] };
      for (const e of st.events) if (e.type === 'balanceLost' && !lost) lost = e.data.reason ?? '?';
      fatMax = Math.max(fatMax, ctrl.debug.fatigue);
      if (sinkFrom >= 0 && k === sinkFrom) st.layers.find((l) => l.behaviour === 'bodyBalanceB')!.setParams({ sink: 1 });
      const s = c.sensors, P = s.states[c.rig.pelvis * 13 + 1]!;
      minH = Math.min(minH, P - Math.min(s.footL.position[1]!, s.footR.position[1]!));
    },
  });
  return { recovered: !!r.analysis?.recovered, steps: r.analysis?.stepsEvents ?? 0, lost, fatMax, minH };
}

describe('bodyBalanceB stagger endings', () => {
  it('staggerFatigue: a 4-step stagger recovers at 0; at 0.3 the legs give within 7 steps (hipsLow)', async () => {
    for (const seed of [1, 2]) {
      const a = await run('push-090-75', seed, {});
      expect(a.recovered).toBe(true);
      expect(a.fatMax).toBe(0);
      const b = await run('push-090-75', seed, { staggerFatigue: 0.3, hipsLow: 0.8 });
      expect(b.recovered).toBe(false);
      expect(b.lost).toBe('hipsLow');
      expect(b.steps).toBeLessThanOrEqual(7);
      expect(b.fatMax).toBeGreaterThan(0.5);
    }
  }, T);

  it('staggerFatigue 0.15 keeps a short stagger', async () => {
    const r = await run('push-000-75', 1, { staggerFatigue: 0.15 });
    expect(r.recovered).toBe(true);
    expect(r.fatMax).toBeGreaterThan(0);
  }, T);

  it('step budget: maxRecoverySteps / maxRecoveryTime end the stagger with reason stepBudget', async () => {
    const a = await run('push-090-75', 1, { maxRecoverySteps: 2 });
    expect(a.lost).toBe('stepBudget');
    expect(a.recovered).toBe(false);
    const b = await run('push-090-75', 1, { maxRecoveryTime: 0.6 });
    expect(b.lost).toBe('stepBudget');
  }, T);

  it('hipsLow does not fire on a commanded sink', async () => {
    const r = await run('push-000-15', 1, { hipsLow: 0.9 }, 6);
    expect(r.lost).toBe('');
    expect(r.minH).toBeLessThan(0.86); // the sink did lower the pelvis
  }, T);
});
