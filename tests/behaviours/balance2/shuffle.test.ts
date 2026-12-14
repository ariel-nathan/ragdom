/**
 * bodyBalanceB liveliness (shuffle param): now and then a small voluntary weight-shift step while standing undisturbed. Each is a
 * step + footDown pair of a few centimetres; no balanceLost / balanceRecovered; seeded (same seed, same steps); 0 = none.
 */
import { describe, expect, it } from 'vitest';
import { runOfficial } from '../../integration/balance2/official.js';

const T = 60_000;

type St = { events: { type: string; data?: { reason?: string; foot?: string; length?: number } }[]; layers: { behaviour: string; setParams(p: object): void }[] };

async function stand(seed: number, params: Record<string, number>) {
  let k = 0, steps = 0, downs = 0, recov = 0, lost = 0, maxLen = 0;
  const trace: string[] = [];
  // (values are collected and checked after the run: an exception inside onStep would be swallowed by the harness)
  await runOfficial('stand-quiet-30s', seed, {
    onStep: (c, ctrl) => {
      k++;
      if (!ctrl) return;
      const st = c.behaviours as unknown as St, lay = st.layers.find((l) => l.behaviour === 'bodyBalanceB')!;
      if (k === 30) lay.setParams(params);
      for (const e of st.events) {
        if (e.type === 'step') { steps++; maxLen = Math.max(maxLen, e.data?.length ?? 0); trace.push(`${k} step ${e.data?.foot}`); }
        if (e.type === 'footDown') { downs++; trace.push(`${k} down ${e.data?.foot}`); }
        if (e.type === 'balanceRecovered') recov++;
        if (e.type === 'balanceLost') lost++;
      }
    },
  });
  return { steps, downs, recov, lost, maxLen, trace: trace.join(',') };
}

describe('bodyBalanceB shuffle (liveliness steps)', () => {
  it('takes occasional small steps while standing, without losing or "recovering" balance', async () => {
    const r = await stand(1, { shuffle: 1 });
    expect(r.steps).toBeGreaterThanOrEqual(2);
    // (a step still in the air when the 30 s run ends has no footDown yet)
    expect(r.downs).toBeGreaterThanOrEqual(r.steps - 1);
    expect(r.downs).toBeLessThanOrEqual(r.steps);
    expect(r.maxLen).toBeLessThan(0.1);
    expect(r.lost).toBe(0);
    expect(r.recov).toBe(0);
  }, T);

  it('is seeded: the same seed repeats the same steps, another seed differs', async () => {
    const a = await stand(2, { shuffle: 1 }), b = await stand(2, { shuffle: 1 }), c = await stand(3, { shuffle: 1 });
    expect(a.trace).toBe(b.trace);
    expect(a.trace.length).toBeGreaterThan(0);
    expect(c.trace).not.toBe(a.trace);
  }, T);

  it('off (default): no steps while standing', async () => {
    const r = await stand(1, {});
    expect(r.steps).toBe(0);
    expect(r.recov).toBe(0);
  }, T);
});
