/**
 * bodyBalanceB single-support stance (liftLeg param): the weight moves over the other foot, the named foot is lifted and held in the
 * air (never stepped on); 0 sets it down. A shove the stance foot cannot hold ends it with balanceLost 'singleSupport'.
 */
import { describe, expect, it } from 'vitest';
import { runOfficial } from '../../integration/balance2/official.js';

const T = 60_000;

type St = { events: { type: string; data?: { reason?: string; foot?: string } }[]; layers: { behaviour: string; setParams(p: object): void }[] };

async function lift(foot: 1 | 2, base: Record<string, number>, release: number, push = 0) {
  let k = 0, up = -1, downs = 0, recov = 0, lost = '', clrMin = Infinity, clrEnd = NaN, other = 0;
  const at = 120, name = foot === 1 ? 'l' : 'r';
  // (values are collected and checked after the run: an exception inside onStep would be swallowed by the harness)
  await runOfficial('stand-quiet-30s', 1, {
    onStep: (c, ctrl) => {
      k++;
      if (!ctrl || k > release + 240) return;
      const st = c.behaviours as unknown as St, lay = st.layers.find((l) => l.behaviour === 'bodyBalanceB')!;
      if (k === 30 && Object.keys(base).length) lay.setParams(base);
      if (k === at) lay.setParams({ liftLeg: foot });
      if (k === release) lay.setParams({ liftLeg: 0 });
      const s = c.sensors, F = foot === 1 ? s.footL : s.footR;
      if (push > 0 && up > 0 && k === up + 30) {
        const h = s.heading, out = foot === 1 ? 1 : -1;
        // toward the lifted side (away from the stance foot)
        (c as unknown as { applyImpulse(p: string, j: number[]): void }).applyImpulse('pelvis', [Math.cos(h) * out * push, 0, -Math.sin(h) * out * push]);
      }
      for (const e of st.events) {
        if (e.type === 'balanceLost' && !lost) lost = e.data?.reason ?? '?';
        if (e.type === 'balanceRecovered') recov++;
        // (feet coming down in the fall after balanceLost are not steps)
        if (e.type === 'footDown' && k > at && !lost) { if (e.data?.foot === name) downs++; else other++; }
      }
      if (up < 0 && k > at && F.clearance! > 0.02) up = k;
      if (up > 0 && k >= up + 20 && k < release) clrMin = Math.min(clrMin, F.clearance!);
      clrEnd = F.clearance!;
    },
  });
  return { up, downs, recov, other, lost, clrMin, clrEnd };
}

describe('bodyBalanceB single-support stance', () => {
  it('left foot lifted and held 1.5 s at full strength and at strength 0.5, then set down', async () => {
    for (const base of [{}, { strength: 0.5 }] as Record<string, number>[]) {
      const r = await lift(1, base, 120 + 45 + 90);
      expect(r.up).toBeGreaterThan(0);
      expect(r.up).toBeLessThan(120 + 60); // the shift and lift take under 1 s
      expect(r.clrMin).toBeGreaterThan(0.035); // held up
      expect(r.lost).toBe('');
      expect(r.other).toBe(0); // the stance foot never stepped
      expect(r.downs).toBe(1); // set down once, after the release
      expect(r.recov).toBe(0); // lifting and setting down is no disturbance: no balanceRecovered without a balanceLost
      expect(r.clrEnd).toBeLessThan(0.01);
    }
  }, 2 * T);

  it('right foot, shoved toward the lifted side: never stepped on, balanceLost singleSupport', async () => {
    const r = await lift(2, {}, 600, 25);
    expect(r.up).toBeGreaterThan(0);
    expect(r.downs).toBe(0);
    expect(r.other).toBe(0);
    expect(r.lost).toBe('singleSupport');
  }, T);
});
