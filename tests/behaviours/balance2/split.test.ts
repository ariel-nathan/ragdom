/**
 * bodyBalanceB commanded split (splitFoot params): the named foot steps by the offset, lands on its toes and the split is held
 * (no closing step) until released; releasing brings the heel down and recentres the stance.
 */
import { describe, expect, it } from 'vitest';
import { runOfficial } from '../../integration/balance2/official.js';

const T = 60_000;

type St = { events: { type: string; data?: { reason?: string } }[]; layers: { behaviour: string; setParams(p: object): void }[] };

async function split(scenario: string, base: Record<string, number>, cmd: Record<string, number>, at: number, check: number, release = -1) {
  let k = 0, land = -1, extra = 0, lost = '', fore = NaN, heel = NaN, foreEnd = NaN, heelEnd = NaN;
  // (values are collected and checked after the run: an exception inside onStep would be swallowed by the harness)
  await runOfficial(scenario, 1, {
    onStep: (c, ctrl) => {
      k++;
      if (!ctrl) return;
      const st = c.behaviours as unknown as St, lay = st.layers.find((l) => l.behaviour === 'bodyBalanceB')!;
      if (k === 30 && Object.keys(base).length) lay.setParams(base);
      if (k === at) lay.setParams(cmd);
      if (k === release) lay.setParams({ splitFoot: 0 });
      for (const e of st.events) {
        if (e.type === 'balanceLost' && !lost) lost = e.data?.reason ?? '?';
        if (e.type === 'footDown' && k > at && (release < 0 || k < release)) { if (land < 0) land = k; else extra++; }
      }
      const s = c.sensors, h = s.heading, fx = Math.sin(h), fz = Math.cos(h);
      const f = (s.footR.position[0]! - s.footL.position[0]!) * fx + (s.footR.position[2]! - s.footL.position[2]!) * fz;
      if (land > 0 && k === land + check) { fore = f; heel = ctrl.debug.heel[1]!; }
      foreEnd = f; heelEnd = ctrl.debug.heel[1]!;
    },
  });
  return { land, extra, lost, fore, heel, foreEnd, heelEnd };
}

describe('bodyBalanceB commanded split', () => {
  it('right foot 0.3 m back on its toes: held 3 s at full strength and at strength 0.5', async () => {
    for (const base of [{}, { strength: 0.5 }] as Record<string, number>[]) {
      const r = await split('stand-quiet-30s', base, { splitFoot: 2, splitForward: -0.3, splitToes: 0.5, splitDuration: 0.4 }, 180, 180);
      expect(r.land).toBeGreaterThan(0);
      expect(r.lost).toBe('');
      expect(r.extra).toBe(0);
      expect(r.fore).toBeLessThan(-0.24);
      expect(r.fore).toBeGreaterThan(-0.36);
      expect(r.heel).toBeGreaterThan(0.4); // still on its toes
    }
  }, 2 * T);

  it('released: the heel comes down and the stance is recentred', async () => {
    const r = await split('stand-quiet-30s', {}, { splitFoot: 2, splitForward: -0.3, splitToes: 0.5, splitDuration: 0.4 }, 180, 120, 480);
    expect(r.extra).toBe(0);
    expect(r.fore).toBeLessThan(-0.24);
    expect(r.lost).toBe('');
    expect(r.heelEnd).toBeLessThan(0.01);
    // (the closing step brings the left foot back beside the right one, within the ±0.25 m fore-aft of a normal closing step)
    expect(Math.abs(r.foreEnd)).toBeLessThan(0.25);
  }, T);
});
