import { describe, expect, it } from 'vitest';
import { GRIP_DEFAULTS, GripBudget, predictReleaseTime } from '../../src/hands/grip.js';

const DT = 1 / 60;
/** Steps a constant load until the grip breaks (or maxT); returns the break time (s) or Infinity, and asserts the
 *  invariant: on every surviving step the judged load is within the capacity. */
function holdUntilBreak(g: GripBudget, load: number, maxT = 200): number {
  g.attach();
  for (let i = 1; i <= Math.round(maxT / DT); i++) {
    const broke = g.stepAttached(load, DT);
    if (broke) return i * DT;
    expect(g.load).toBeLessThanOrEqual(g.capacity + 1e-9);
  }
  return Infinity;
}

describe('GripBudget', () => {
  it('releases a constant load at the closed-form time (within the 50 ms filter)', () => {
    for (const [S, T, L] of [[600, 40, 400], [880, 5, 590], [500, 10, 100], [700, 20, 650]] as const) {
      const g = new GripBudget({ strength: S, endurance: T });
      const t = holdUntilBreak(g, L);
      const want = predictReleaseTime(g.params, L);
      expect(Math.abs(t - want), `S ${S} T ${T} L ${L}`).toBeLessThan(0.06 + 0.002 * want);
    }
  });

  it('a load above the strength breaks within the filter time; a zero load never breaks', () => {
    const g = new GripBudget({ strength: 500 });
    const t = holdUntilBreak(g, 1000);
    expect(t).toBeLessThan(0.1);
    expect(predictReleaseTime(g.params, 1000)).toBe(0);
    expect(holdUntilBreak(new GripBudget(), 0, 30)).toBe(Infinity);
    expect(predictReleaseTime(GRIP_DEFAULTS, 0)).toBe(Infinity);
  });

  it('a single spike is filtered: the judged load is the low-passed force', () => {
    const g = new GripBudget({ strength: 600, filter: 0.05 });
    g.attach();
    for (let i = 0; i < 30; i++) g.stepAttached(300, DT);
    // one step of 2x the strength (the 50 ms filter passes 28 % of it in a 60 Hz step)
    expect(g.stepAttached(1200, DT)).toBe(false);
    expect(g.peakRaw).toBe(1200);
    expect(g.load).toBeLessThan(g.capacity);
    expect(g.peakLoad).toBeLessThan(600);
  });

  it('condition scales the capacity and shortens the hold as predicted', () => {
    const fresh = new GripBudget({ strength: 600, endurance: 20 });
    const hurt = new GripBudget({ strength: 600, endurance: 20 });
    hurt.condition = 0.6;
    expect(hurt.capacity).toBeCloseTo(0.6 * fresh.capacity, 9);
    const tf = holdUntilBreak(fresh, 300), th = holdUntilBreak(hurt, 300);
    expect(th).toBeLessThan(tf);
    expect(Math.abs(th - predictReleaseTime(hurt.params, 300, 0.6))).toBeLessThan(0.08);
    // a condition below u breaks at once
    const weak = new GripBudget({ strength: 600 });
    weak.condition = 0.4;
    expect(holdUntilBreak(weak, 300)).toBeLessThan(0.15);
    expect(predictReleaseTime(weak.params, 300, 0.4)).toBe(0);
  });

  it('fatigue accumulates under load and recovers when free, and the prediction accounts for it', () => {
    const g = new GripBudget({ strength: 600, endurance: 10, recovery: 5 });
    g.attach();
    for (let i = 0; i < 120; i++) g.stepAttached(300, DT);
    const f1 = g.fatigue;
    expect(f1).toBeGreaterThan(0.08);
    expect(f1).toBeLessThan(0.11);
    for (let i = 0; i < 300; i++) g.stepFree(DT);
    expect(g.fatigue).toBeCloseTo(f1 * Math.exp(-5 / 5), 3);
    const f0 = g.fatigue;
    const want = predictReleaseTime(g.params, 300, 1, f0);
    const t = holdUntilBreak(g, 300);
    expect(Math.abs(t - want)).toBeLessThan(0.08);
  });

  it('bookkeeping: mean load, held time, min margin; reset clears fatigue', () => {
    const g = new GripBudget({ strength: 600, endurance: 40, filter: 0 });
    g.attach();
    for (let i = 0; i < 60; i++) g.stepAttached(200, DT);
    expect(g.heldTime).toBeCloseTo(1, 9);
    expect(g.meanLoad()).toBeCloseTo(200, 6);
    expect(g.minMargin).toBeGreaterThan(0);
    expect(g.minMargin).toBeLessThan(400);
    g.reset();
    expect(g.fatigue).toBe(0);
    expect(g.heldTime).toBe(0);
  });

  it('is deterministic (pure arithmetic)', () => {
    const a = new GripBudget({ strength: 650 }), b = new GripBudget({ strength: 650 });
    a.attach(); b.attach();
    for (let i = 0; i < 500; i++) { const f = 300 + 200 * Math.sin(i * 0.1); a.stepAttached(f, DT); b.stepAttached(f, DT); }
    expect(a.fatigue).toBe(b.fatigue);
    expect(a.load).toBe(b.load);
  });
});
