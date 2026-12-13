import { describe, expect, it } from 'vitest';
import { createStepPlan, createStepPlanInput, planFoothold, type StepPlanInput } from '../../../src/behaviours/library/balance2/planner.js';

/** Standing with the right foot as stance at (−0.09, 0), heading +z (left = +x), left foot swinging. */
function input(xix: number, xiz: number): StepPlanInput {
  const p = createStepPlanInput(0.045, 0.13);
  const r = p.stance;
  r.cx = -0.09; r.cz = 0.03; r.fx = 0; r.fz = 1;
  p.sx = -0.09; p.sz = 0.03;
  p.xix = xix; p.xiz = xiz;
  p.omega = 3.2; p.T = 0.3; p.hfx = 0; p.hfz = 1; p.side = 1;
  p.speed = 0; p.weakness = 1;
  return p;
}

describe('balance B planner: planFoothold', () => {
  it('a capture point inside the stance sole gives a step to the minimum width beside it', () => {
    const p = input(-0.09, 0.03), out = createStepPlan();
    planFoothold(p, out);
    // the left (+x) foot lands at least minWidth to the left, not ahead
    expect(out.x - p.sx).toBeGreaterThanOrEqual(p.minWidth - 1e-9);
    expect(Math.abs(out.z - p.sz)).toBeLessThan(0.05);
  });

  it('extrapolates the capture point to touchdown and lands beyond it (overshoot)', () => {
    const p = input(-0.02, 0.35), out = createStepPlan();
    planFoothold(p, out);
    // COP held at the toe margin, ξ diverges away from it over T·tdFrac + delay
    const e = Math.exp(p.omega * (p.T * p.tdFrac + p.delay));
    expect(out.tdz).toBeCloseTo(out.copz + (p.xiz - out.copz) * e, 9);
    expect(out.copz).toBeCloseTo(0.03 + 0.13 - p.copMargin, 9);
    expect(out.z).toBeGreaterThan(out.tdz);
    expect(out.shortfall).toBeLessThan(1e-9);
  });

  it('longer swing time plans a longer step', () => {
    const p = input(-0.05, 0.25), a = createStepPlan(), b = createStepPlan();
    p.T = 0.25; planFoothold(p, a);
    p.T = 0.4; planFoothold(p, b);
    expect(b.z).toBeGreaterThan(a.z);
  });

  it('respects the reach limit and reports the shortfall', () => {
    const p = input(-0.09, 1.5), out = createStepPlan();
    planFoothold(p, out);
    // along the heading the reach is clamped; across, the minimum width wins over the reach (no crossing)
    expect(out.z - p.sz).toBeLessThanOrEqual(p.maxStepLength + 1e-9);
    expect(Math.hypot(out.x - p.sx, out.z - p.sz)).toBeLessThanOrEqual(Math.hypot(p.maxStepLength, p.minWidth) + 1e-9);
    expect(out.shortfall).toBeGreaterThan(0.5);
  });

  it('a weaker body reaches less far', () => {
    const p = input(-0.09, 1.5), a = createStepPlan(), b = createStepPlan();
    planFoothold(p, a);
    p.weakness = 0.5; planFoothold(p, b);
    expect(Math.hypot(b.x - p.sx, b.z - p.sz)).toBeLessThan(Math.hypot(a.x - p.sx, a.z - p.sz));
  });

  it('never crosses: a capture point on the stance side still lands the swing foot minWidth to its own side', () => {
    const p = input(-0.6, 0.03), out = createStepPlan();
    planFoothold(p, out);
    expect(out.x - p.sx).toBeGreaterThanOrEqual(p.minWidth - 1e-9);
    // and the mirrored case for the right foot
    const q = input(0.6, 0.03);
    q.side = -1; q.sx = 0.09; q.stance.cx = 0.09;
    planFoothold(q, out);
    expect(q.sx - out.x).toBeGreaterThanOrEqual(q.minWidth - 1e-9);
  });

  it('backward steps are limited to 0.7 of the reach', () => {
    const p = input(-0.09, -1.5), out = createStepPlan();
    planFoothold(p, out);
    expect(p.sz - out.z).toBeLessThanOrEqual(0.7 * p.maxStepLength + 1e-9);
  });
});
