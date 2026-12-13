import { describe, expect, it } from 'vitest';
import { createStepPlan, createStepPlanInput, planFoothold, REACH_TABLE, reachLimit, type StepPlanInput } from '../../../src/behaviours/library/balance2/planner.js';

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

describe('balance B planner: reach model and step sequences', () => {
  it('reachLimit interpolates the table and scales with strength', () => {
    const f = reachLimit(0, 1, 0.3, 1), l = reachLimit(1, 0, 0.3, 1), b = reachLimit(0, -1, 0.3, 1);
    expect(f).toBeCloseTo(REACH_TABLE[1]!, 9);
    expect(l).toBeCloseTo(REACH_TABLE[2 * 3 + 1]!, 9);
    expect(b).toBeCloseTo(REACH_TABLE[4 * 3 + 1]!, 9);
    expect(reachLimit(0, 1, 0.3, 0.5)).toBeCloseTo(0.8 * f, 9);
  });

  it('caps the step from the lift-off point to the reach model, without crossing', () => {
    const p = input(-0.02, 0.6), out = createStepPlan();
    p.wx = 0.09; p.wz = 0.03; p.Tswing = 0.27;
    planFoothold(p, out);
    expect(Math.hypot(out.x - p.wx, out.z - p.wz)).toBeLessThanOrEqual(reachLimit(0, 1, 0.27, 1) + 1e-9);
    expect(out.x - p.sx).toBeGreaterThanOrEqual(p.minWidth - 1e-9);
    expect(out.shortfall).toBeGreaterThan(0);
  });

  /**
   * LIP stepping simulation with the planner: COP held where the planner holds it, the foot lands where planned
   * after T seconds, feet alternate. Returns the number of steps until the capture point is within 3 cm of the
   * new stance sole (captured), or −1 after maxSteps.
   */
  function stepsToCapture(xiz0: number, xix0: number, T: number, maxSteps: number, crossMax = 0): number {
    const p = input(xix0, xiz0), out = createStepPlan();
    p.crossMax = crossMax;
    let sx = -0.09, sz = 0.03, wx = 0.09, wz = 0.03, side = 1, xix = xix0, xiz = xiz0;
    for (let n = 1; n <= maxSteps; n++) {
      p.sx = sx; p.sz = sz; p.stance.cx = sx; p.stance.cz = sz; p.wx = wx; p.wz = wz; p.side = side;
      p.xix = xix; p.xiz = xiz; p.T = T; p.Tswing = T + 0.05; p.tdFrac = 1; p.delay = 0;
      planFoothold(p, out);
      xix = out.tdx; xiz = out.tdz;
      wx = sx; wz = sz; sx = out.x; sz = out.z; side = -side;
      const ex = Math.max(0, Math.abs(xix - sx) - 0.045), ez = Math.max(0, Math.abs(xiz - sz) - 0.13);
      if (Math.hypot(ex, ez) < 0.03) return n;
    }
    return -1;
  }

  it('a capture point beyond one achievable step is caught by a sequence of achievable steps', () => {
    expect(stepsToCapture(0.25, -0.05, 0.25, 6)).toBe(1);
    const n = stepsToCapture(0.45, -0.05, 0.22, 6);
    expect(n).toBeGreaterThan(1);
    expect(n).toBeLessThanOrEqual(3);
    // sideways past the stance foot: the left (swing) foot may not cross the right (stance) foot, it steps in
    // beside it and gains nothing, then the capture point is beyond one step of the right foot: lost ...
    expect(stepsToCapture(0.03, -0.3, 0.22, 6)).toBe(-1);
    // ... unless the left foot may cross in front of the right one, then the right foot steps out
    const m = stepsToCapture(0.03, -0.3, 0.22, 6, 0.25);
    expect(m).toBeGreaterThan(1);
    expect(m).toBeLessThanOrEqual(3);
    // one achievable step is enough: no crossover is planned
    const p = input(0.25, 0.03), out = createStepPlan();
    p.crossMax = 0.25; p.wx = 0.09; p.wz = 0.03; p.Tswing = 0.27;
    planFoothold(p, out);
    expect(out.cross).toBe(0);
  });

  it('a crossover lands beyond the stance foot and ahead of it', () => {
    // right foot swings (side −1) while the capture point runs out past the left stance foot
    const p = input(0.35, 0.05), out = createStepPlan();
    p.side = -1; p.sx = 0.09; p.stance.cx = 0.09; p.wx = -0.09; p.wz = 0.03; p.crossMax = 0.25; p.T = 0.22;
    planFoothold(p, out);
    expect(out.cross).toBe(1);
    expect(out.x).toBeGreaterThan(p.sx + 0.02);
    expect(out.z - p.sz).toBeGreaterThanOrEqual(p.crossLon - 1e-9);
    p.crossMax = 0;
    planFoothold(p, out);
    expect(out.cross).toBe(0);
    expect(p.sx - out.x).toBeGreaterThanOrEqual(p.minWidth - 1e-9);
  });

  it('beyond N-step capturability the sequence diverges', () => {
    expect(stepsToCapture(1.2, -0.05, 0.22, 6)).toBe(-1);
  });

  it('reports capturability of the reach-capped step sequence (notCapturable for the give-up logic)', () => {
    const plan = (xiz: number, capSteps: number) => {
      const p = input(-0.05, xiz), out = createStepPlan();
      p.wx = 0.09; p.wz = 0.03; p.T = 0.22; p.Tswing = 0.27; p.tdFrac = 1; p.delay = 0; p.capSteps = capSteps; p.capT = 0.22;
      planFoothold(p, out);
      return out;
    };
    // off: never "not capturable"
    expect(plan(1.2, 0).notCapturable).toBe(0);
    expect(plan(1.2, 0).capSteps).toBe(0);
    // one step is enough
    const a = plan(0.25, 3);
    expect(a.notCapturable).toBe(0);
    expect(a.capSteps).toBe(1);
    // beyond one step, caught by the sequence: agrees with the stepping simulation above
    const b = plan(0.45, 6);
    expect(b.notCapturable).toBe(0);
    expect(b.capSteps).toBeGreaterThan(1);
    expect(b.capSteps).toBe(stepsToCapture(0.45, -0.05, 0.22, 6));
    // beyond any sequence of reach-capped steps
    const c = plan(1.2, 3);
    expect(c.notCapturable).toBe(1);
    expect(c.capSteps).toBe(0);
    // the plan itself (the one achievable step) is unchanged by the test
    const d = plan(1.2, 0);
    expect(c.x).toBe(d.x); expect(c.z).toBe(d.z);
  });
});
