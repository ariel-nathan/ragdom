/** Ground reaction / centre of pressure on real physics (see grfScenarios.ts). */
import { describe, expect, it } from 'vitest';
import * as G from './grfScenarios.js';

const TIMEOUT = 120_000;

describe('ground reaction force and centre of pressure (real physics)', () => {
  it('standing: Σ = M·g ± 1 %, feet sum = total, CoP under the COM (statics) within 1 cm, low noise', async () => {
    const s = await G.standing();
    expect(s.wfErrMax).toBeLessThan(0.01);
    expect(s.feetSumErr).toBeLessThan(1e-6);
    expect(s.copPredMaxMm, 'CoP vs com − h·a/g').toBeLessThan(10);
    expect(s.copNeMaxMm, 'CoP vs Newton–Euler').toBeLessThan(5);
    expect(s.copComMeanMm, 'CoP vs plain COM projection (passive sway included)').toBeLessThan(10);
    expect(s.forceStepNoise).toBeLessThan(5);
    expect(s.copNoiseMm).toBeLessThan(1);
    expect(s.copMarginMin).toBeGreaterThan(0);
  }, TIMEOUT);

  it('10° slope: normal reaction = M·g·cos θ within 1 %, CoP matches Newton–Euler', async () => {
    const s = await G.slope(10);
    expect(s.wfErrMean).toBeLessThan(0.01);
    expect(s.copNeMeanMm).toBeLessThan(5);
  }, TIMEOUT);

  it('platform at 1 m/s: Σ = M·g; CoP within 2 cm of the prediction (contact points lag ≈ v·dt/2)', async () => {
    const s = await G.platform();
    expect(s.wfErrMean).toBeLessThan(0.01);
    expect(s.copNeMeanMm).toBeLessThan(20);
  }, TIMEOUT);

  it('leaning sideways via the spine: the CoP moves with the COM; matches Newton–Euler within ~1.5 cm', async () => {
    for (const [lab, lat] of [['left', 5], ['right', -5]] as const) {
      const r = await G.lean(lab, 0, lat);
      expect(Math.sign(r.copShift[0]), `${lab}: x shift sign`).toBe(Math.sign(r.comShift[0]));
      expect(r.angleDeg).toBeLessThan(15);
      expect(r.copNeMm).toBeLessThan(15);
      expect(r.wfErr).toBeLessThan(0.01);
    }
    const f = await G.lean('forward', 8, 0);
    expect(f.copShift[1], 'forward: CoP moves toward the toes').toBeGreaterThan(10);
    expect(f.copNeMm).toBeLessThan(15);
  }, TIMEOUT);

  it('one-foot stance (leg lifted): the lifted foot carries 0, net CoP = stance-foot CoP inside its sole', async () => {
    const r = await G.oneFootLift();
    expect(r.frames).toBeGreaterThan(10);
    expect(r.liftedForceMax).toBe(0);
    expect(r.stanceShareMin).toBeCloseTo(1, 9);
    expect(r.netVsStanceCopMm).toBeLessThan(1e-6);
    expect(r.stanceCopMarginMin).toBeGreaterThanOrEqual(0);
  }, TIMEOUT);

  it('0.3 m drop: force appears at touchdown, peak > M·g, landing impulse = momentum change within 5 %', async () => {
    const r = await G.drop(0.3);
    expect(r.airborneWf).toBe(0);
    expect(Math.abs(r.firstForceT - r.analyticT)).toBeLessThan(1 / 60);
    expect(r.peakWf).toBeGreaterThan(2);
    expect(r.peakT - r.firstForceT).toBeLessThanOrEqual(2 / 60 + 1e-9);
    expect(Math.abs(r.impulseNs / r.momentumNs - 1)).toBeLessThan(0.05);
    expect(Math.abs(r.settledWf - 1)).toBeLessThan(0.01);
  }, TIMEOUT);

  it('upward pelvis impulse: the feet unload (weightFraction < 0.1 within 3 frames) and reload; momentum balances', async () => {
    const r = await G.unweight(40);
    expect(Math.abs(r.before - 1)).toBeLessThan(0.02);
    expect(r.min).toBeLessThan(0.1);
    expect(r.profile.slice(0, 3).some((x) => x < 0.1)).toBe(true);
    expect(Math.abs(r.residualNs)).toBeLessThan(0.2 * r.impulse);
  }, TIMEOUT);
});
