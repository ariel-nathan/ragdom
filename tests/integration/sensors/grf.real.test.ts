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
    expect(s.copNeMaxMm, 'CoP vs Newton–Euler').toBeLessThan(1);
    expect(s.copRawNeMeanMm, 'unclamped CoP vs Newton–Euler').toBeLessThan(1);
    expect(s.copComMeanMm, 'CoP vs plain COM projection (passive sway included)').toBeLessThan(10);
    expect(s.forceStepNoise).toBeLessThan(5);
    expect(s.copNoiseMm).toBeLessThan(1);
    expect(s.copMarginMin).toBeGreaterThan(0);
  }, TIMEOUT);

  it('10° slope: normal reaction = M·g·cos θ within 1 %, CoP matches Newton–Euler', async () => {
    const s = await G.slope(10);
    expect(s.wfErrMean).toBeLessThan(0.01);
    expect(s.copNeMeanMm).toBeLessThan(1);
  }, TIMEOUT);

  it('platform at 1 and 2 m/s: Σ = M·g; CoP within 2 mm of Newton–Euler (contact points at the end-of-step pose)', async () => {
    for (const v of [1, 2]) {
      const s = await G.platform(v);
      expect(s.wfErrMean, `${v} m/s`).toBeLessThan(0.01);
      expect(s.copNeMeanMm, `${v} m/s`).toBeLessThan(2);
      expect(s.copNeMaxMm, `${v} m/s`).toBeLessThan(5);
      expect(s.copMarginMin, `${v} m/s: CoP inside the support polygon`).toBeGreaterThan(0);
    }
  }, TIMEOUT);

  it('leaning sideways via the spine: the CoP moves with the COM; matches Newton–Euler within ~1.5 cm', async () => {
    for (const [lab, lat] of [['left', 5], ['right', -5]] as const) {
      const r = await G.lean(lab, 0, lat);
      expect(Math.sign(r.copShift[0]), `${lab}: x shift sign`).toBe(Math.sign(r.comShift[0]));
      expect(r.angleDeg).toBeLessThan(15);
      expect(r.copNeMm).toBeLessThan(5);
      expect(r.wfErr).toBeLessThan(0.01);
    }
    const f = await G.lean('forward', 8, 0);
    expect(f.copShift[1], 'forward: CoP moves toward the toes').toBeGreaterThan(10);
    expect(f.copNeMm).toBeLessThan(5);
  }, TIMEOUT);

  it('one-foot stance (leg lifted): lifted foot 0, CoP = Newton–Euler within 5 mm (raw 2 mm), vertical force within 1 %', async () => {
    const r = await G.oneFootLift();
    expect(r.frames).toBeGreaterThan(10);
    expect(r.liftedForceMax).toBe(0);
    expect(r.stanceShareMin).toBeCloseTo(1, 9);
    expect(r.netVsStanceCopMm).toBeLessThan(1e-6);
    expect(r.stanceCopMarginMin, 'reported CoP is representable (inside the sole)').toBeGreaterThanOrEqual(-1e-9);
    expect(r.copNeMeanMm).toBeLessThan(5);
    expect(r.copRawNeMeanMm).toBeLessThan(2);
    expect(r.wfDynErrMean, '|F − (M(a+g) − D)| / M·g').toBeLessThan(0.01);
  }, TIMEOUT);

  it('0.3 m drop: force appears at touchdown, peak > M·g, landing impulse = momentum change within 5 %', async () => {
    const r = await G.drop(0.3);
    expect(r.airborneWf).toBe(0);
    expect(Math.abs(r.firstForceT - r.analyticT)).toBeLessThan(1 / 60);
    expect(r.peakWf).toBeGreaterThan(2);
    expect(r.peakT - r.firstForceT).toBeLessThanOrEqual(2 / 60 + 1e-9);
    expect(Math.abs(r.impulseNs / r.momentumNs - 1)).toBeLessThan(0.01);
    expect(Math.abs(r.wholeRunRel), 'whole-run momentum residual').toBeLessThan(0.01);
    expect(Math.abs(r.settledWf - 1)).toBeLessThan(0.01);
  }, TIMEOUT);

  it('upward pelvis impulse: the feet unload (weightFraction < 0.1 within 3 frames) and reload; momentum balances', async () => {
    const r = await G.unweight(40);
    expect(Math.abs(r.before - 1)).toBeLessThan(0.02);
    expect(r.min).toBeLessThan(0.1);
    expect(r.profile.slice(0, 3).some((x) => x < 0.1)).toBe(true);
    expect(Math.abs(r.residualNs)).toBeLessThan(0.1);
  }, TIMEOUT);

  it('resting on other parts (supine, prone, hands and knees): Σ normal = M·g within 2 %, carried by the touching parts', async () => {
    for (const k of ['supine', 'prone', 'allFours'] as const) {
      const r = await G.resting(k);
      expect(r.posture, k).toBe(k);
      expect(Math.abs(r.wfMean - 1), k).toBeLessThan(0.02);
      expect(r.wfErrMax, k).toBeLessThan(0.02);
    }
    const a = await G.resting('allFours');
    for (const p of ['hand_l', 'hand_r', 'shin_l', 'shin_r']) expect(a.shares[p] ?? 0, p).toBeGreaterThan(0.03);
    const s = await G.resting('supine');
    expect(s.shares.pelvis ?? 0).toBeGreaterThan(0.2);
  }, TIMEOUT * 2);
});
