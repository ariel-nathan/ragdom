import { describe, expect, it } from 'vitest';
import { analyseFall, fallChecks } from '../../src/harness/scenarios/phase3/judge.js';
import { FALL } from '../../src/harness/scenarios/phase3/targets.js';
import { directionGroup, parseName } from '../../src/harness/scenarios/phase3/report.js';
import { makeRecording } from './helpers.js';

const DT = 1 / 60;
const fallAt = (step: number, cause = 'balanceLost') => [{ step, type: 'fallStart', source: 'harness', data: { cause } }];

describe('phase 3 judge', () => {
  it('a hand-over without a COM drop is not a fall', () => {
    const rec = makeRecording({ steps: 120, dt: DT, events: fallAt(10, 'direct'), tracks: { comHeight: () => 0.95 } });
    const a = analyseFall(rec);
    expect(a.fell).toBe(false);
    expect(fallChecks(rec, a).some((c) => c.name.startsWith('outcome: no fall'))).toBe(true);
  });

  it('counts a fall once the COM drops below fellComHeight', () => {
    const rec = makeRecording({ steps: 120, dt: DT, events: fallAt(10), tracks: { comHeight: (i) => (i < 40 ? 0.95 : 0.2) } });
    const a = analyseFall(rec);
    expect(a.fell).toBe(true);
    expect(a.t0).toBeCloseTo(10 * DT, 9);
    expect(FALL.fellComHeight).toBeLessThan(0.95);
  });

  it('head impulse counts each impact onset, not a head that stays loaded', () => {
    // a 3-frame strike of 1100 N at step 50, then the head carries 600 N for 2 s from step 70 (lying head-down on stairs)
    const headForce = (i: number): number => (i >= 50 && i < 53 ? 1100 : i >= 70 && i < 190 ? 600 : 0);
    const rec = makeRecording({ steps: 240, dt: DT, events: fallAt(10), tracks: { comHeight: () => 0.2 }, extra: { headForce } });
    const a = analyseFall(rec);
    const strike = 3 * (1100 - FALL.headRestN) * DT; // 50 N·s
    const settle = Math.round(FALL.impulseWindow / DT) * (600 - FALL.headRestN) * DT; // first window of the long contact only
    expect(a.headImpulse).toBeCloseTo(Math.max(strike, settle), 6);
    expect(a.headPeakForce).toBeCloseTo(1100, 3);
    expect(a.headContact).toBe(true);
  });

  it('protected first: hands load before the head touches', () => {
    const rec = makeRecording({
      steps: 120, dt: DT, events: fallAt(10), tracks: { comHeight: () => 0.2 },
      extra: { handForce: (i) => (i >= 30 ? 300 : 0), headForce: (i) => (i >= 40 ? 50 : 0) },
    });
    const a = analyseFall(rec);
    expect(a.firstHand).toBeCloseTo(20 * DT, 9);
    expect(a.firstHead).toBeCloseTo(30 * DT, 9);
    expect(a.protectedFirst).toBe(true);
  });

  it('time to rest and residual motion come from the max part speed', () => {
    const rec = makeRecording({ steps: 300, dt: DT, events: fallAt(10), tracks: { comHeight: () => 0.2, maxPartSpeed: (i) => (i < 100 ? 2 : 0.01) }, posture: () => 'prone' });
    const a = analyseFall(rec);
    expect(a.timeToRest).toBeCloseTo(90 * DT, 9);
    expect(a.residualSpeed).toBeCloseTo(0.01, 6);
    expect(a.finalPosture).toBe('prone');
    expect(a.postureStable).toBe(true);
  });

  it('report helpers parse names and group push directions', () => {
    expect(parseName('p3-push150-045@limp')).toEqual({ family: 'push150', variant: '045', mode: 'limp' });
    expect(directionGroup('push150', '045')).toBe('push-forward');
    expect(directionGroup('push150', '090')).toBe('push-left');
    expect(directionGroup('push150', '270')).toBe('push-right');
    expect(directionGroup('push150', '180')).toBe('push-backward');
  });
});
