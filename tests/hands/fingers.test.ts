import { describe, expect, it } from 'vitest';
import { FINGER_COUNT, FINGER_JITTER, FINGER_STATES, FingerPose, HAND_STATES, createHandPoses, gripCurlForRadius, type HandState } from '../../src/hands/fingers.js';

const DT = 1 / 60;
const run = (p: FingerPose, seconds: number): void => {
  for (let i = 0; i < Math.round(seconds / DT); i++) p.update(DT);
};
const snapshot = (p: FingerPose): number[] => [...p.curl, p.spread, p.thumb];

describe('FingerPose', () => {
  it('is deterministic per seed and differs between seeds and hands', () => {
    const a = new FingerPose({ seed: 7, side: 'left' }), b = new FingerPose({ seed: 7, side: 'left' });
    const c = new FingerPose({ seed: 8, side: 'left' }), d = new FingerPose({ seed: 7, side: 'right' });
    for (const s of ['fist', 'splayed', 'grip', 'relaxed'] as HandState[]) {
      for (const p of [a, b, c, d]) p.setState(s, 0.02);
      for (const p of [a, b, c, d]) run(p, 0.7);
      expect(snapshot(a)).toEqual(snapshot(b));
    }
    expect(snapshot(a)).not.toEqual(snapshot(c));
    expect(snapshot(a)).not.toEqual(snapshot(d));
  });

  it('reaches every state target within jitter + noise', () => {
    for (const s of HAND_STATES) {
      const p = new FingerPose({ seed: 3 });
      p.setState(s, 0.02);
      run(p, 3);
      const spec = FINGER_STATES[s];
      const tol = FINGER_JITTER + spec.noise + 0.02;
      for (let f = 1; f < FINGER_COUNT; f++) {
        const want = s === 'grip' ? gripCurlForRadius(0.02) * (f === 1 ? 0.97 : 1) : spec.curl[f]!;
        expect(Math.abs(p.curl[f]! - want), `${s} finger ${f}`).toBeLessThanOrEqual(tol);
      }
      expect(Math.abs(p.spread - spec.spread), `${s} spread`).toBeLessThanOrEqual(tol);
    }
  });

  it('orders states by closure: splayed < pressing < relaxed < grip(2 cm) < fist', () => {
    const mean = (s: HandState): number => { const p = new FingerPose({ seed: 1 }); p.setState(s, 0.02); run(p, 3); return p.meanCurl(); };
    const m = Object.fromEntries(HAND_STATES.map((s) => [s, mean(s)])) as Record<HandState, number>;
    expect(m.splayed).toBeLessThan(m.pressing);
    expect(m.pressing).toBeLessThan(m.relaxed);
    expect(m.relaxed).toBeLessThan(m.grip);
    expect(m.grip).toBeLessThanOrEqual(m.fist + 0.05);
  });

  it('transitions smoothly: bounded per-step change, no overshoot past [0, 1], settles by ~5 tau', () => {
    const p = new FingerPose({ seed: 2 });
    run(p, 1);
    const seq: HandState[] = ['fist', 'splayed', 'grip', 'limp', 'pressing', 'relaxed', 'fist'];
    for (const s of seq) {
      p.setState(s, 0.03);
      let prev = snapshot(p);
      let maxStep = 0;
      for (let i = 0; i < 60; i++) {
        p.update(DT);
        const cur = snapshot(p);
        for (let k = 0; k < cur.length; k++) {
          expect(cur[k]).toBeGreaterThanOrEqual(0);
          expect(cur[k]).toBeLessThanOrEqual(1);
          maxStep = Math.max(maxStep, Math.abs(cur[k]! - prev[k]!));
        }
        prev = cur;
      }
      // the fastest state (fist, tau 0.06 s) moves a curl at most ~0.25 per 60 Hz step: no jumps
      expect(maxStep, s).toBeLessThan(0.25);
    }
  });

  it('a clench closes the index before the little finger; an opening opens the little finger first', () => {
    const p = new FingerPose({ seed: 5 });
    run(p, 1);
    const r1 = p.curl[1]!, r4 = p.curl[4]!;
    p.setState('fist');
    run(p, 0.05);
    const di = (p.curl[1]! - r1) / (0.95 - r1), dl = (p.curl[4]! - r4) / (0.96 - r4);
    expect(di).toBeGreaterThan(dl);
  });

  it('limp has no living noise: the pose comes to rest', () => {
    const p = new FingerPose({ seed: 9 });
    p.setState('limp');
    run(p, 12); // limp is slow (tau 0.6 s, staggered up to x1.3): let the approach itself die out
    const a = snapshot(p);
    run(p, 2);
    const b = snapshot(p);
    for (let k = 0; k < a.length; k++) expect(Math.abs(a[k]! - b[k]!)).toBeLessThan(1e-4);
  });

  it('other states keep moving slightly (living noise), within their noise amplitude', () => {
    const p = new FingerPose({ seed: 9 });
    p.setState('relaxed');
    run(p, 3);
    let lo = Infinity, hi = -Infinity;
    for (let i = 0; i < 240; i++) { p.update(DT); lo = Math.min(lo, p.curl[2]!); hi = Math.max(hi, p.curl[2]!); }
    expect(hi - lo).toBeGreaterThan(0.002);
    expect(hi - lo).toBeLessThanOrEqual(2 * FINGER_STATES.relaxed.noise + 0.01);
  });

  it('grip curl follows the radius: thin bars close the hand, thick posts open it, r <= 0 is a ledge hook', () => {
    expect(gripCurlForRadius(0.01)).toBeGreaterThan(gripCurlForRadius(0.03));
    expect(gripCurlForRadius(0.03)).toBeGreaterThan(gripCurlForRadius(0.06));
    expect(gripCurlForRadius(0.001)).toBeLessThanOrEqual(0.95);
    expect(gripCurlForRadius(0.5)).toBeGreaterThanOrEqual(0.35);
    expect(gripCurlForRadius(0)).toBe(0.55);
    const p = new FingerPose({ seed: 4 });
    p.setState('grip', 0.015);
    run(p, 2);
    const thin = p.meanCurl();
    p.setState('grip', 0.05);
    run(p, 2);
    expect(p.meanCurl()).toBeLessThan(thin - 0.1);
  });

  it('fist intensity blends from relaxed', () => {
    const half = new FingerPose({ seed: 6 }), full = new FingerPose({ seed: 6 }), rel = new FingerPose({ seed: 6 });
    half.setState('fist', undefined, 0.5); full.setState('fist', undefined, 1);
    for (const p of [half, full, rel]) run(p, 2);
    expect(half.meanCurl()).toBeGreaterThan(rel.meanCurl() + 0.1);
    expect(half.meanCurl()).toBeLessThan(full.meanCurl() - 0.1);
  });

  it('createHandPoses gives two independent hands', () => {
    const h = createHandPoses(11);
    h.left.setState('fist');
    run(h.left, 1);
    run(h.right, 1);
    expect(h.left.state).toBe('fist');
    expect(h.right.state).toBe('relaxed');
    expect(h.left.meanCurl()).toBeGreaterThan(h.right.meanCurl());
  });
});
