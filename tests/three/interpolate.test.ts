import { describe, expect, it } from 'vitest';
import { FIXED_DT } from '../../src/core/types.js';
import { FixedStepper, lerpPoseFrame } from '../../src/three/interpolate.js';
import { qangle, qaxis } from './helpers.js';

describe('FixedStepper', () => {
  it('60 frames of 1/60 s give exactly 60 steps, whatever float error the sum has', () => {
    const s = new FixedStepper();
    let n = 0;
    for (let i = 0; i < 600; i++) n += s.advance(1 / 60);
    expect(n).toBe(600);
  });

  it('144 Hz and 30 Hz displays run the same number of steps over the same time', () => {
    for (const hz of [30, 144, 75, 240]) {
      const s = new FixedStepper();
      let n = 0;
      for (let i = 0; i < hz * 10; i++) n += s.advance(1 / hz);
      expect(Math.abs(n - 600)).toBeLessThanOrEqual(1);
    }
  });

  it('alpha is the leftover share of a step', () => {
    const s = new FixedStepper();
    expect(s.advance(FIXED_DT * 1.25)).toBe(1);
    expect(s.alpha).toBeCloseTo(0.25, 6);
    expect(s.advance(FIXED_DT * 0.25)).toBe(0);
    expect(s.alpha).toBeCloseTo(0.5, 6);
    expect(s.advance(FIXED_DT * 0.5)).toBe(1);
    expect(s.alpha).toBeCloseTo(0, 5);
  });

  it('a stalled frame is capped: no spiral of death, the lost time is counted', () => {
    const s = new FixedStepper({ maxSteps: 5, maxFrame: 0.25 });
    expect(s.advance(10)).toBe(5);
    expect(s.dropped).toBeGreaterThan(9);
    expect(s.alpha).toBeLessThan(1);
    expect(s.advance(-1)).toBe(0); // negative time is ignored
  });
});

describe('lerpPoseFrame', () => {
  const a = new Float32Array([0, 1, 2, 0, 0, 0, 1, 10, 0, 0, 0, 0, 0, 1]);
  const b = new Float32Array(14);
  b.set([2, 1, 0, ...qaxis(0, 1, 0, 1.0)], 0);
  b.set([10, 4, 0, ...qaxis(1, 0, 0, 0.5)], 7);

  it('is the first pose at alpha 0 and the second at alpha 1', () => {
    const out = new Float32Array(14);
    lerpPoseFrame(a, b, 0, out, 2);
    expect(Array.from(out)).toEqual(Array.from(a));
    lerpPoseFrame(a, b, 1, out, 2);
    for (let i = 0; i < 14; i++) expect(out[i]!).toBeCloseTo(b[i]!, 6);
  });

  it('interpolates positions linearly and orientations along the arc, unit length', () => {
    const out = new Float32Array(14);
    lerpPoseFrame(a, b, 0.5, out, 2);
    expect(out[0]).toBeCloseTo(1); expect(out[1]).toBeCloseTo(1); expect(out[2]).toBeCloseTo(1);
    expect(Math.hypot(out[3]!, out[4]!, out[5]!, out[6]!)).toBeCloseTo(1, 6);
    // half way between "no rotation" and 1 rad about Y: 0.5 rad about Y
    expect(qangle([out[3]!, out[4]!, out[5]!, out[6]!], qaxis(0, 1, 0, 0.5))).toBeLessThan(2e-3);
    expect(out[8]).toBeCloseTo(2);
  });

  it('takes the shorter way round when the quaternions have opposite signs', () => {
    const p = new Float32Array([0, 0, 0, 0, 0, 0, 1]);
    const q = new Float32Array([0, 0, 0, 0, 0, 0, -1]); // the same rotation
    const out = new Float32Array(7);
    lerpPoseFrame(p, q, 0.5, out, 1);
    expect(Math.abs(out[6]!)).toBeCloseTo(1, 6);
  });

  it('may write into one of its inputs, and clamps alpha', () => {
    const c = Float32Array.from(a);
    lerpPoseFrame(c, b, 7, c, 2);
    for (let i = 0; i < 14; i++) expect(c[i]!).toBeCloseTo(b[i]!, 6);
  });
});
