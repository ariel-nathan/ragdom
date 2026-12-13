import { describe, expect, it } from 'vitest';
import { createRng, hashString } from '../../src/core/rng.js';

const draw = (r: { next(): number }, n: number): number[] => Array.from({ length: n }, () => r.next());

describe('createRng', () => {
  it('is deterministic per seed and differs across seeds', () => {
    expect(draw(createRng(42), 100)).toEqual(draw(createRng(42), 100));
    expect(draw(createRng(42), 10)).not.toEqual(draw(createRng(43), 10));
    expect(draw(createRng(0.5), 10)).not.toEqual(draw(createRng(0), 10));
    expect(draw(createRng(2 ** 40), 10)).not.toEqual(draw(createRng(0), 10));
  });

  it('next() is uniform in [0, 1); range() respects bounds', () => {
    const r = createRng(1);
    let sum = 0;
    const bins = new Array<number>(10).fill(0);
    const N = 100_000;
    for (let i = 0; i < N; i++) {
      const x = r.next();
      expect(x >= 0 && x < 1).toBe(true);
      sum += x;
      bins[Math.floor(x * 10)]!++;
    }
    expect(Math.abs(sum / N - 0.5)).toBeLessThan(0.005);
    for (const b of bins) expect(Math.abs(b / N - 0.1)).toBeLessThan(0.006);
    for (let i = 0; i < 1000; i++) {
      const y = r.range(-3, 5);
      expect(y >= -3 && y < 5).toBe(true);
    }
  });

  it('gauss() has mean 0 and variance 1, no cached state', () => {
    const r = createRng(7);
    let s = 0, s2 = 0;
    const N = 100_000;
    for (let i = 0; i < N; i++) {
      const g = r.gauss();
      expect(Number.isFinite(g)).toBe(true);
      s += g;
      s2 += g * g;
    }
    expect(Math.abs(s / N)).toBeLessThan(0.02);
    expect(Math.abs(s2 / N - 1)).toBeLessThan(0.03);
    // gauss consumes exactly two uniforms: streams stay aligned
    const a = createRng(9), b = createRng(9);
    a.gauss();
    b.next(); b.next();
    expect(a.next()).toBe(b.next());
  });

  it('fork does not advance the parent; distinct salts give distinct streams', () => {
    const a = createRng(5), b = createRng(5);
    const f1 = a.fork(1);
    expect(a.next()).toBe(b.next());
    expect(draw(f1, 5)).toEqual(draw(createRng(5).fork(1), 5));
    expect(draw(createRng(5).fork(1), 5)).not.toEqual(draw(createRng(5).fork(2), 5));
    // child stream is not the parent stream
    expect(draw(createRng(5).fork(0), 5)).not.toEqual(draw(createRng(5), 5));
  });

  it('hashString is stable', () => {
    expect(hashString('relax')).toBe(hashString('relax'));
    expect(hashString('relax')).not.toBe(hashString('relaz'));
  });
});
