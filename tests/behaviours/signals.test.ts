import { describe, expect, it } from 'vitest';
import {
  createRng, Envelope, Hysteresis, LowPass, SmoothNoise, SpringSmoother, SpringSmoother3, Timer,
} from '../../src/behaviours/index.js';

function runFor(seconds: number, dt: number, step: () => void): void {
  const n = Math.round(seconds / dt);
  for (let i = 0; i < n; i++) step();
}

describe('SpringSmoother', () => {
  it('step response is monotonic, never overshoots, and is within 2% at responseTime', () => {
    const s = new SpringSmoother(0.5);
    let prev = 0;
    let at = NaN;
    for (let i = 1; i <= 240; i++) {
      const v = s.update(1, 1 / 120);
      expect(v).toBeGreaterThanOrEqual(prev);
      expect(v).toBeLessThanOrEqual(1);
      prev = v;
      if (i === 60) at = v;
    }
    expect(at).toBeCloseTo(0.98, 4);
    expect(prev).toBeGreaterThan(0.9999);
  });

  it('is dt-independent (closed-form integration)', () => {
    const results = [1 / 30, 1 / 60, 1 / 240].map((dt) => {
      const s = new SpringSmoother(0.3, 2);
      runFor(0.4, dt, () => s.update(-1, dt));
      return [s.value, s.velocity];
    });
    for (const r of results) {
      expect(r[0]).toBeCloseTo(results[0]![0]!, 9);
      expect(r[1]).toBeCloseTo(results[0]![1]!, 9);
    }
  });

  it('vec3 version matches the scalar one per axis', () => {
    const v = new SpringSmoother3(0.3, [0, 1, 2]);
    const s = [new SpringSmoother(0.3, 0), new SpringSmoother(0.3, 1), new SpringSmoother(0.3, 2)];
    for (let i = 0; i < 30; i++) {
      v.update([1, -1, 5], 1 / 60);
      s[0]!.update(1, 1 / 60); s[1]!.update(-1, 1 / 60); s[2]!.update(5, 1 / 60);
    }
    for (let k = 0; k < 3; k++) expect(v.value[k]).toBeCloseTo(s[k]!.value, 12);
    expect(() => new SpringSmoother(0)).toThrow(RangeError);
  });
});

describe('LowPass', () => {
  it('matches 1 − e^(−t/τ) for any dt; τ = 0 passes through', () => {
    for (const dt of [1 / 20, 1 / 60, 1 / 500]) {
      const f = new LowPass(0.2);
      runFor(0.6, dt, () => f.update(1, dt));
      expect(f.value).toBeCloseTo(1 - Math.exp(-3), 9);
    }
    const p = new LowPass(0);
    expect(p.update(7, 0.01)).toBe(7);
  });
});

describe('Envelope', () => {
  it('attack/hold/release timings are exact and dt-independent', () => {
    for (const dt of [1 / 60, 1 / 240, 0.05]) {
      const e = new Envelope(0.1, 0.2, 0.3);
      e.trigger(2);
      const samples: Record<string, number> = {};
      let t = 0;
      const want = [0.05, 0.1, 0.2, 0.3, 0.45, 0.6, 0.7];
      for (let i = 0; i < Math.round(0.7 / dt); i++) {
        e.update(dt);
        t += dt;
        for (const w of want) if (Math.abs(t - w) < 1e-9) samples[w] = e.value;
      }
      if (samples[0.05] !== undefined) expect(samples[0.05]).toBeCloseTo(1, 9);
      expect(samples[0.1]).toBeCloseTo(2, 9);
      expect(samples[0.2]).toBeCloseTo(2, 9);
      expect(samples[0.3]).toBeCloseTo(2, 9);
      if (samples[0.45] !== undefined) expect(samples[0.45]).toBeCloseTo(1, 9);
      expect(samples[0.6]).toBe(0);
      expect(e.phase).toBe('idle');
    }
    // one big step across several phase boundaries
    const e = new Envelope(0.1, 0.2, 0.3);
    e.trigger();
    expect(e.update(0.45)).toBeCloseTo(0.5, 12);
    expect(e.phase).toBe('release');
  });

  it('retrigger and early release continue from the current value (no jumps)', () => {
    const e = new Envelope(0.2, 0, 0.4);
    e.trigger(1);
    e.update(0.3); // into release: 1 * (1 - 0.1/0.4) = 0.75
    expect(e.value).toBeCloseTo(0.75, 12);
    e.trigger(1);
    expect(e.value).toBeCloseTo(0.75, 12);
    e.update(0.1);
    expect(e.value).toBeCloseTo(0.875, 12);
    e.releaseNow();
    expect(e.value).toBeCloseTo(0.875, 12);
    e.update(0.2);
    expect(e.value).toBeCloseTo(0.4375, 12);
  });
});

describe('Timer and Hysteresis', () => {
  it('Timer fires exactly once at its duration', () => {
    const t = new Timer(0.5);
    const fired: number[] = [];
    for (let i = 1; i <= 60; i++) if (t.update(1 / 60)) fired.push(i);
    expect(fired).toEqual([30]);
    expect(t.done).toBe(true);
    expect(t.progress).toBe(1);
    t.reset(0.1);
    expect(t.done).toBe(false);
    expect(t.remaining).toBeCloseTo(0.1, 12);
  });

  it('Hysteresis switches at high, back at low', () => {
    const h = new Hysteresis(0.2, 0.8);
    expect([0.5, 0.81, 0.5, 0.21, 0.19, 0.5].map((x) => h.update(x))).toEqual([false, true, true, true, false, false]);
    expect(() => new Hysteresis(1, 0)).toThrow();
  });
});

describe('SmoothNoise', () => {
  it('is deterministic per rng, dt-independent and continuous', () => {
    const sample = (seed: number, dt: number, until: number): number[] => {
      const n = new SmoothNoise(createRng(seed), 2, 0.5);
      const out: number[] = [];
      for (let i = 0; i < Math.round(until / dt); i++) out.push(n.update(dt));
      return out;
    };
    const a = sample(1, 1 / 60, 3);
    expect(sample(1, 1 / 60, 3)).toEqual(a);
    expect(sample(2, 1 / 60, 3)).not.toEqual(a);
    const fine = sample(1, 1 / 120, 3);
    for (let i = 0; i < a.length; i++) expect(fine[2 * i + 1]).toBeCloseTo(a[i]!, 9);
    let maxStep = 0;
    for (let i = 1; i < fine.length; i++) maxStep = Math.max(maxStep, Math.abs(fine[i]! - fine[i - 1]!));
    expect(maxStep).toBeLessThan(0.05);
    for (const v of a) expect(Math.abs(v)).toBeLessThan(0.5 * 1.3);
  });
});
