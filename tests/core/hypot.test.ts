import { describe, expect, it } from 'vitest';
import { hypot2, hypot3, hypot4 } from '../../src/core/math.js';
import { createRng } from '../../src/core/rng.js';

// hypot2/3/4 replace Math.hypot in the step (it allocates); results must be bit-identical, or the
// simulation would change.
const SPECIAL = [0, -0, 1, -1, 0.5, 1e-310, -1e-310, 1e-160, 1e160, 1e308, -1e308, Number.MAX_VALUE, Number.MIN_VALUE, Infinity, -Infinity, NaN, 3, 4, 1 / 3];

function sample(rng: () => number): number {
  const k = rng();
  if (k < 0.15) return SPECIAL[Math.floor(rng() * SPECIAL.length)]!;
  const mag = Math.pow(10, Math.floor(rng() * 40) - 20);
  return (rng() * 2 - 1) * mag * (k < 0.6 ? 1 : 1e-3);
}

describe('hypot2/3/4', () => {
  it('match Math.hypot bit for bit (random values, special values, mixed scales)', () => {
    const r = createRng(7);
    const rng = (): number => r.next();
    let bad = 0;
    const same = (a: number, b: number): boolean => Object.is(a, b);
    for (let i = 0; i < 200000; i++) {
      const a = sample(rng), b = sample(rng), c = sample(rng), d = sample(rng);
      if (!same(hypot2(a, b), Math.hypot(a, b))) bad++;
      if (!same(hypot3(a, b, c), Math.hypot(a, b, c))) bad++;
      if (!same(hypot4(a, b, c, d), Math.hypot(a, b, c, d))) bad++;
    }
    for (const a of SPECIAL) for (const b of SPECIAL) for (const c of SPECIAL) {
      if (!same(hypot2(a, b), Math.hypot(a, b))) bad++;
      if (!same(hypot3(a, b, c), Math.hypot(a, b, c))) bad++;
      if (!same(hypot4(a, b, c, a), Math.hypot(a, b, c, a))) bad++;
      if (!same(hypot4(c, a, b, 1), Math.hypot(c, a, b, 1))) bad++;
    }
    expect(bad).toBe(0);
  });

  it('unit quaternions and near-unit vectors (the common case in the step)', () => {
    const r = createRng(11);
    let bad = 0;
    for (let i = 0; i < 200000; i++) {
      const x = r.next() * 2 - 1, y = r.next() * 2 - 1, z = r.next() * 2 - 1, w = r.next() * 2 - 1;
      const l = Math.hypot(x, y, z, w);
      const q = [x / l, y / l, z / l, w / l] as const;
      if (!Object.is(hypot4(q[0], q[1], q[2], q[3]), Math.hypot(q[0], q[1], q[2], q[3]))) bad++;
      if (!Object.is(hypot3(q[0], q[1], q[2]), Math.hypot(q[0], q[1], q[2]))) bad++;
    }
    expect(bad).toBe(0);
  });
});
