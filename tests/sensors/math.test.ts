import { describe, expect, it } from 'vitest';
import {
  closestPointOnPolygonBoundaryArr,
  convexHull2D,
  expSmoothingFactor,
  polygonAreaFromAbove,
  polygonCentroid2D,
  qInvRotateXYZ,
  qMulConjXYZW,
  qRotateXYZ,
  qMul,
  qConj,
  qRotate,
  signedDistanceToConvexPolygon,
  smoothCriticallyDamped,
  wrapAngle,
} from '../../src/core/math.js';
import { randomUnitQuat, rng } from './fixtures.js';

/** Plain shoelace in (x, z): negative for counter-clockwise seen from above (Y up). */
const shoelaceXZ = (p: Float64Array, n: number): number => {
  let s = 0;
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    s += p[2 * i]! * p[2 * j + 1]! - p[2 * j]! * p[2 * i + 1]!;
  }
  return s / 2;
};

describe('allocation-free math', () => {
  it('quaternion helpers match the tuple versions', () => {
    const r = rng(1);
    const out = new Float64Array(4);
    for (let i = 0; i < 50; i++) {
      const a = randomUnitQuat(r), b = randomUnitQuat(r);
      const v = [r() - 0.5, r() - 0.5, r() - 0.5];
      qRotateXYZ(a[0], a[1], a[2], a[3], v[0]!, v[1]!, v[2]!, out, 0);
      const e = qRotate(a, v);
      for (let k = 0; k < 3; k++) expect(out[k]).toBeCloseTo(e[k]!, 12);
      qInvRotateXYZ(a[0], a[1], a[2], a[3], v[0]!, v[1]!, v[2]!, out, 0);
      const e2 = qRotate(qConj(a), v);
      for (let k = 0; k < 3; k++) expect(out[k]).toBeCloseTo(e2[k]!, 12);
      qMulConjXYZW(a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3], out, 0);
      const e3 = qMul(a, qConj(b));
      for (let k = 0; k < 4; k++) expect(out[k]).toBeCloseTo(e3[k]!, 12);
    }
  });

  it('convex hull: square with interior and collinear points, CCW from above', () => {
    // CCW seen from above goes +Z -> +X -> -Z -> -X.
    const pts = new Float64Array([0, 0, 1, 1, -1, 1, 1, -1, -1, -1, 0, 1, 0.2, 0.3, 1, 0]);
    const out = new Float64Array(16);
    const n = convexHull2D(pts, 8, out, new Float64Array(48));
    expect(n).toBe(4);
    expect(polygonAreaFromAbove(out, n)).toBeCloseTo(4, 12);
    expect(shoelaceXZ(out, n)).toBeCloseTo(-4, 12); // independent sign convention check
    // Each consecutive pair turns positively about +Y: (b - a) × (c - b) has +Y component.
    for (let i = 0; i < n; i++) {
      const a = i, b = (i + 1) % n, c = (i + 2) % n;
      const e1 = [out[2 * b]! - out[2 * a]!, out[2 * b + 1]! - out[2 * a + 1]!];
      const e2 = [out[2 * c]! - out[2 * b]!, out[2 * c + 1]! - out[2 * b + 1]!];
      // y component of (e1x,0,e1z) × (e2x,0,e2z) = e1z·e2x − e1x·e2z
      expect(e1[1]! * e2[0]! - e1[0]! * e2[1]!).toBeGreaterThan(0);
    }
  });

  it('convex hull: degenerate inputs', () => {
    const out = new Float64Array(16), w = new Float64Array(48);
    expect(convexHull2D(new Float64Array([1, 2, 1, 2, 1, 2]), 3, out, w)).toBe(1);
    expect([out[0], out[1]]).toEqual([1, 2]);
    expect(convexHull2D(new Float64Array([0, 0, 1, 1, 2, 2, 0.5, 0.5]), 4, out, w)).toBe(2);
    expect(convexHull2D(new Float64Array(0), 0, out, w)).toBe(0);
  });

  it('signed distance to polygon', () => {
    const sq = new Float64Array(16);
    const n = convexHull2D(new Float64Array([-1, -1, 1, -1, 1, 1, -1, 1]), 4, sq, new Float64Array(48));
    expect(signedDistanceToConvexPolygon(0, 0, sq, n)).toBeCloseTo(1, 12);
    expect(signedDistanceToConvexPolygon(0.5, 0.2, sq, n)).toBeCloseTo(0.5, 12);
    expect(signedDistanceToConvexPolygon(2, 0, sq, n)).toBeCloseTo(-1, 12);
    expect(signedDistanceToConvexPolygon(2, 2, sq, n)).toBeCloseTo(-Math.SQRT2, 12);
    expect(signedDistanceToConvexPolygon(0, 0, sq, 0)).toBe(-Infinity);
    expect(signedDistanceToConvexPolygon(3, 4, new Float64Array([0, 0]), 1)).toBeCloseTo(-5, 12);
  });

  it('centroid', () => {
    const tri = new Float64Array([0, 0, 3, 0, 0, 3]);
    const o = new Float64Array(2);
    polygonCentroid2D(tri, 3, o, 0);
    expect(o[0]).toBeCloseTo(1, 12);
    expect(o[1]).toBeCloseTo(1, 12);
  });

  it('scalar helpers', () => {
    expect(wrapAngle(3 * Math.PI)).toBeCloseTo(Math.PI, 12);
    expect(wrapAngle(-3.5 * Math.PI)).toBeCloseTo(0.5 * Math.PI, 12);
    expect(expSmoothingFactor(0, 1)).toBe(0);
    expect(expSmoothingFactor(1, 0)).toBe(1);
    const st = new Float64Array(2);
    for (let i = 0; i < 600; i++) smoothCriticallyDamped(st, 0, 1, 0.2, 1 / 60);
    expect(st[0]).toBeCloseTo(1, 6);
    // No overshoot.
    st.fill(0);
    let max = 0;
    for (let i = 0; i < 600; i++) {
      smoothCriticallyDamped(st, 0, 1, 0.2, 1 / 60);
      max = Math.max(max, st[0]!);
    }
    expect(max).toBeLessThanOrEqual(1 + 1e-9);
  });
});

describe('closestPointOnPolygonBoundaryArr', () => {
  // Square [0,1]² in (x, z), any winding.
  const sq = Float64Array.of(0, 0, 0, 1, 1, 1, 1, 0);
  const out = new Float64Array(2);
  const q = (x: number, z: number, poly = sq, n = 4): number[] => {
    closestPointOnPolygonBoundaryArr(Float64Array.of(x, z), 0, poly, n, out, 0);
    return [Math.round(out[0]! * 1e12) / 1e12, Math.round(out[1]! * 1e12) / 1e12];
  };
  it('outside: edge projection or nearest vertex', () => {
    expect(q(2, 0.3)).toEqual([1, 0.3]);
    expect(q(-1, 0.6)).toEqual([0, 0.6]);
    expect(q(2, 2)).toEqual([1, 1]);
    expect(q(0.5, -3)).toEqual([0.5, 0]);
  });
  it('inside: nearest boundary point', () => {
    expect(q(0.9, 0.5)).toEqual([1, 0.5]);
  });
  it('degenerate polygons', () => {
    expect(q(3, 4, Float64Array.of(1, 1), 1)).toEqual([1, 1]);
    expect(q(0.5, 2, Float64Array.of(0, 0, 1, 0), 2)).toEqual([0.5, 0]);
    closestPointOnPolygonBoundaryArr(Float64Array.of(0, 0), 0, sq, 0, out, 0);
    expect(Number.isNaN(out[0]!) && Number.isNaN(out[1]!)).toBe(true);
  });
});
