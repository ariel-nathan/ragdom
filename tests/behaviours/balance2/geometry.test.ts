/**
 * bodyBalanceB planning math: capture point, sole rectangles, support hull, polygon distance/clamp, min-jerk.
 */
import { describe, expect, it } from 'vitest';
import {
  capturePointAt, clampToRect, descentStepV, descentTime, hullOfRects, makeRect, minJerk, minJerkAcc, minJerkVel, polygonClamp, polygonDistance, wrapPi,
} from '../../../src/behaviours/library/balance2/geometry.js';

describe('bodyBalanceB geometry', () => {
  it('capture point: xi(T) = c + (xi0 - c) e^(omega T); stays put when xi0 = c', () => {
    const out = new Float64Array(2);
    const w = Math.sqrt(9.81 / 0.95);
    capturePointAt(0.1, 0.05, 0.2, 0.25, w, 0.3, out);
    const e = Math.exp(w * 0.3);
    expect(out[0]!).toBeCloseTo(0.1 + 0.1 * e, 12);
    expect(out[1]!).toBeCloseTo(0.05 + 0.2 * e, 12);
    capturePointAt(0.3, -0.2, 0.3, -0.2, w, 1, out);
    expect(out[0]!).toBeCloseTo(0.3, 12);
    expect(out[1]!).toBeCloseTo(-0.2, 12);
  });

  it('clampToRect: inside points stay, outside points land on the (margin-shrunk) edge, rotated rects work', () => {
    const r = makeRect(0.045, 0.13);
    r.cx = 0.1; r.cz = 0.2; r.fx = 0; r.fz = 1;
    const out = new Float64Array(2);
    clampToRect(r, 0.11, 0.25, 0.01, out);
    expect(out[0]!).toBeCloseTo(0.11); expect(out[1]!).toBeCloseTo(0.25);
    clampToRect(r, 1, 1, 0.01, out);
    expect(out[0]!).toBeCloseTo(0.1 + 0.035); expect(out[1]!).toBeCloseTo(0.2 + 0.12);
    // yawed 90 degrees: forward = +X, so the long axis is X
    r.fx = 1; r.fz = 0;
    clampToRect(r, 1, 0.2, 0, out);
    expect(out[0]!).toBeCloseTo(0.1 + 0.13); expect(out[1]!).toBeCloseTo(0.2);
  });

  it('support hull of two soles: distance positive inside, negative outside, 0 on the boundary; clamp lands inside', () => {
    const a = makeRect(0.045, 0.13), b = makeRect(0.045, 0.13);
    a.cx = 0.1; a.cz = 0.07; a.fx = 0; a.fz = 1;
    b.cx = -0.1; b.cz = 0.07; b.fx = 0; b.fz = 1;
    const poly = new Float64Array(16), pts = new Float64Array(16), used = new Uint8Array(8);
    const n = hullOfRects(a, b, poly, pts, used);
    expect(n).toBe(4);
    expect(polygonDistance(poly, n, 0, 0.07)).toBeCloseTo(0.13, 6); // centre: 13 cm from the toe/heel lines
    expect(polygonDistance(poly, n, 0, 0.3)).toBeCloseTo(-0.1, 6);
    expect(polygonDistance(poly, n, 0.145, 0.07)).toBeCloseTo(0, 6);
    const out = new Float64Array(2);
    polygonClamp(poly, n, 0.5, 0.5, 0.02, out);
    expect(polygonDistance(poly, n, out[0]!, out[1]!)).toBeGreaterThanOrEqual(0.02 - 1e-6);
    // a staggered stance gives a 6-point hull
    b.cz = 0.37;
    expect(hullOfRects(a, b, poly, pts, used)).toBe(6);
  });

  it('min-jerk profile: 0 -> 1 with zero end velocity and acceleration; wrapPi wraps into (-pi, pi]', () => {
    expect(minJerk(0)).toBe(0); expect(minJerk(1)).toBe(1); expect(minJerk(0.5)).toBeCloseTo(0.5);
    expect(minJerkVel(0)).toBeCloseTo(0); expect(minJerkVel(1)).toBeCloseTo(0); expect(minJerkVel(0.5)).toBeCloseTo(1.875);
    expect(minJerkAcc(0)).toBeCloseTo(0); expect(minJerkAcc(1)).toBeCloseTo(0);
    expect(wrapPi(3 * Math.PI / 2)).toBeCloseTo(-Math.PI / 2);
    expect(wrapPi(-3 * Math.PI / 2)).toBeCloseTo(Math.PI / 2);
  });
});

describe('bodyBalanceB descent time', () => {
  const dt = 1 / 60;
  it('from rest is within 4 frames of the continuous bang-bang time 2 sqrt(dh / a) (the per-frame profile runs slightly ahead)', () => {
    for (const [dh, a] of [[0.15, 5], [0.05, 5], [0.3, 8]] as const) {
      const t = descentTime(0.9, NaN, 0, dh, a, 0.01, dt);
      expect(Math.abs(t - 2 * Math.sqrt(dh / a))).toBeLessThan(4 * dt);
    }
  });
  it('replays the controller integration exactly, mid-profile', () => {
    let y = 0.88, v = 0.3; const goal = 0.75, a = 5;
    let frames = 0;
    while (y - goal > 0.002 && frames < 600) { v = descentStepV(y - goal, v, a, dt); y -= v * dt; frames++; }
    expect(descentTime(0.86, 0.88, 0.3, 0.86 - goal, a, 0.01, dt)).toBeCloseTo(frames * dt, 12);
  });
  it('0 when already there, Infinity when descA is off; faster with more acceleration', () => {
    expect(descentTime(0.9, NaN, 0, 0, 5, 0.01, dt)).toBe(0);
    expect(descentTime(0.9, NaN, 0, 0.1, 0, 0.01, dt)).toBe(Infinity);
    expect(descentTime(0.9, NaN, 0, 0.15, 10, 0.01, dt)).toBeLessThan(descentTime(0.9, NaN, 0, 0.15, 5, 0.01, dt));
  });
});
