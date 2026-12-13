import { describe, expect, it } from 'vitest';
import { createBehaviourStack, createRng, type ControlFrame } from '../../../src/behaviours/index.js';
import { bodyBalance, BALANCE_PARAMS } from '../../../src/behaviours/library/balance/index.js';
import {
  clamp, convexHull, makeRect, minJerk, polygonSignedDistance, rectClamp, rectSignedDistance, smooth01, wrapPi,
} from '../../../src/behaviours/library/balance/geometry.js';
import { buildRig, DT, neutralSensors, noWorld } from '../fixtures.js';

const rig = buildRig();

describe('balance geometry', () => {
  it('foot rectangle distance and clamp', () => {
    const r = makeRect();
    r.cx = 1; r.cz = 2; r.fx = 0; r.fz = 1; r.hx = 0.05; r.hz = 0.13;
    const p = Float64Array.of(1, 2);
    expect(rectSignedDistance(r, p, 0, 0)).toBeCloseTo(0.05, 6); // inside: distance to the nearest (side) edge
    p[0] = 1.2;
    expect(rectSignedDistance(r, p, 0, 0)).toBeCloseTo(-0.15, 6);
    const out = new Float64Array(2);
    rectClamp(r, p, 0, 0.01, out, 0);
    expect(out[0]).toBeCloseTo(1.04, 6);
    expect(out[1]).toBeCloseTo(2, 6);
  });

  it('convex hull and polygon signed distance', () => {
    const pts = Float64Array.of(0, 0, 1, 0, 1, 1, 0, 1, 0.5, 0.5, 0.2, 0.8);
    const hull = new Float64Array(12);
    const used = new Uint8Array(6);
    const n = convexHull(pts, 6, hull, used);
    expect(n).toBe(4);
    expect(polygonSignedDistance(hull, n, Float64Array.of(0.5, 0.5), 0)).toBeCloseTo(0.5, 6);
    expect(polygonSignedDistance(hull, n, Float64Array.of(2, 0.5), 0)).toBeCloseTo(-1, 6);
  });

  it('profiles and helpers', () => {
    expect(minJerk(0)).toBe(0);
    expect(minJerk(1)).toBe(1);
    expect(minJerk(0.5)).toBeCloseTo(0.5, 9);
    expect(smooth01(-1)).toBe(0);
    expect(smooth01(2)).toBe(1);
    expect(clamp(5, 0, 1)).toBe(1);
    expect(wrapPi(3 * Math.PI)).toBeCloseTo(Math.PI, 9);
  });
});

describe('bodyBalance (fixture rig, synthetic sensors)', () => {
  it('declares documented params with sane ranges, including strength 0..1', () => {
    expect(bodyBalance.id).toBe('bodyBalance');
    for (const [k, spec] of Object.entries(BALANCE_PARAMS)) {
      expect(typeof spec.doc, k).toBe('string');
      expect(spec.doc.length, k).toBeGreaterThan(10);
    }
    expect(BALANCE_PARAMS.strength.min).toBe(0);
    expect(BALANCE_PARAMS.strength.max).toBe(1);
  });

  function hashFrame(f: ControlFrame, h: number): number {
    for (const arr of [f.pose, f.poseWeight, f.tone, f.toneWeight, f.toneScale, f.torqueScale, f.dampingRatio]) {
      const u = new Uint32Array(arr.buffer, arr.byteOffset, arr.length);
      for (let i = 0; i < u.length; i++) h = Math.imul(h ^ u[i]!, 0x01000193) >>> 0;
    }
    return h;
  }

  function quiet(seed: number, n: number): { hashes: number[]; events: string[] } {
    const sensors = neutralSensors(rig);
    const stack = createBehaviourStack(rig, createRng(seed));
    stack.start(bodyBalance);
    const hashes: number[] = [];
    const events: string[] = [];
    for (let k = 0; k < n; k++) {
      (sensors as { time: number }).time = k * DT;
      hashes.push(hashFrame(stack.update(sensors, noWorld, k * DT, DT), 2166136261));
      for (const e of stack.events) if (e.behaviour === 'bodyBalance') events.push(e.type);
    }
    return { hashes, events };
  }

  it('standing on neutral sensors: drives the legs, takes no step, is deterministic per seed', () => {
    const a = quiet(3, 240);
    expect(a.events.filter((e) => e === 'step' || e === 'balanceLost')).toEqual([]);
    expect(quiet(3, 240).hashes).toEqual(a.hashes);
    expect(quiet(4, 240).hashes).not.toEqual(a.hashes); // sway noise comes from ctx.rng
  });

  it('a fast capture-point excursion triggers a recovery step toward it', () => {
    const sensors = neutralSensors(rig);
    const stack = createBehaviourStack(rig, createRng(1));
    stack.start(bodyBalance);
    for (let k = 0; k < 30; k++) stack.update(sensors, noWorld, k * DT, DT);
    // COM moving sideways at 0.5 m/s (to +X = character's left): capture point ~0.16 m out
    (sensors.comVel as Float64Array)[0] = 0.5;
    let step: Record<string, number | string | boolean> | undefined;
    for (let k = 30; k < 60 && !step; k++) {
      // 'step' is only reported once the foot really leaves the ground: lift the left foot in
      // the synthetic sensors after a few frames (a static sensor frame never shows a lift)
      if (k === 40) { (sensors.footL as { touching?: boolean }).touching = false; (sensors.footL as { contact: boolean }).contact = false; }
      stack.update(sensors, noWorld, k * DT, DT);
      for (const e of stack.events) if (e.type === 'step') step = e.data;
    }
    expect(step).toBeDefined();
    expect(step!.foot).toBe('l');
    expect(step!.x as number).toBeGreaterThan(0.2);
    expect(step!.length as number).toBeGreaterThan(0.05);
    expect(step!.length as number).toBeLessThanOrEqual(BALANCE_PARAMS.maxStepLength.default + 1e-9);
  });
});
