import { describe, expect, it } from 'vitest';
import {
  assistDroppedCount, blendLayer, clearToNeutral, createControlFrame, setToRest, TONE_MAX,
} from '../../src/behaviours/index.js';
import { DEG, quatAngle } from './fixtures.js';

const J = 3;
const axisAngle = (ax: number, ay: number, az: number, a: number): number[] => {
  const s = Math.sin(a / 2);
  return [ax * s, ay * s, az * s, Math.cos(a / 2)];
};
const quatAt = (p: Float32Array, j: number): number[] => Array.from(p.subarray(4 * j, 4 * j + 4));
/** Rotation angle between two quaternions (sign-insensitive). */
const qdist = (a: number[], b: number[]): number => quatAngle(a, b);

describe('control frames', () => {
  it('createControlFrame is neutral; setToRest has weight 1', () => {
    const f = createControlFrame(J);
    expect(Array.from(f.pose)).toEqual([0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1]);
    expect(Array.from(f.poseWeight)).toEqual([0, 0, 0]);
    expect(Array.from(f.toneWeight)).toEqual([0, 0, 0]);
    expect(Array.from(f.tone)).toEqual([1, 1, 1]);
    expect(Array.from(f.toneScale)).toEqual([1, 1, 1]);
    expect(Array.from(f.torqueScale)).toEqual([1, 1, 1]);
    expect(Array.from(f.dampingRatio)).toEqual([1, 1, 1]);
    expect(f.assists.count).toBe(0);
    setToRest(f);
    expect(Array.from(f.poseWeight)).toEqual([1, 1, 1]);
    expect(Array.from(f.toneWeight)).toEqual([1, 1, 1]);
    f.tone[1] = 3;
    f.assists.addTorque(0, [1, 2, 3]);
    clearToNeutral(f);
    expect(f.tone[1]).toBe(1);
    expect(f.assists.count).toBe(0);
  });

  it('assists: force/torque recording, NaN point = COM, overflow drops and counts', () => {
    const f = createControlFrame(J, 2);
    f.assists.addForce(1, [0, 10, 0]);
    f.assists.addForce(2, [1, 0, 0], [0.5, 1, 0]);
    expect(() => f.assists.addTorque(0, [0, 0, 1])).not.toThrow();
    expect(f.assists.count).toBe(2);
    expect(assistDroppedCount(f.assists)).toBe(1);
    expect(Number.isNaN(f.assists.point[0]!)).toBe(true);
    expect(Array.from(f.assists.point.subarray(3, 6))).toEqual([0.5, 1, 0]);
    expect(f.assists.kind[0]).toBe(0);
    f.assists.clear();
    expect(f.assists.count).toBe(0);
    expect(assistDroppedCount(f.assists)).toBe(0);
  });

  describe('blendLayer', () => {
    const setup = () => {
      const below = createControlFrame(J);
      setToRest(below);
      below.pose.set(axisAngle(1, 0, 0, 20 * DEG), 0);
      below.tone.fill(1);
      const layer = createControlFrame(J);
      layer.pose.set(axisAngle(1, 0, 0, 80 * DEG), 0);
      layer.poseWeight.fill(1);
      layer.tone.fill(3);
      layer.toneWeight.fill(1);
      layer.dampingRatio.fill(0.5);
      layer.toneScale.fill(0.5);
      layer.torqueScale.fill(2);
      return { below, layer, out: createControlFrame(J) };
    };

    it('weight 0 leaves below untouched; weight 1 replaces exactly', () => {
      const { below, layer, out } = setup();
      blendLayer(below, layer, 0, out);
      expect(Array.from(out.pose)).toEqual(Array.from(below.pose));
      expect(Array.from(out.tone)).toEqual([1, 1, 1]);
      expect(Array.from(out.toneScale)).toEqual([1, 1, 1]);
      blendLayer(below, layer, 1, out);
      expect(qdist(quatAt(out.pose, 0), quatAt(layer.pose, 0))).toBeLessThan(1e-6);
      expect(Array.from(out.tone)).toEqual([3, 3, 3]);
      expect(out.dampingRatio[0]).toBeCloseTo(0.5, 6);
      expect(out.toneScale[0]).toBeCloseTo(0.5, 6);
      expect(out.torqueScale[0]).toBeCloseTo(2, 6);
      expect(Array.from(out.poseWeight)).toEqual([1, 1, 1]);
    });

    it('weight 0.5: slerp halfway, tone lerp, scales lerp from 1', () => {
      const { below, layer, out } = setup();
      blendLayer(below, layer, 0.5, out);
      expect(qdist(quatAt(out.pose, 0), axisAngle(1, 0, 0, 50 * DEG))).toBeLessThan(1e-6);
      expect(out.tone[0]).toBeCloseTo(2, 6);
      expect(out.dampingRatio[0]).toBeCloseTo(0.75, 6);
      expect(out.toneScale[0]).toBeCloseTo(0.75, 6);
      expect(out.torqueScale[0]).toBeCloseTo(1.5, 6);
    });

    it('per-joint weight multiplies the layer weight; output weights compose "over"', () => {
      const { layer, out } = setup();
      const below = createControlFrame(J); // weights 0
      layer.poseWeight.set([0, 0.5, 1]);
      blendLayer(below, layer, 0.5, out);
      expect(Array.from(out.poseWeight)).toEqual([0, 0.25, 0.5]);
      expect(qdist(quatAt(out.pose, 1), quatAt(below.pose, 1))).toBe(0); // joint 1 layer pose is identity too
    });

    it('scales multiply across layers', () => {
      const { below, layer } = setup();
      const acc = createControlFrame(J);
      setToRest(acc);
      blendLayer(acc, layer, 1, acc);
      blendLayer(acc, layer, 1, acc);
      expect(acc.toneScale[0]).toBeCloseTo(0.25, 6);
      expect(acc.torqueScale[0]).toBeCloseTo(4, 6);
      void below;
    });

    it('out may alias below', () => {
      const { below, layer } = setup();
      const ref = createControlFrame(J);
      blendLayer(below, layer, 0.3, ref);
      blendLayer(below, layer, 0.3, below);
      expect(Array.from(below.pose)).toEqual(Array.from(ref.pose));
      expect(Array.from(below.tone)).toEqual(Array.from(ref.tone));
      expect(Array.from(below.toneScale)).toEqual(Array.from(ref.toneScale));
      expect(() => blendLayer(below, layer, 0.3, layer)).toThrow(/alias/);
    });

    it('takes the shortest arc and handles antipodal / near-identical quaternions', () => {
      const below = createControlFrame(1);
      setToRest(below);
      const layer = createControlFrame(1);
      layer.poseWeight[0] = 1;
      // 170° about X written with negative w: same rotation as -(…), shortest arc goes through 85°
      const q = axisAngle(1, 0, 0, 170 * DEG).map((v) => -v);
      layer.pose.set(q);
      const out = createControlFrame(1);
      blendLayer(below, layer, 0.5, out);
      expect(qdist(quatAt(out.pose, 0), axisAngle(1, 0, 0, 85 * DEG))).toBeLessThan(1e-6);
      // antipodal representation of the same rotation: result equals that rotation
      below.pose.set(axisAngle(0, 1, 0, 40 * DEG));
      layer.pose.set(axisAngle(0, 1, 0, 40 * DEG).map((v) => -v));
      blendLayer(below, layer, 0.5, out);
      expect(qdist(quatAt(out.pose, 0), axisAngle(0, 1, 0, 40 * DEG))).toBeLessThan(1e-6);
      // near-identical: no NaN, unit length
      layer.pose.set(axisAngle(0, 1, 0, 40 * DEG + 1e-7));
      blendLayer(below, layer, 0.5, out);
      const r = quatAt(out.pose, 0);
      expect(r.every(Number.isFinite)).toBe(true);
      expect(Math.hypot(...r)).toBeCloseTo(1, 6);
    });

    it('sanitises bad layer input (NaN, out-of-range tone, unnormalised quats)', () => {
      const below = createControlFrame(2);
      setToRest(below);
      const layer = createControlFrame(2);
      layer.poseWeight.set([NaN, 2]);
      layer.pose.set([0, 0, 0, 0, 0, 0, 0, 5]);
      layer.toneWeight.set([1, 1]);
      layer.tone.set([NaN, 99]);
      layer.toneScale.set([NaN, -1]);
      const out = createControlFrame(2);
      blendLayer(below, layer, 1, out);
      expect(Array.from(out.pose)).toEqual([0, 0, 0, 1, 0, 0, 0, 1]);
      expect(out.tone[0]).toBe(1);
      expect(out.tone[1]).toBe(TONE_MAX);
      expect(Array.from(out.toneScale)).toEqual([1, 1]);
    });

    it('assists concatenate, scaled by layer weight; overflow counts', () => {
      const below = createControlFrame(J, 2);
      setToRest(below);
      below.assists.addForce(0, [0, 10, 0]);
      const layer = createControlFrame(J);
      layer.assists.addForce(1, [0, 100, 0]);
      layer.assists.addTorque(2, [4, 0, 0]);
      const out = createControlFrame(J, 2);
      blendLayer(below, layer, 0.5, out);
      expect(out.assists.count).toBe(2);
      expect(Array.from(out.assists.vector.subarray(0, 6))).toEqual([0, 10, 0, 0, 50, 0]);
      expect(assistDroppedCount(out.assists)).toBe(1);
      const big = createControlFrame(J, 8);
      blendLayer(below, layer, 0, big);
      expect(big.assists.count).toBe(1); // weight-0 layer adds nothing
    });
  });
});
