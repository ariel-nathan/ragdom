import v8 from 'node:v8';
import { describe, expect, it } from 'vitest';
import { createPose, forwardKinematics } from '../../../src/behaviours/index.js';
import { createLegIk, footRotation } from '../../../src/behaviours/ik/leg.js';
import { createRng } from '../../../src/core/rng.js';
import { buildRig, quatAngle } from '../fixtures.js';

const rig = buildRig();

function axisAngleQuat(ax: number, ay: number, az: number, angle: number): Float64Array {
  const l = Math.hypot(ax, ay, az);
  const s = Math.sin(angle / 2) / l;
  return Float64Array.of(ax * s, ay * s, az * s, Math.cos(angle / 2));
}

function mul(a: ArrayLike<number>, b: ArrayLike<number>): Float64Array {
  return Float64Array.of(
    a[3]! * b[0]! + a[0]! * b[3]! + a[1]! * b[2]! - a[2]! * b[1]!,
    a[3]! * b[1]! - a[0]! * b[2]! + a[1]! * b[3]! + a[2]! * b[0]!,
    a[3]! * b[2]! + a[0]! * b[1]! - a[1]! * b[0]! + a[2]! * b[3]!,
    a[3]! * b[3]! - a[0]! * b[0]! - a[1]! * b[1]! - a[2]! * b[2]!,
  );
}

function rotate(q: ArrayLike<number>, v: readonly number[]): number[] {
  const p = mul(mul(q, [v[0]!, v[1]!, v[2]!, 0]), [-q[0]!, -q[1]!, -q[2]!, q[3]!]);
  return [p[0]!, p[1]!, p[2]!];
}

/** Sole centre of a foot from FK states (7 per part). */
function soleFromFk(states: Float64Array, foot: number): number[] {
  const shape = rig.def.parts[foot]!.shape;
  const half = shape.kind === 'box' ? shape.halfExtents[1] : 0;
  const q = states.subarray(7 * foot + 3, 7 * foot + 7);
  const d = rotate(q, [0, -half, 0]);
  return [states[7 * foot]! + d[0]!, states[7 * foot + 1]! + d[1]!, states[7 * foot + 2]! + d[2]!];
}

describe('leg IK', () => {
  for (const side of ['l', 'r'] as const) {
    it(`reproduces sole position and foot orientation through forwardKinematics (${side}, unclamped)`, () => {
      const ik = createLegIk(rig, side);
      const foot = rig.partIndex(`foot_${side}`);
      const rng = createRng(side === 'l' ? 11 : 12);
      const pose = createPose(rig);
      const fk = new Float64Array(rig.partCount * 7);
      const scratch = new Float64Array(9);
      const footQ = new Float64Array(4);
      const sx = side === 'l' ? 1 : -1;
      let worstPos = 0, worstAng = 0, worstKneeOffAxis = 0;
      for (let k = 0; k < 300; k++) {
        const pelvisPos = [rng.range(-1, 1), 0.9 + rng.range(-0.1, 0.1), rng.range(-1, 1)];
        const pelvisRot = mul(axisAngleQuat(0, 1, 0, rng.range(-3, 3)), axisAngleQuat(rng.gauss(), 0, rng.gauss(), rng.range(0, 0.4)));
        const heading = rng.range(-0.6, 0.6);
        const fwd = rotate(pelvisRot, [Math.sin(heading), 0, Math.cos(heading)]);
        // a sole target in front/below the hip, reachable
        const hip = new Float64Array(3);
        ik.hipWorld(pelvisPos, 0, pelvisRot, 0, hip, 0);
        const sole = [
          hip[0]! + rng.range(-0.3, 0.3) + sx * 0.0, hip[1]! - rng.range(0.55, 0.85), hip[2]! + rng.range(-0.3, 0.3),
        ];
        const nrm = [rng.range(-0.2, 0.2), 1, rng.range(-0.2, 0.2)];
        footRotation(nrm, 0, [fwd[0]!, 0, fwd[2]!], 0, scratch, footQ, 0);
        const res = ik.solve(pelvisPos, 0, pelvisRot, 0, sole, 0, footQ, 0, fwd, 0, pose, false);
        if (res.shortfall > 0) continue;
        forwardKinematics(rig, pose, pelvisPos, pelvisRot, fk);
        const s = soleFromFk(fk, foot);
        worstPos = Math.max(worstPos, Math.hypot(s[0]! - sole[0]!, s[1]! - sole[1]!, s[2]! - sole[2]!));
        worstAng = Math.max(worstAng, quatAngle(fk, footQ, 7 * foot + 3, 0));
        const kq = 4 * ik.kneeJoint;
        worstKneeOffAxis = Math.max(worstKneeOffAxis, Math.abs(pose[kq + 1]!), Math.abs(pose[kq + 2]!));
      }
      expect(worstPos).toBeLessThan(1e-5);
      expect(worstAng).toBeLessThan(1e-5);
      expect(worstKneeOffAxis).toBeLessThan(1e-6);
    });
  }

  it('keeps the knee pointing along the requested direction and clamps within limits', () => {
    const ik = createLegIk(rig, 'l');
    const pose = createPose(rig);
    const fk = new Float64Array(rig.partCount * 7);
    const footQ = Float64Array.of(0, 0, 0, 1);
    const pelvisPos = [0, 0.95, 0];
    const pelvisRot = [0, 0, 0, 1];
    // crouched target straight below the hip
    const sole = [0.0884, 0.1, 0.07];
    ik.solve(pelvisPos, 0, pelvisRot, 0, sole, 0, footQ, 0, [0, 0, 1], 0, pose);
    forwardKinematics(rig, pose, pelvisPos, pelvisRot, fk);
    const shin = rig.partIndex('shin_l');
    const thigh = rig.partIndex('thigh_l');
    // knee (between thigh and shin centres) is in front of the hip–ankle line
    const kneeZ = (fk[7 * thigh + 2]! + fk[7 * shin + 2]!) / 2;
    expect(kneeZ).toBeGreaterThan(0.05);
    expect(ik.result.kneeFlexion).toBeGreaterThan(0.5);
    // unreachable target: shortfall reported, leg straight
    const res = ik.solve(pelvisPos, 0, pelvisRot, 0, [0.0884, -0.5, 0.07], 0, footQ, 0, [0, 0, 1], 0, pose);
    expect(res.shortfall).toBeGreaterThan(0.4);
    // impossible foot orientation is clamped (ankle correction > 0)
    const twisted = axisAngleQuat(1, 0, 0, -1.2); // 69° dorsiflexion: beyond the limit
    const r2 = ik.solve(pelvisPos, 0, pelvisRot, 0, sole, 0, twisted, 0, [0, 0, 1], 0, pose);
    expect(r2.ankleCorrection).toBeGreaterThan(0.1);
  });

  it('is allocation-free', () => {
    const heap = (): number | undefined => (v8.getHeapStatistics() as unknown as { total_allocated_bytes?: number }).total_allocated_bytes;
    if (heap() === undefined) return;
    const ik = createLegIk(rig, 'r');
    const pose = createPose(rig);
    const pelvisPos = Float64Array.of(0, 0.975, 0);
    const pelvisRot = Float64Array.of(0, 0, 0, 1);
    const sole = Float64Array.of(-0.0884, 0.0, 0.08); // inside the limits (a clamp that corrects returns a boxed double)
    const footQ = Float64Array.of(0, 0, 0, 1);
    const knee = Float64Array.of(0, 0, 1);
    const runN = (n: number): void => {
      for (let k = 0; k < n; k++) ik.solve(pelvisPos, 0, pelvisRot, 0, sole, 0, footQ, 0, knee, 0, pose);
    };
    runN(20000);
    const a = heap()!;
    runN(10000);
    const b = heap()!;
    runN(110000);
    const c = heap()!;
    expect(((c - b) - (b - a)) / 100000).toBeLessThan(4);
  });
});
