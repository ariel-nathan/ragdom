/**
 * Arm IK (ik/arm.ts) against forwardKinematics: a grid of targets around a
 * rotated / translated chest, both arms, palm orientation, swivel, canReach,
 * and joint limits.
 */
import { describe, expect, it } from 'vitest';
import {
  canReach, clampJointToLimits, createArmIKResult, createPose, forwardKinematics, handPoint, palmNormal, setJointAngles, solveArmIK,
} from '../../src/behaviours/index.js';
import { STATE_STRIDE } from '../../src/core/types.js';
import { buildRig } from './fixtures.js';

const rig = buildRig();
const P = rig.partCount;

/** States of a body posed by `pose` with the root at pos/rot (FK → STATE_STRIDE layout). */
function statesFor(pose: Float32Array, pos: number[], rot: number[]): Float32Array {
  const fk = new Float64Array(P * 7);
  forwardKinematics(rig, pose, pos, rot, fk);
  const st = new Float32Array(P * STATE_STRIDE);
  for (let i = 0; i < P; i++) for (let k = 0; k < 7; k++) st[i * STATE_STRIDE + k] = fk[i * 7 + k]!;
  return st;
}

describe('solveArmIK', () => {
  // a chest that is bent, twisted and yawed in the world
  const base = createPose(rig);
  setJointAngles(rig, base, 'lumbar', { flexion: 0.2, rotation: 0.3 });
  const yaw = 0.8;
  const rootRot = [0, Math.sin(yaw / 2), 0, Math.cos(yaw / 2)];
  const rootPos = [0.5, 1.0, -0.3];
  const st0 = statesFor(base, rootPos, rootRot);
  const chest = rig.partIndex('spine_upper');
  const toWorld = (local: number[]): number[] => {
    // chest-relative offsets in the yawed frame (good enough to place targets around the chest)
    const c = Math.cos(yaw), s = Math.sin(yaw);
    const cx = st0[chest * STATE_STRIDE]!, cy = st0[chest * STATE_STRIDE + 1]!, cz = st0[chest * STATE_STRIDE + 2]!;
    return [cx + c * local[0]! + s * local[2]!, cy + local[1]!, cz - s * local[0]! + c * local[2]!];
  };

  it('reaches a grid of targets; the solution agrees with forwardKinematics', () => {
    const res = createArmIKResult();
    const hp = new Float64Array(3);
    let reached = 0, total = 0, worstFk = 0;
    for (const side of ['left', 'right'] as const) {
      const sx = side === 'left' ? 1 : -1;
      for (const dx of [-0.3, 0, 0.3]) for (const dy of [-0.5, -0.2, 0.1, 0.4]) for (const dz of [0.15, 0.35, 0.55]) {
        const t = toWorld([sx * (0.2 + dx), dy, dz]);
        const pose = Float32Array.from(base);
        const r = solveArmIK(rig, side, st0, t, pose, {}, res);
        total++;
        if (r < 0.01) reached++;
        // FK of the solved pose: hand point must be where the IK says
        const st = statesFor(pose, rootPos, rootRot);
        handPoint(rig, side, st, hp);
        worstFk = Math.max(worstFk, Math.hypot(hp[0]! - res.hand[0]!, hp[1]! - res.hand[1]!, hp[2]! - res.hand[2]!));
        const fkd = Math.hypot(hp[0]! - t[0]!, hp[1]! - t[1]!, hp[2]! - t[2]!); if (Math.abs(fkd - r) > 1e-5) console.error("MISMATCH", side, dx, dy, dz, r, fkd, res.residual, res.swivel, res.penetration);
        expect(fkd).toBeCloseTo(r, 6);
        // every arm joint inside its limits
        for (const j of ['clavicle', 'shoulder', 'elbow', 'wrist']) {
          const q = Float32Array.from(pose);
          expect(clampJointToLimits(rig, q, rig.jointIndex(`${j}_${side[0]}`))).toBeLessThan(1e-4);
        }
      }
    }
    expect(worstFk).toBeLessThan(1e-6);
    expect(reached / total).toBeGreaterThan(0.75);
  });

  it('is mirror-symmetric on a symmetric body (rest pose)', () => {
    const st = statesFor(createPose(rig), Array.from(rig.partRestPosition.subarray(0, 3)), [0, 0, 0, 1]);
    const res = createArmIKResult();
    for (const [x, y, z] of [[0.3, 1.2, 0.3], [0.1, 1.5, 0.4], [0.5, 1.0, 0.1], [0.05, 1.36, 0.17]]) {
      const pl = createPose(rig), pr = createPose(rig);
      const rl = solveArmIK(rig, 'left', st, [x!, y!, z!], pl, {}, res);
      const el = Array.from(res.elbow);
      const rr = solveArmIK(rig, 'right', st, [-x!, y!, z!], pr, {}, res);
      expect(rr).toBeCloseTo(rl, 5);
      expect(res.elbow[0]).toBeCloseTo(-el[0]!, 4);
      expect(res.elbow[1]).toBeCloseTo(el[1]!, 4);
    }
  });

  it('orients the palm when asked, and the swivel moves the elbow but not the hand', () => {
    const res = createArmIKResult();
    const t = toWorld([0.25, -0.1, 0.35]);
    const n = new Float64Array(3);
    const neutral = Float32Array.from(base);
    solveArmIK(rig, 'left', st0, t, neutral, {}, res);
    const n0 = new Float64Array(3);
    palmNormal(rig, 'left', statesFor(neutral, rootPos, rootRot), n0);
    for (const want of [[0, -1, 0], [0, 0, 1]]) {
      const pose = Float32Array.from(base);
      // palm normal in world: rotate the chest-frame direction by the yaw
      const w = [Math.cos(yaw) * want[0]! + Math.sin(yaw) * want[2]!, want[1]!, -Math.sin(yaw) * want[0]! + Math.cos(yaw) * want[2]!];
      const r = solveArmIK(rig, 'left', st0, t, pose, { palmNormal: w }, res);
      expect(r).toBeLessThan(0.01);
      palmNormal(rig, 'left', statesFor(pose, rootPos, rootRot), n);
      // the wrist range limits how far the palm can turn: require a clear improvement over the
      // neutral wrist and within 55° of the request
      const got = n[0]! * w[0]! + n[1]! * w[1]! + n[2]! * w[2]!;
      expect(got).toBeGreaterThan(Math.cos(55 * Math.PI / 180));
      expect(got).toBeGreaterThan(n0[0]! * w[0]! + n0[1]! * w[1]! + n0[2]! * w[2]! + 0.1);
    }
    const e: number[][] = [];
    for (const swivel of [0, 0.6]) {
      const pose = Float32Array.from(base);
      expect(solveArmIK(rig, 'left', st0, t, pose, { swivel, searchSwivel: false, avoidBody: false }, res)).toBeLessThan(0.01);
      e.push(Array.from(res.elbow));
    }
    expect(Math.hypot(e[0]![0]! - e[1]![0]!, e[0]![1]! - e[1]![1]!, e[0]![2]! - e[1]![2]!)).toBeGreaterThan(0.03);
  });

  it('canReach agrees with the solver; out-of-range targets report inRange false and a residual', () => {
    expect(canReach(rig, 'left', st0, toWorld([0.25, 0, 0.35]))).toBe(true);
    const far = toWorld([0.25, 0, 1.5]);
    expect(canReach(rig, 'left', st0, far)).toBe(false);
    const res = createArmIKResult();
    const r = solveArmIK(rig, 'left', st0, far, createPose(rig), {}, res);
    expect(res.inRange).toBe(false);
    expect(r).toBeGreaterThan(0.5);
    expect(() => solveArmIK(rig, 'middle' as never, st0, far, createPose(rig))).toThrow();
  });
});
