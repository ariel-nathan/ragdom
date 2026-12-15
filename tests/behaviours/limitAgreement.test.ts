/**
 * One source of truth for joint limits: the behaviour-side projection
 * (clampJointToLimits) is checked against the rig's own evaluator
 * (rig/limits.ts limitViolationDelta, the model the physics backend uses) on
 * 10 000 random joint deltas per joint.
 *  - after clamping, the rig reports ≤ 0.2° violation;
 *  - a delta the rig calls inside (violation 0) is not changed;
 *  - a delta the rig calls outside is changed and lands on the boundary (stepping
 *    0.2° back toward the original is outside again). The correction /
 *    violation ratio is reported only: the pyramid violation is a per-axis angle,
 *    not a rotation distance, so the ratio can be < 1 without being wrong.
 */
import { describe, expect, it } from 'vitest';
import { clampJointToLimits, createRng } from '../../src/behaviours/index.js';
import { createLimitFrames } from '../../src/rig/limits.js';
import { buildRig, poseLimitViolation } from './fixtures.js';

const rig = buildRig();
const frames = createLimitFrames(rig);
const N = 10_000;
const DEG = Math.PI / 180;

function randomUnitQuat(rng: ReturnType<typeof createRng>, maxAngle: number, out: Float32Array, o: number): void {
  // random axis, angle uniform in [0, maxAngle]
  let x = 0, y = 0, z = 0, l = 0;
  do { x = rng.range(-1, 1); y = rng.range(-1, 1); z = rng.range(-1, 1); l = Math.hypot(x, y, z); } while (l < 1e-3 || l > 1);
  const a = rng.range(0, maxAngle);
  const s = Math.sin(a / 2) / l;
  out[o] = x * s; out[o + 1] = y * s; out[o + 2] = z * s; out[o + 3] = Math.cos(a / 2);
}

/** Rotation angle between unit quaternions (robust for tiny angles: 2·atan2(|vec(a⁻¹b)|, |w|)). */
function angleBetween(a: ArrayLike<number>, b: ArrayLike<number>, o: number): number {
  const ax = -a[o]!, ay = -a[o + 1]!, az = -a[o + 2]!, aw = a[o + 3]!;
  const bx = b[o]!, by = b[o + 1]!, bz = b[o + 2]!, bw = b[o + 3]!;
  const x = aw * bx + ax * bw + ay * bz - az * by;
  const y = aw * by - ax * bz + ay * bw + az * bx;
  const z = aw * bz + ax * by - ay * bx + az * bw;
  const w = aw * bw - ax * bx - ay * by - az * bz;
  return 2 * Math.atan2(Math.hypot(x, y, z), Math.abs(w));
}

describe('clampJointToLimits agrees with rig/limits.ts limitViolation', () => {
  it('10 000 random deltas per joint: clamped ≤ 0.2°, inside untouched, outside projected onto the boundary', () => {
    const rng = createRng(77);
    const pose = new Float32Array(rig.jointCount * 4);
    const before = new Float32Array(rig.jointCount * 4);
    const rows: string[] = [];
    let worstAll = 0;
    for (let j = 0; j < rig.jointCount; j++) {
      const f = frames[j]!;
      const o = 4 * j;
      let worst = 0, inside = 0, outside = 0, movedInside = 0, notOnBoundary = 0, ratioMax = 0, ratioMin = Infinity;
      for (let k = 0; k < N; k++) {
        // half the samples near the limits' scale, half anywhere
        if (f.type === 'hinge') {
          // a hinge only has the angle about its axis (the projection also removes off-axis
          // rotation, which the rig's hinge check does not look at): sample that angle
          const a = rng.range(-Math.PI * 0.999, Math.PI * 0.999), sn = Math.sin(a / 2);
          pose[o] = f.axis[0] * sn; pose[o + 1] = f.axis[1] * sn; pose[o + 2] = f.axis[2] * sn; pose[o + 3] = Math.cos(a / 2);
        } else {
          randomUnitQuat(rng, k % 2 === 0 ? Math.PI * 0.999 : 1.2, pose, o);
        }
        before.set(pose.subarray(o, o + 4), o);
        const v0 = poseLimitViolation(rig, frames, j, Array.from(before.subarray(o, o + 4)));
        const corr = clampJointToLimits(rig, pose, j);
        const q = Array.from(pose.subarray(o, o + 4));
        const v1 = poseLimitViolation(rig, frames, j, q);
        worst = Math.max(worst, v1);
        if (v0 === 0) {
          inside++;
          if (angleBetween(pose, before, o) > 1e-4) movedInside++;
        } else {
          outside++;
          const r = corr / Math.max(v0, 1e-9);
          ratioMax = Math.max(ratioMax, r);
          ratioMin = Math.min(ratioMin, r);
          // on the boundary: 0.2° back toward the original (before ← clamped) is outside again
          const moved = angleBetween(pose, before, o);
          if (moved > 1e-3) {
            const t = 1 - Math.min(0.2 * DEG, moved / 2) / moved;
            const ext = slerpBeyond(before, pose, o, t);
            if (poseLimitViolation(rig, frames, j, ext) <= 0) notOnBoundary++;
          }
        }
      }
      worstAll = Math.max(worstAll, worst);
      rows.push(`  ${rig.jointNames[j]!.padEnd(11)} ${f.type.padEnd(10)} inside ${String(inside).padStart(5)} outside ${String(outside).padStart(5)} | max violation after clamp ${(worst / DEG).toFixed(4)}° | inside moved ${movedInside} | off-boundary ${notOnBoundary} | correction/violation ${ratioMin.toFixed(2)}..${ratioMax.toFixed(2)}`);
      expect(worst / DEG, rig.jointNames[j]).toBeLessThanOrEqual(0.2);
      expect(movedInside, rig.jointNames[j]).toBe(0);
      expect(notOnBoundary, rig.jointNames[j]).toBeLessThanOrEqual(N * 0.01);
    }
    console.log(`\nlimit agreement, ${N} random deltas per joint (worst ${(worstAll / DEG).toFixed(4)}°):\n${rows.join('\n')}`);
  });
});

/** q(t) on the great circle through a (t=0) and b (t=1); t > 1 extrapolates. */
function slerpBeyond(a: ArrayLike<number>, b: ArrayLike<number>, o: number, t: number): number[] {
  let d = a[o]! * b[o]! + a[o + 1]! * b[o + 1]! + a[o + 2]! * b[o + 2]! + a[o + 3]! * b[o + 3]!;
  const s = d < 0 ? -1 : 1;
  d = Math.min(1, Math.abs(d));
  const th = Math.acos(d);
  const sn = Math.sin(th);
  const wa = Math.sin((1 - t) * th) / sn, wb = Math.sin(t * th) / sn * s;
  const r = [0, 1, 2, 3].map((i) => wa * a[o + i]! + wb * b[o + i]!);
  const l = Math.hypot(r[0]!, r[1]!, r[2]!, r[3]!);
  return r.map((v) => v / l);
}
