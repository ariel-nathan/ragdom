/**
 * bodyBalanceB mirror symmetry: a mirrored situation must give a mirrored response.
 *
 * The physics itself is not exactly mirror-symmetric: with no behaviour at all, a character spawned standing drifts 2.7 mm toward
 * its own right in the first 0.5 s (peak 8 mm/s; the same at heading 180, and with the right parts created before the left ones),
 * which is the natural left load share 0.455. So the checks are (1) exact at a symmetric state (the controller's first commands,
 * before the physics has moved) and (2) within a few frames and centimetres for mirrored pushes (the seeded postural sway, which
 * is the same in both runs and so not mirrored, is off).
 */
import { describe, expect, it } from 'vitest';
import { runOfficial } from '../../integration/balance2/official.js';

const T = 60_000;

type Ev = { type: string; data?: { foot?: string; x?: number; z?: number } };

async function firstSteps(scenario: string) {
  const out: { foot: string; t: number; x: number; z: number }[] = [];
  let k = 0;
  await runOfficial(scenario, 1, {
    params: { swayAmplitude: 0 },
    onStep: (c) => {
      k++;
      for (const e of (c.behaviours as unknown as { events: Ev[] }).events) {
        if (e.type === 'footDown' && out.length < 2) out.push({ foot: e.data!.foot!, t: k / 60, x: e.data!.x!, z: e.data!.z! });
      }
    },
  });
  return out;
}

describe('bodyBalanceB mirror symmetry', () => {
  it('at a symmetric standing state the feed-forward torques of the left and right legs are mirror images', async () => {
    // (values are collected and checked after the run: an exception inside onStep would be swallowed by the harness)
    let k = 0;
    const rows: { fj: number[]; cop: number }[] = [];
    await runOfficial('push-090-30', 1, {
      params: { swayAmplitude: 0 },
      onStep: (c, ctrl) => {
        k++;
        if (!ctrl || k < 2 || k > 3) return;
        const rig = c.rig, fj = ctrl.debug.ffJoint, row: number[] = [];
        for (const n of ['hip', 'knee', 'ankle']) {
          const a = rig.jointIndex(`${n}_l`) * 3, b = rig.jointIndex(`${n}_r`) * 3;
          for (let q = 0; q < 3; q++) row.push(fj[a + q]!, fj[b + q]!);
        }
        rows.push({ fj: row, cop: ctrl.debug.copDes[0]! });
      },
    });
    expect(rows.length).toBe(2);
    for (const r of rows) {
      expect(Math.abs(r.fj[0]!)).toBeGreaterThan(0.1); // the legs are loaded (hip x torque)
      // a torque is a pseudovector: mirrored across x = 0 it keeps x and flips y and z (to 0.5 mN·m: by frame 3 the
      // physics has moved the body by 0.03 mm)
      for (let j = 0; j < 3; j++) {
        expect(r.fj[6 * j]!).toBeCloseTo(r.fj[6 * j + 1]!, 3);
        expect(r.fj[6 * j + 2]!).toBeCloseTo(-r.fj[6 * j + 3]!, 3);
        expect(r.fj[6 * j + 4]!).toBeCloseTo(-r.fj[6 * j + 5]!, 3);
      }
      expect(Math.abs(r.cop)).toBeLessThan(1e-4);
    }
  }, T);

  it('mirrored lateral pushes: the first two steps are taken by mirrored feet, within 2 frames and 3 cm', async () => {
    for (const p of [45, 75]) {
      const a = await firstSteps(`push-090-${p}`), b = await firstSteps(`push-270-${p}`);
      expect(a.length).toBe(2);
      expect(b.length).toBe(2);
      for (let i = 0; i < 2; i++) {
        expect(b[i]!.foot).toBe(a[i]!.foot === 'l' ? 'r' : 'l');
        expect(Math.abs(a[i]!.t - b[i]!.t)).toBeLessThanOrEqual(2 / 60 + 1e-9);
        expect(Math.abs(a[i]!.x + b[i]!.x)).toBeLessThan(0.03);
        expect(Math.abs(a[i]!.z - b[i]!.z)).toBeLessThan(0.03);
      }
    }
  }, 2 * T);
});
