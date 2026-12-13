import { describe, expect, it } from 'vitest';
import { createWorld } from '../../src/world/index.js';
import type { World } from '../../src/world/types.js';
import { boxGround, ledgeGround } from '../../src/harness/scenarios/terrain.js';
import { holdSpawnPose, spawnOnTerrain, spawnPoseOnTerrain } from '../../src/harness/scenarios/terrainSpawn.js';
import { setBalanceImpl, startBalance } from '../../src/harness/scenarios/phase2/index.js';
import { createFakeWorld } from './fakeWorld.js';

const SOLE_TOL = 0.003;
const box = (x: number, z: number): number => (x >= 0.02 && x <= 0.6 && z >= -0.6 && z <= 0.6 ? 0.1 : 0);

/** Lowest sole corner and highest ground under the sole rectangle, per foot, computed from a spawn pose. */
function soleVsGround(rig: import('../../src/rig/types.js').RigInfo, pose: ReturnType<typeof spawnPoseOnTerrain>, heightAt: (x: number, z: number) => number) {
  const out = {} as Record<'l' | 'r', { sole: number; ground: number }>;
  for (const side of ['l', 'r'] as const) {
    const i = rig.partIndex(`foot_${side}`);
    const sh = rig.def.parts[i]!.shape;
    if (sh.kind !== 'box') throw new Error('foot is not a box');
    const [hx, hy, hz] = sh.halfExtents;
    const [qx, qy, qz, qw] = [pose.rot[i * 4]!, pose.rot[i * 4 + 1]!, pose.rot[i * 4 + 2]!, pose.rot[i * 4 + 3]!];
    let low = Infinity;
    let ground = -Infinity;
    for (const sx of [-1, 1]) {
      for (const sz of [-1, 1]) {
        const v = [sx * hx, -hy, sz * hz] as const;
        const t = [2 * (qy * v[2] - qz * v[1]), 2 * (qz * v[0] - qx * v[2]), 2 * (qx * v[1] - qy * v[0])] as const;
        const w = [v[0] + qw * t[0] + (qy * t[2] - qz * t[1]), v[1] + qw * t[1] + (qz * t[0] - qx * t[2]), v[2] + qw * t[2] + (qx * t[1] - qy * t[0])] as const;
        const [px, py, pz] = [pose.pos[i * 3]! + w[0], pose.pos[i * 3 + 1]! + w[1], pose.pos[i * 3 + 2]! + w[2]];
        low = Math.min(low, py);
        ground = Math.max(ground, heightAt(px, pz));
      }
    }
    out[side] = { sole: low, ground };
  }
  return out;
}

/** World position of a joint anchor as seen from a part: part centre + R(theta about X) * (anchor - rest centre), heading 0. */
function anchorFrom(pose: ReturnType<typeof spawnPoseOnTerrain>, rig: import('../../src/rig/types.js').RigInfo, part: number, anchor: readonly number[]): number[] {
  const q = [pose.rot[part * 4]!, pose.rot[part * 4 + 1]!, pose.rot[part * 4 + 2]!, pose.rot[part * 4 + 3]!] as const;
  const theta = 2 * Math.atan2(q[0], q[3]); // rotation about +X
  const dy = anchor[1]! - rig.partRestPosition[part * 3 + 1]!, dz = anchor[2]! - rig.partRestPosition[part * 3 + 2]!;
  return [pose.pos[part * 3]! + (anchor[0]! - rig.partRestPosition[part * 3]!), pose.pos[part * 3 + 1]! + dy * Math.cos(theta) - dz * Math.sin(theta), pose.pos[part * 3 + 2]! + dy * Math.sin(theta) + dz * Math.cos(theta)];
}

describe('spawn on uneven ground', () => {
  it('pose geometry: both soles on their own ground (3 mm), level pelvis, joints stay connected', async () => {
    const w = await createFakeWorld({ seed: 1 });
    const rig = w.spawnCharacter({ position: [0, 0, 0] }).rig;
    const pose = spawnPoseOnTerrain(rig, box, 0, 0, 0);
    expect(pose.bent).toBe(true);
    expect(pose.leg!.side).toBe('l'); // the left foot (+X) is on the box
    const sg = soleVsGround(rig, pose, box);
    for (const s of ['l', 'r'] as const) expect(Math.abs(sg[s].sole - (sg[s].ground + 0.002))).toBeLessThan(SOLE_TOL);
    const p = rig.pelvis;
    expect(pose.pos[p * 3 + 1]!).toBeCloseTo(rig.partRestPosition[p * 3 + 1]! + 0.002, 6);
    expect(Math.abs(pose.rot[p * 4]!) + Math.abs(pose.rot[p * 4 + 1]!) + Math.abs(pose.rot[p * 4 + 2]!)).toBeLessThan(1e-9);
    const [t, s, f] = [rig.partIndex('thigh_l'), rig.partIndex('shin_l'), rig.partIndex('foot_l')];
    const knee = rig.def.parts[s]!.joint!.anchor, ankle = rig.def.parts[f]!.joint!.anchor, hip = rig.def.parts[t]!.joint!.anchor;
    const near = (a: number[], b: number[]): void => a.forEach((v, k) => expect(v).toBeCloseTo(b[k]!, 4));
    near(anchorFrom(pose, rig, t, knee), anchorFrom(pose, rig, s, knee));
    near(anchorFrom(pose, rig, s, ankle), anchorFrom(pose, rig, f, ankle));
    expect(anchorFrom(pose, rig, t, hip)[1]).toBeCloseTo(hip[1]! + 0.002, 4); // the hip stays level over the lower leg's hip
  });

  it('level ground gives the plain rest pose; a heading turns the folded leg with the character', async () => {
    const w = await createFakeWorld({ seed: 1 });
    const rig = w.spawnCharacter({ position: [0, 0, 0] }).rig;
    expect(spawnPoseOnTerrain(rig, () => 0, 0, 0, 0).bent).toBe(false);
    const h = 1;
    const side = (x: number, z: number): number => (x * Math.cos(h) - z * Math.sin(h) > 0 ? 0.08 : 0); // step edge along the character's forward axis
    const pose = spawnPoseOnTerrain(rig, side, 0, 0, h);
    expect(pose.bent).toBe(true);
    const sg = soleVsGround(rig, pose, side);
    for (const s of ['l', 'r'] as const) expect(Math.abs(sg[s].sole - (sg[s].ground + 0.002))).toBeLessThan(SOLE_TOL);
  });

  it('on the fake world (cannot place bodies) the spawn is harmless and the rest pose is kept', async () => {
    const w = await createFakeWorld({ seed: 1 });
    const t = boxGround(w, { height: 0.1, x: [0.02, 0.6], z: [-0.6, 0.6] });
    const c = spawnOnTerrain(w, t, {});
    expect(() => holdSpawnPose(c)).not.toThrow();
    expect(w.characters).toHaveLength(1);
  });

  it('real physics: both feet loaded within 0.1 s, pelvis vertical speed < 0.1 m/s from 0.1 to 0.3 s and no worse than a flat spawn before', async () => {
    setBalanceImpl('B');
    try {
      const cases: Array<[string, (w: World) => ReturnType<typeof boxGround>, number]> = [
        ['box', (w) => boxGround(w, { height: 0.1, x: [0.02, 0.6], z: [-0.6, 0.6] }), 0],
        ['ledge', (w) => ledgeGround(w, 0, 0.1), Math.PI / 2],
        // slope across (3 cm between the feet) is below FOLD_MIN: it is spawned level on purpose, see terrainSpawn.ts
      ];
      for (const [name, mk, heading] of cases) {
        const w = await createWorld({ seed: 1 });
        const terrain = mk(w);
        const c = spawnOnTerrain(w, terrain, { heading });
        startBalance(c);
        holdSpawnPose(c);
        const pel = w.bodyViews.findIndex((b) => b.character === 0 && b.part === c.rig.pelvis);
        const out = new Float32Array(w.bodyViews.length * 7);
        let prev = Number.NaN;
        let maxVy = 0;
        let maxEarly = 0;
        let loadedAt = Infinity;
        for (let i = 0; i < 18; i++) {
          w.step();
          w.readPoses(out);
          const y = out[pel * 7 + 1]!;
          // the first ~0.07 s is the muscles taking the rest pose's weight (a flat spawn sinks 7-9 mm at up to ~0.25 m/s too)
          if (Number.isFinite(prev)) (i < 6 ? (maxEarly = Math.max(maxEarly, Math.abs(y - prev) * 60)) : (maxVy = Math.max(maxVy, Math.abs(y - prev) * 60)));
          prev = y;
          if (loadedAt === Infinity && c.sensors.footL.load > 0 && c.sensors.footR.load > 0) loadedAt = (i + 1) / 60;
        }
        expect(maxVy, `${name}: pelvis vertical speed after 0.1 s`).toBeLessThan(0.1);
        expect(maxEarly, `${name}: pelvis vertical speed while the muscles spin up`).toBeLessThan(0.25);
        expect(loadedAt, `${name}: both feet loaded at`).toBeLessThanOrEqual(0.1);
      }
    } finally {
      setBalanceImpl(undefined);
    }
  });
});
