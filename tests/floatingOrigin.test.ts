/**
 * docs/HOSTS.md, "Large worlds": Jolt works in 32-bit floats, so a host keeps the physics near the origin and rebases.
 * These tests keep the numbers of the guide honest (precision by distance) and exercise the two rebase recipes.
 */
import { describe, expect, it, vi } from 'vitest';
import { POSE_STRIDE, bodyBalanceB, createWorld } from '../src/index.js';
import type { Character, World } from '../src/index.js';

vi.setConfig({ testTimeout: 120000 });

const GROUND = { kind: 'box', halfExtents: [60, 0.5, 60] } as const;

async function standAt(x: number, z: number, push: boolean, steps = 300): Promise<{ world: World; c: Character; ground: number }> {
  const world = await createWorld({ seed: 3 });
  const ground = world.addStatic({ shape: GROUND, position: [x, -0.5, z] });
  const c = world.spawnCharacter({ position: [x, 0, z], heading: 0.3 });
  c.behaviours.start(bodyBalanceB);
  for (let i = 0; i < steps; i++) {
    if (push && i === 60) c.applyImpulse('spine_upper', [30, 0, 10]);
    world.step();
  }
  return { world, c, ground };
}

function pelvis(world: World, c: Character): [number, number, number] {
  const p = new Float32Array(POSE_STRIDE * c.rig.partCount);
  world.backend.readPoses(c.bodies, p);
  const i = POSE_STRIDE * c.rig.pelvis;
  return [p[i]!, p[i + 1]!, p[i + 2]!];
}

describe('precision by distance from the physics origin', () => {
  // [x, z, limit on the largest joint separation (m)]: the measured values at this commit are at most half of each limit
  it.each([[0, 0, 0.0005], [1000, -700, 0.002], [20000, -14000, 0.03]])('standing balance at (%f, %f)', async (x, z, limit) => {
    for (const push of [false, true]) {
      const { world, c } = await standAt(x, z, push);
      const d = c.diagnostics();
      expect(d.hasNaN).toBe(false);
      expect(d.maxJointSeparation).toBeLessThan(limit);
      const p = pelvis(world, c);
      expect(p[1]).toBeGreaterThan(0.9);   // still standing (pelvis about 0.98 m)
      expect(p[1]).toBeLessThan(1.05);
      world.dispose();
    }
  });
});

describe('rebasing the origin', () => {
  it('by respawn: the character stands again at the same true position and nothing is left behind', async () => {
    const A = [1000, -700], B = [1800, -300];                    // physics origins (the host's doubles)
    const truth = [A[0]! + 2.5, A[1]! + 1.5];                    // where the character stands, in host coordinates
    const { world, c, ground } = await standAt(truth[0]! - A[0]!, truth[1]! - A[1]!, false, 90);
    const before = pelvis(world, c);
    const viewsBefore = world.bodyViews.length;
    // rebase: remove what the world holds, then add it again relative to the new origin
    world.removeCharacter(c);
    world.removeBody(ground);
    expect(world.characters.length).toBe(0);
    expect(world.bodyViews.length).toBe(0);
    world.addStatic({ shape: GROUND, position: [A[0]! - B[0]!, -0.5, A[1]! - B[1]!] });
    const c2 = world.spawnCharacter({ position: [truth[0]! - B[0]!, 0, truth[1]! - B[1]!], heading: 0.3 });
    c2.behaviours.start(bodyBalanceB);
    expect(world.bodyViews.length).toBe(viewsBefore);
    for (let i = 0; i < 90; i++) world.step();
    const after = pelvis(world, c2);
    // true positions agree: (before + A) against (after + B)
    expect(Math.hypot(before[0]! + A[0]! - (after[0]! + B[0]!), before[2]! + A[1]! - (after[2]! + B[1]!))).toBeLessThan(0.02);
    expect(after[1]).toBeGreaterThan(0.9);
    expect(c2.diagnostics().maxJointSeparation).toBeLessThan(0.002);
    world.dispose();
  });

  it('in place, for a standing balancing character: shift the statics and set every part pose', async () => {
    const { world, c, ground } = await standAt(900, 0, false, 60);
    const before = pelvis(world, c);
    const shift = 900;
    const poses = new Float32Array(POSE_STRIDE * c.rig.partCount);
    world.backend.readPoses(c.bodies, poses);
    world.removeBody(ground);
    world.addStatic({ shape: GROUND, position: [0, -0.5, 0] });
    for (let k = 0; k < c.rig.partCount; k++) {
      const o = POSE_STRIDE * k;
      world.backend.setBodyPose(c.bodies[k]!, [poses[o]! - shift, poses[o + 1]!, poses[o + 2]!], [poses[o + 3]!, poses[o + 4]!, poses[o + 5]!, poses[o + 6]!]);
    }
    for (let i = 0; i < 120; i++) world.step();
    const after = pelvis(world, c);
    expect(Math.hypot(after[0]! - (before[0]! - shift), after[2]! - before[2]!)).toBeLessThan(0.03);
    expect(after[1]).toBeGreaterThan(0.9);
    expect(c.diagnostics().maxJointSeparation).toBeLessThan(0.002);
    world.dispose();
  });
});
