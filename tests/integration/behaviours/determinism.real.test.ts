/**
 * (h) Determinism of the full stack + world: the same seed and the same layer
 * script give bit-identical poses after 600 steps; a different seed changes the
 * outcome (the script uses the per-layer RNG), so the seed really is consumed.
 */
import { describe, expect, it } from 'vitest';
import { createWorld } from '../../../src/world/index.js';
import { defineBehaviour, holdPose, limp, relax, SmoothNoise } from '../../../src/behaviours/index.js';

/** Random wobble torques on the chest from ctx.rng (exercises the per-layer RNG). */
const wobble = defineBehaviour({
  id: 'wobble',
  doc: 'Random chest torques from the layer RNG (test helper).',
  params: { amplitude: { default: 25, min: 0, max: 200, unit: 'N m', doc: 'Torque amplitude.' } },
  create(p, rig) {
    const t: [number, number, number] = [0, 0, 0];
    let nx: SmoothNoise | null = null, nz: SmoothNoise | null = null;
    return {
      onStart(ctx) {
        nx = new SmoothNoise(ctx.rng, 2, p.amplitude);
        nz = new SmoothNoise(ctx.rng, 2, p.amplitude);
      },
      update(ctx) {
        t[0] = nx!.update(ctx.dt);
        t[2] = nz!.update(ctx.dt) + 5 * ctx.rng.gauss();
        ctx.out.assists.addTorque(rig.chest, t);
        return 'running';
      },
    };
  },
});

async function runScript(seed: number): Promise<{ poses: Float32Array; events: string[] }> {
  const world = await createWorld({ seed });
  try {
    world.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [30, 0.5, 30] }, position: [0, -0.5, 0] });
    const a = world.spawnCharacter({ position: [0, 0, 0] });
    const b = world.spawnCharacter({ position: [0.9, 0, 0.3], heading: 2 });
    const events: string[] = [];
    for (let k = 0; k < 600; k++) {
      if (k === 0) {
        a.behaviours.start(holdPose, { pose: 'crouch', tone: 1.2 }, { regions: ['leg_l', 'leg_r'] });
        a.behaviours.start(wobble, { amplitude: 40 });
        b.behaviours.start(wobble, {});
        b.behaviours.start(holdPose, { pose: 'tPose' }, { regions: ['arm_l', 'arm_r'], weight: 0.7 });
      }
      if (k === 100) a.applyImpulse('spine_upper', [25, 0, 10]);
      if (k === 200) a.behaviours.start(limp, { rampTime: 0.4 }, { regions: ['arm_l'] });
      if (k === 300) b.behaviours.start(relax, { relaxation: 0.8, persist: true });
      if (k === 450) a.behaviours.stop('wobble', 0.3);
      world.step();
      for (const ch of [a, b]) for (const e of ch.behaviours.events) events.push(`${k}:${ch.id}:${e.type}:${e.behaviour}`);
    }
    return { poses: Float32Array.from(world.readPoses()), events };
  } finally {
    world.dispose();
  }
}

describe('(h) determinism of stack + world', () => {
  it('same seed and script give identical poses after 600 steps; another seed differs', async () => {
    const r1 = await runScript(11);
    const r2 = await runScript(11);
    const r3 = await runScript(12);
    expect(r1.poses.length).toBeGreaterThan(0);
    expect(Array.from(r2.poses)).toEqual(Array.from(r1.poses)); // bit-identical
    expect(r2.events).toEqual(r1.events);
    expect(r1.events.length).toBeGreaterThan(4);
    let maxDiff = 0;
    for (let i = 0; i < r1.poses.length; i++) maxDiff = Math.max(maxDiff, Math.abs(r1.poses[i]! - r3.poses[i]!));
    expect(maxDiff).toBeGreaterThan(1e-3);
  }, 30_000);
});
