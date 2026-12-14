/**
 * ControlFrame.frictionScale: per-part contact friction multiplier.
 *  - blending (multiplicative by layer weight, region masks, restored when the layer stops);
 *  - the muscle system sends nothing while every value is 1, and sends rigFriction · scale² otherwise;
 *  - physics: feet pushed sideways with 0.4·M·g stay put at scale 1 and slide at scale 0.3
 *    (Jolt combines friction as sqrt(f1·f2): foot 1.0 on ground 0.8 → 0.89; at scale 0.3 → 0.27).
 */
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import { STATE_STRIDE } from '../../src/core/types.js';
import { blendLayer, createControlFrame, setToRest } from '../../src/behaviours/controlFrame.js';
import { defineBehaviour, holdPose } from '../../src/behaviours/index.js';
import { createWorld } from '../../src/world/index.js';
import type { Character, World } from '../../src/world/types.js';

const slip = defineBehaviour({
  id: 'slipTest',
  doc: 'Sets the feet friction scale and optionally pushes the feet sideways (test helper).',
  params: {
    scale: { default: 1, min: 0, max: 2, doc: 'friction scale of both feet' },
    push: { default: 0, min: 0, max: 2, doc: 'sideways force on the feet, multiple of M·g (split between them)' },
  },
  create(p, rig) {
    const f: [number, number, number] = [0, 0, 0];
    return {
      update(ctx) {
        const fs = ctx.out.frictionScale!;
        fs[rig.footL] = p.scale; fs[rig.footR] = p.scale;
        if (p.push > 0) {
          f[0] = 0.5 * p.push * rig.totalMass * 9.81;
          ctx.out.assists.addForce(rig.footL, f);
          ctx.out.assists.addForce(rig.footR, f);
        }
        return 'running';
      },
    };
  },
});

describe('frictionScale blending', () => {
  it('multiplies by layer weight, defaults to 1, and is part-indexed (jointCount + 1)', () => {
    const J = 4;
    const out = createControlFrame(J), a = createControlFrame(J), b = createControlFrame(J);
    setToRest(out);
    expect(out.frictionScale!.length).toBe(J + 1);
    expect(Array.from(out.frictionScale!)).toEqual([1, 1, 1, 1, 1]);
    a.frictionScale![2] = 0.5;
    b.frictionScale![2] = 0.5;
    b.frictionScale![3] = NaN; // sanitised: no influence
    blendLayer(out, a, 1, out);
    blendLayer(out, b, 0.5, out);
    expect(out.frictionScale![2]).toBeCloseTo(0.5 * 0.75, 6);
    expect(out.frictionScale![3]).toBe(1);
    expect(out.frictionScale![0]).toBe(1);
  });
});

describe('frictionScale on the Jolt backend', () => {
  let world: World;
  let still: Character, slips: Character, plain: Character;
  const calls: { body: number; f: number }[] = [];
  const x0 = new Map<Character, number>();
  const footX = (ch: Character): number => {
    const s = new Float32Array(ch.rig.partCount * STATE_STRIDE);
    world.backend.readStates(ch.bodies, s);
    return 0.5 * (s[ch.rig.footL * STATE_STRIDE]! + s[ch.rig.footR * STATE_STRIDE]!);
  };

  beforeAll(async () => {
    world = await createWorld({ seed: 3 });
    world.addStatic({ shape: { kind: 'box', halfExtents: [20, 0.5, 20] }, position: [0, -0.5, 0], friction: 0.8 });
    const be = world.backend;
    const orig = be.setFriction.bind(be);
    be.setFriction = (body, f) => { calls.push({ body, f }); orig(body, f); };
    plain = world.spawnCharacter({ position: [0, 0, 0] });
    plain.behaviours.start(holdPose, { tone: 1 }, { fadeIn: 0 });
    still = world.spawnCharacter({ position: [3, 0, 0] });
    still.behaviours.start(holdPose, { tone: 1 }, { fadeIn: 0 });
    slips = world.spawnCharacter({ position: [6, 0, 0] });
    slips.behaviours.start(holdPose, { tone: 1 }, { fadeIn: 0 });
    for (let k = 0; k < 30; k++) world.step(); // settle
  }, 60_000);

  afterAll(() => world?.dispose());

  it('sends nothing while every scale is 1', () => {
    expect(calls.length).toBe(0);
  });

  it('feet slide under a sideways push only with the scale lowered, and the scale is restored when the layer stops', () => {
    still.behaviours.start(slip, { scale: 1, push: 0.4 }, { fadeIn: 0 });
    slips.behaviours.start(slip, { scale: 0.3, push: 0.4 }, { fadeIn: 0 });
    for (const ch of [still, slips]) x0.set(ch, footX(ch));
    for (let k = 0; k < 18; k++) world.step();
    const dStill = footX(still) - x0.get(still)!, dSlip = footX(slips) - x0.get(slips)!;
    expect(Math.abs(dStill)).toBeLessThan(0.01);
    expect(dSlip).toBeGreaterThan(0.05);
    // exactly the two scaled feet got rigFriction · 0.09, nothing for the unscaled characters
    const foot = slips.rig.def.parts[slips.rig.footL]!.friction;
    expect(calls.length).toBe(2);
    for (const c of calls) {
      expect(c.f).toBeCloseTo(foot * 0.09, 6);
      expect([slips.bodies[slips.rig.footL], slips.bodies[slips.rig.footR]]).toContain(c.body);
    }
    slips.behaviours.stop('slipTest', 0);
    world.step();
    world.step();
    expect(calls.length).toBe(4);
    expect(calls[2]!.f).toBeCloseTo(foot, 6);
    expect(calls[3]!.f).toBeCloseTo(foot, 6);
  });
});
