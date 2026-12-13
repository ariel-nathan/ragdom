/**
 * (e) relax / limp on the real world: a free-standing character collapses and
 * ends at rest; a tone ramp on a pinned character gives a monotonic sag.
 */
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import { STATE_STRIDE } from '../../../src/core/types.js';
import { createWorld } from '../../../src/world/index.js';
import type { Character, World } from '../../../src/world/types.js';
import { holdPose, limp, relax } from '../../../src/behaviours/index.js';
import { partPos, readStates, report, spawnPinned } from './helpers.js';

let world: World;
let reference: Character, relaxed: Character, limped: Character, ramped: Character;
const pelvisY: Record<string, number[]> = { reference: [], relaxed: [], limped: [] };
const handDrop: number[] = [];
const STEPS = 300; // 5 s

function maxSpeed(s: Float32Array, P: number): number {
  let m = 0;
  for (let i = 0; i < P; i++) m = Math.max(m, Math.hypot(s[STATE_STRIDE * i + 7]!, s[STATE_STRIDE * i + 8]!, s[STATE_STRIDE * i + 9]!));
  return m;
}

beforeAll(async () => {
  world = await createWorld({ seed: 5 });
  world.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [60, 0.5, 60] }, position: [0, -0.5, 0] });
  reference = world.spawnCharacter({ position: [0, 0, 0] }); // no layers: rest pose at tone 1
  relaxed = world.spawnCharacter({ position: [4, 0, 0] });
  relaxed.behaviours.start(relax, { relaxation: 1, upperPeriod: 0.5, lowerPeriod: 0.5, persist: true });
  limped = world.spawnCharacter({ position: [8, 0, 0] });
  limped.behaviours.start(limp, { rampTime: 0.3 });
  // pinned: arms held out (tPose), then tone ramps 1 -> 0.25 over 3 s
  ramped = spawnPinned(world, 12, 1.3, 0);
  ramped.behaviours.start(holdPose, { pose: 'tPose', tone: 1 }, { fadeIn: 0 });
  for (let k = 0; k < 60; k++) world.step(); // settle the held arms first (and let the others start)
  ramped.behaviours.start(relax, { relaxation: 0.75, upperPeriod: 3, lowerPeriod: 3, persist: true }, { fadeIn: 0 });
  const rig = ramped.rig;
  const s0 = readStates(world, ramped);
  const h0 = partPos(rig, s0, 'hand_l')[1];
  for (let k = 0; k < STEPS; k++) {
    world.step();
    pelvisY.reference!.push(partPos(reference.rig, readStates(world, reference), 'pelvis')[1]);
    pelvisY.relaxed!.push(partPos(relaxed.rig, readStates(world, relaxed), 'pelvis')[1]);
    pelvisY.limped!.push(partPos(limped.rig, readStates(world, limped), 'pelvis')[1]);
    if (k < 180) handDrop.push(h0 - partPos(rig, readStates(world, ramped), 'hand_l')[1]);
  }
}, 60_000);

afterAll(() => world?.dispose());

describe('(e) relax and limp on real physics', () => {
  it('relax / limp make a free-standing character collapse and come to rest', () => {
    report('\n(e) pelvis height (m) at t = 0.5 / 1 / 2 / 5 s');
    for (const [name, ys] of Object.entries(pelvisY)) {
      report(`  ${name.padEnd(9)} ${[29, 59, 119, STEPS - 1].map((k) => ys[k]!.toFixed(3)).join(' / ')}`);
    }
    for (const [ch, name] of [[relaxed, 'relaxed'], [limped, 'limped']] as const) {
      const ys = pelvisY[name]!;
      const s = readStates(world, ch);
      const d = ch.diagnostics();
      report(`  ${name}: final max part speed ${maxSpeed(s, ch.rig.partCount).toFixed(3)} m/s, penetration ${(100 * d.maxPenetration).toFixed(2)} cm`);
      expect(d.hasNaN).toBe(false);
      expect(ys[STEPS - 1]!).toBeLessThan(0.4); // collapsed on the ground (rest pelvis height 0.985)
      expect(ys[119]!).toBeLessThan(pelvisY.reference![119]! - 0.5); // collapsed within 2 s; the toned reference keeps standing
      expect(maxSpeed(s, ch.rig.partCount)).toBeLessThan(0.15); // at rest
      expect(d.maxPenetration).toBeLessThan(0.03);
      // tone really is zero: the motors are off
      expect(Math.max(...ch.control.tone)).toBeLessThan(1e-6);
    }
  });

  it('a tone ramp gives a monotonic sag of a held arm (pinned pelvis)', () => {
    let maxRise = 0;
    for (let k = 1; k < handDrop.length; k++) maxRise = Math.max(maxRise, handDrop[k - 1]! - handDrop[k]!);
    report(`\n(e) tPose arm under a 3 s tone ramp 1 -> 0.25: hand drop ${(100 * handDrop[0]!).toFixed(2)} -> ${(100 * handDrop[handDrop.length - 1]!).toFixed(2)} cm, largest step-to-step rise ${(1000 * maxRise).toFixed(3)} mm`);
    expect(handDrop[handDrop.length - 1]! - handDrop[0]!).toBeGreaterThan(0.03);
    expect(maxRise).toBeLessThan(0.0005); // monotonic up to 0.5 mm of solver noise
  });
});
