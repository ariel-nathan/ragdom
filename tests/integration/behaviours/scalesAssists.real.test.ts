/**
 * (f) toneScale / torqueScale layers have the documented multiplicative effect,
 * measured as the steady-state sag of horizontally held arms (tPose, pelvis
 * pinned). (g) An assist layer pushing up on the pelvis with the body weight
 * cancels the fall of an unpinned limp character, and diagnostics report it.
 */
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import { STATE_STRIDE } from '../../../src/core/types.js';
import { createWorld } from '../../../src/world/index.js';
import type { Character, World } from '../../../src/world/types.js';
import { defineBehaviour, getJointAngles, holdPose, limp, namedPose } from '../../../src/behaviours/index.js';
import { DEG, readStates, report, simDelta, spawnPinned } from './helpers.js';

const scaler = defineBehaviour({
  id: 'scaler',
  doc: 'Writes constant toneScale / torqueScale (test helper).',
  params: {
    tone: { default: 1, min: 0, max: 4, doc: 'toneScale' },
    torque: { default: 1, min: 0, max: 4, doc: 'torqueScale' },
  },
  create(p) {
    return {
      update(ctx) {
        ctx.out.toneScale.fill(p.tone);
        ctx.out.torqueScale.fill(p.torque);
        return 'running';
      },
    };
  },
});

const G = 9.81;
const lift = defineBehaviour({
  id: 'lift',
  doc: 'Pushes the pelvis up with the whole body weight (test helper).',
  params: {},
  create(_p, rig) {
    const f: [number, number, number] = [0, rig.totalMass * G, 0];
    return {
      update(ctx) {
        ctx.out.assists.addForce(rig.pelvis, f);
        return 'running';
      },
    };
  },
});

interface ScaleCase {
  readonly name: string;
  readonly tone: number;
  readonly scalers: readonly { tone?: number; torque?: number }[];
  ch?: Character;
  sag?: number;
}
const CASES: ScaleCase[] = [
  { name: 'baseline tone 1', tone: 1, scalers: [] },
  { name: 'toneScale 0.5', tone: 1, scalers: [{ tone: 0.5 }] },
  { name: 'tone 0.5', tone: 0.5, scalers: [] },
  { name: 'toneScale 0.5 x 0.5', tone: 1, scalers: [{ tone: 0.5 }, { tone: 0.5 }] },
  { name: 'tone 0.25', tone: 0.25, scalers: [] },
  { name: 'torqueScale 0.5', tone: 1, scalers: [{ torque: 0.5 }] },
  { name: 'torqueScale 0.05', tone: 1, scalers: [{ torque: 0.05 }] },
  { name: 'torqueScale 0.25 x 0.2', tone: 1, scalers: [{ torque: 0.25 }, { torque: 0.2 }] },
];

let world: World;
let assisted: Character, falling: Character;
const com = (ch: Character): { y: number; vy: number } => {
  const s = readStates(world, ch);
  let m = 0, y = 0, vy = 0;
  for (let i = 0; i < ch.rig.partCount; i++) {
    const mi = ch.rig.partMass[i]!;
    m += mi;
    y += mi * s[STATE_STRIDE * i + 1]!;
    vy += mi * s[STATE_STRIDE * i + 8]!;
  }
  return { y: y / m, vy: vy / m };
};
let com0 = { assisted: { y: 0, vy: 0 }, falling: { y: 0, vy: 0 } };
let com1 = { assisted: { y: 0, vy: 0 }, falling: { y: 0, vy: 0 } };
let assistForce = 0;

beforeAll(async () => {
  world = await createWorld({ seed: 6 });
  CASES.forEach((c, i) => {
    const ch = spawnPinned(world, 3 * i);
    ch.behaviours.start(holdPose, { pose: 'tPose', tone: c.tone }, { fadeIn: 0 });
    for (const s of c.scalers) ch.behaviours.start(scaler, s, { regions: ['arm_l', 'arm_r'], fadeIn: 0 });
    c.ch = ch;
  });
  // (g) high up, no ground: limp + lift vs. limp only
  assisted = world.spawnCharacter({ position: [0, 20, 10] });
  assisted.behaviours.start(limp, {}, { fadeIn: 0 });
  assisted.behaviours.start(lift, {}, { fadeIn: 0 });
  falling = world.spawnCharacter({ position: [4, 20, 10] });
  falling.behaviours.start(limp, {}, { fadeIn: 0 });
  com0 = { assisted: com(assisted), falling: com(falling) };
  for (let k = 0; k < 120; k++) {
    world.step();
    if (k === 59) com1 = { assisted: com(assisted), falling: com(falling) };
  }
  assistForce = assisted.diagnostics().assistForce;
  for (const c of CASES) {
    const ch = c.ch!;
    const rig = ch.rig;
    const s = readStates(world, ch);
    const pose = new Float32Array(rig.jointCount * 4);
    const target = namedPose(rig, 'tPose'); // arms horizontal: abduction 90 deg minus the rest arm's abduction
    let sag = 0;
    for (const side of ['shoulder_l', 'shoulder_r'] as const) {
      const j = rig.jointIndex(side);
      pose.set(simDelta(rig, s, j), 4 * j);
      sag += (getJointAngles(rig, target, side).abduction - getJointAngles(rig, pose, side).abduction) / 2;
    }
    c.sag = sag;
  }
}, 60_000);

afterAll(() => world?.dispose());

const sag = (name: string): number => CASES.find((c) => c.name === name)!.sag!;

describe('(f) toneScale / torqueScale on real physics', () => {
  it('reports the steady-state sag of horizontal arms', () => {
    report('\n(f) steady-state shoulder sag of tPose arms after 2 s (deg, mean of both sides)');
    for (const c of CASES) report(`  ${c.name.padEnd(24)} ${(c.sag! / DEG).toFixed(2)}`);
    expect(sag('baseline tone 1') / DEG).toBeGreaterThan(0.5);
  });

  it('toneScale multiplies the tone (k = stiffness · tone · toneScale)', () => {
    const r = sag('toneScale 0.5') / sag('baseline tone 1');
    expect(r).toBeGreaterThan(1.7);
    expect(r).toBeLessThan(2.4);
    expect(Math.abs(sag('toneScale 0.5') / sag('tone 0.5') - 1)).toBeLessThan(0.05);
    expect(Math.abs(sag('toneScale 0.5 x 0.5') / sag('tone 0.25') - 1)).toBeLessThan(0.05); // layers multiply
  });

  it('torqueScale caps the torque (max = jointMaxTorque · torqueScale) and multiplies across layers', () => {
    expect(Math.abs(sag('torqueScale 0.5') / sag('baseline tone 1') - 1)).toBeLessThan(0.05); // 45 N·m is enough: no effect
    // 4.5 N·m cannot hold the ~9.4 N·m gravity torque of a horizontal arm: it sags until the torques balance
    expect(sag('torqueScale 0.05')).toBeGreaterThan(10 * sag('baseline tone 1'));
    expect(Math.abs(sag('torqueScale 0.25 x 0.2') / sag('torqueScale 0.05') - 1)).toBeLessThan(0.05);
  });
});

describe('(g) assists on real physics', () => {
  it('an upward body-weight force on the pelvis cancels the fall of a limp character', () => {
    const dyA = com1.assisted.y - com0.assisted.y, dyF = com1.falling.y - com0.falling.y;
    report(`\n(g) after 1 s: COM drop assisted ${(100 * -dyA).toFixed(2)} cm (vy ${com1.assisted.vy.toFixed(3)} m/s), free-falling ${(100 * -dyF).toFixed(1)} cm (vy ${com1.falling.vy.toFixed(2)} m/s); diagnostics().assistForce ${assistForce.toFixed(2)} N (M·g = ${(assisted.rig.totalMass * G).toFixed(2)} N)`);
    expect(dyF).toBeLessThan(-4.5); // ½·g·t² = 4.9 m
    expect(Math.abs(dyA)).toBeLessThan(0.05);
    expect(Math.abs(com1.assisted.vy)).toBeLessThan(0.1);
    expect(assistForce).toBeCloseTo(assisted.rig.totalMass * G, 1);
    expect(falling.diagnostics().assistForce).toBe(0);
  });
});
