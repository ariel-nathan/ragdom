/**
 * (c) Clamping vs. the physics limits on the real world. Poses clamped with
 * clampPoseToLimits must settle with ~0 limit violation (diagnostics), and
 * targets just outside a limit must be stopped by the physics where the
 * behaviour-side clamp predicts (i.e. our clamp model == the backend's).
 */
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import { createWorld } from '../../../src/world/index.js';
import type { Character, World } from '../../../src/world/types.js';
import {
  clampJointToLimits, clampPoseToLimits, createHoldPose, createPose, createRng, jointDofs, setJointAngles,
} from '../../../src/behaviours/index.js';
import { DEG, quatAngle, readStates, report, simDelta, spawnPinned } from './helpers.js';

interface OutsideCase {
  readonly joint: string;
  readonly angles: Readonly<Record<string, number>>; // degrees
  ch?: Character;
  requested?: Float32Array;
  clamped?: Float32Array;
}
const OUTSIDE: OutsideCase[] = [
  { joint: 'knee_l', angles: { flexion: 150 } },
  { joint: 'elbow_r', angles: { flexion: 160 } },
  { joint: 'hip_l', angles: { flexion: 135 } },
  { joint: 'hip_r', angles: { abduction: 75 } },
  { joint: 'hip_l', angles: { flexion: -35 } },
  { joint: 'shoulder_l', angles: { flexion: -80 } }, // extension (flexion is not limited before ~180 since the rig widened it)
  { joint: 'shoulder_r', angles: { abduction: 100, flexion: -75 } },
  { joint: 'ankle_r', angles: { dorsiflexion: 35 } },
  { joint: 'neck', angles: { rotation: 62 } },
  { joint: 'lumbar', angles: { flexion: 45, lateralBend: 35 } },
  // (wrist FLEXION 85 would curl the hand into the thigh: self-contact, not a limit test)
  { joint: 'wrist_l', angles: { flexion: -85 } },
];

let world: World;
const randomChars: { ch: Character; correction: number }[] = [];

beforeAll(async () => {
  world = await createWorld({ seed: 2 });
  // random targets (well outside the limits on many joints), clamped by clampPoseToLimits
  const rng = createRng(4);
  for (let k = 0; k < 6; k++) {
    const ch = spawnPinned(world, 3 * k, 1.3, 0);
    const rig = ch.rig;
    const pose = createPose(rig);
    for (let j = 0; j < rig.jointCount; j++) {
      const a: Record<string, number> = {};
      for (const d of jointDofs(rig, j)) a[d] = rng.range(-1.6, 1.6);
      setJointAngles(rig, pose, j, a, false);
    }
    const correction = clampPoseToLimits(rig, pose);
    ch.behaviours.start(createHoldPose({ id: 'clamped', pose }), { tone: 1 });
    randomChars.push({ ch, correction });
  }
  OUTSIDE.forEach((c, i) => {
    const ch = spawnPinned(world, 3 * i, 1.3, 6);
    const rig = ch.rig;
    const requested = createPose(rig);
    const rad: Record<string, number> = {};
    for (const [k, v] of Object.entries(c.angles)) rad[k] = v * DEG;
    setJointAngles(rig, requested, c.joint, rad, false);
    const clamped = Float32Array.from(requested);
    clampJointToLimits(rig, clamped, rig.jointIndex(c.joint));
    // the behaviour sends the UNCLAMPED target: the physics must stop it
    ch.behaviours.start(createHoldPose({ id: 'outside', pose: requested }), { tone: 1 });
    Object.assign(c, { ch, requested, clamped });
  });
  for (let k = 0; k < 120; k++) world.step();
}, 60_000);

afterAll(() => world?.dispose());

describe('(c) clamping vs. physics limits', () => {
  it('poses clamped by clampPoseToLimits settle with ~0 limit violation', () => {
    report('\n(c1) random targets clamped by clampPoseToLimits, held 2 s');
    for (const { ch, correction } of randomChars) {
      const d = ch.diagnostics();
      report(`  clamp correction ${(correction / DEG).toFixed(1)} deg -> maxLimitViolation ${d.maxLimitViolationDeg.toFixed(3)} deg, maxPoseErr ${d.maxPoseErrorDeg.toFixed(2)} deg`);
      expect(correction).toBeGreaterThan(20 * DEG);
      expect(d.hasNaN).toBe(false);
      // random poses press limbs into each other: contact can push a joint a fraction of a degree past its limit
      expect(d.maxLimitViolationDeg).toBeLessThan(0.5);
    }
  });

  it('targets outside a limit are stopped by the physics where clampJointToLimits predicts', () => {
    report('\n(c2) unclamped targets outside the limits, held 2 s (angles = joint delta D, deg)');
    report('  joint      requested                         | request->clamp | sim->clamp | sim->request | diag limit viol');
    for (const c of OUTSIDE) {
      const ch = c.ch!;
      const rig = ch.rig;
      const j = rig.jointIndex(c.joint);
      const D = simDelta(rig, readStates(world, ch), j);
      const toClamp = quatAngle(D, 0, c.clamped!, 4 * j) / DEG;
      const toReq = quatAngle(D, 0, c.requested!, 4 * j) / DEG;
      const gap = quatAngle(c.requested!, 4 * j, c.clamped!, 4 * j) / DEG;
      const d = ch.diagnostics();
      report(`  ${c.joint.padEnd(10)} ${JSON.stringify(c.angles).padEnd(33)} | ${gap.toFixed(2).padStart(14)} | ${toClamp.toFixed(2).padStart(10)} | ${toReq.toFixed(2).padStart(12)} | ${d.maxLimitViolationDeg.toFixed(3)}`);
      expect(gap, c.joint).toBeGreaterThan(5); // really outside
      expect(toClamp, c.joint).toBeLessThan(Math.min(4, 0.5 * gap)); // stopped where our clamp says (gravity sag only)
      expect(toReq, c.joint).toBeGreaterThan(gap - 4); // and visibly NOT at the requested target
      expect(d.maxLimitViolationDeg, c.joint).toBeLessThan(1);
    }
  });
});
