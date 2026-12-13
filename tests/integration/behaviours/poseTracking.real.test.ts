/**
 * (b) Pose convention end to end on the real world (Jolt + muscles): every
 * named pose and single-joint anatomical commands on both sides are held by
 * holdPose at tone 1 for 1.5 s with the pelvis pinned 1.3 m up, then the
 * simulated part orientations/positions are compared with forwardKinematics of
 * the (clamped) commanded pose. All cases run side by side in one world.
 */
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import { createWorld } from '../../../src/world/index.js';
import type { Character, World } from '../../../src/world/types.js';
import type { PoseArray } from '../../../src/rig/types.js';
import { clampPoseToLimits, createHoldPose, definePose, namedPose, POSE_NAMES, type PoseSpec } from '../../../src/behaviours/index.js';
import { partPos, readStates, report, spawnPinned, trackingError, type TrackingError } from './helpers.js';

interface Case {
  readonly name: string;
  readonly spec: PoseSpec | null;
  readonly named?: (typeof POSE_NAMES)[number];
  /** Gravity-loaded / self-colliding cases get a looser bound (see thresholds below). */
  ch?: Character;
  pose?: PoseArray;
  err?: TrackingError;
  diag?: { pose: number; limit: number };
}

const SINGLE: readonly [string, string, number][] = [
  ['hip', 'flexion', 60], ['hip', 'abduction', 30], ['knee', 'flexion', 90], ['shoulder', 'flexion', 90],
  ['shoulder', 'abduction', 90], ['elbow', 'flexion', 90], ['ankle', 'dorsiflexion', 15],
];
const cases: Case[] = [
  ...POSE_NAMES.map((n): Case => ({ name: n, spec: null, named: n })),
  ...SINGLE.flatMap(([j, dof, v]) => (['l', 'r'] as const).map((s): Case => ({ name: `${j}_${s} ${dof} ${v}`, spec: { [`${j}_${s}`]: { [dof]: v } } }))),
  { name: 'lumbar flexion 20', spec: { lumbar: { flexion: 20 } } },
  { name: 'neck rotation 30', spec: { neck: { rotation: 30 } } },
  { name: 'neck rotation -30', spec: { neck: { rotation: -30 } } },
];

let world: World;
const STEPS = 90; // 1.5 s

beforeAll(async () => {
  world = await createWorld({ seed: 1 });
  cases.forEach((c, i) => {
    const ch = spawnPinned(world, 3 * i);
    const pose = c.named ? namedPose(ch.rig, c.named) : definePose(ch.rig, c.spec!);
    clampPoseToLimits(ch.rig, pose); // no-op for valid specs (definePose throws otherwise)
    ch.behaviours.start(createHoldPose({ id: `hold:${c.name}`, pose }), { tone: 1 });
    c.ch = ch;
    c.pose = pose;
  });
  for (let k = 0; k < STEPS; k++) world.step();
  for (const c of cases) {
    const ch = c.ch!;
    const joint = c.spec ? Object.keys(c.spec)[0]! : null;
    c.err = trackingError(ch.rig, c.pose!, readStates(world, ch), joint);
    const d = ch.diagnostics();
    c.diag = { pose: d.maxPoseErrorDeg, limit: d.maxLimitViolationDeg };
    expect(d.hasNaN).toBe(false);
  }
  report('\n(b) pose tracking after 1.5 s, holdPose tone 1, pelvis pinned at 1.3 m');
  report('case                         | max ang err (deg) [part] subtree | hand L/R (cm)   | foot L/R (cm)   | diag pose err / limit viol (deg)');
  for (const c of cases) {
    const e = c.err!;
    report(`${c.name.padEnd(28)} | ${e.maxAngDeg.toFixed(2).padStart(6)} [${e.worstPart.padEnd(12)}] ${e.subtreeAngDeg.toFixed(2).padStart(5)} | ${(100 * e.handL).toFixed(1).padStart(5)} / ${(100 * e.handR).toFixed(1).padStart(5)} | ${(100 * e.footL).toFixed(1).padStart(5)} / ${(100 * e.footR).toFixed(1).padStart(5)} | ${c.diag!.pose.toFixed(2)} / ${c.diag!.limit.toFixed(3)}`);
  }
}, 60_000);

afterAll(() => world?.dispose());

describe('(b) pose convention end to end', () => {
  it('every case tracks the FK prediction (gravity sag and self-contact only)', () => {
    for (const c of cases) {
      const e = c.err!;
      // Remaining error is the static sag of a PD drive under gravity (no feed-forward): worst for
      // horizontal arms (tPose / shoulder abduction 90: ~4-5 deg, hand ~6-7 cm). Exception: hip
      // abduction 30 swings the thigh into the hanging hand (non-adjacent parts collide), which
      // pushes the arm (~9 deg at the hand); the commanded leg itself tracks (subtree check below).
      const contact = c.name.startsWith('hip_') && c.name.includes('abduction');
      expect(e.maxAngDeg, c.name).toBeLessThan(contact ? 12 : 6);
      expect(Math.max(e.handL, e.handR, e.footL, e.footR), c.name).toBeLessThan(contact ? 0.1 : 0.08);
      expect(e.subtreeAngDeg, c.name).toBeLessThan(6);
      expect(c.diag!.limit, c.name).toBeLessThan(0.05);
    }
  });

  it('anatomical meaning holds physically on both sides', () => {
    const get = (name: string): Case => cases.find((c) => c.name === name)!;
    const rel = (c: Case, part: string): number[] => {
      const s = readStates(world, c.ch!);
      const p = partPos(c.ch!.rig, s, part), pel = partPos(c.ch!.rig, s, 'pelvis');
      return [p[0] - pel[0], p[1] - pel[1], p[2] - pel[2]];
    };
    // right hip flexion moves the right thigh toward +Z; left likewise
    expect(rel(get('hip_r flexion 60'), 'thigh_r')[2]).toBeGreaterThan(0.15);
    expect(rel(get('hip_l flexion 60'), 'thigh_l')[2]).toBeGreaterThan(0.15);
    // right shoulder abduction moves the arm toward -X, left toward +X
    expect(rel(get('shoulder_r abduction 90'), 'hand_r')[0]).toBeLessThan(-0.6);
    expect(rel(get('shoulder_l abduction 90'), 'hand_l')[0]).toBeGreaterThan(0.6);
    // abduction of the hips: feet outward
    expect(rel(get('hip_r abduction 30'), 'foot_r')[0]).toBeLessThan(-0.4);
    expect(rel(get('hip_l abduction 30'), 'foot_l')[0]).toBeGreaterThan(0.4);
    // knee flexion: feet go back; elbow flexion: hands forward; shoulder flexion: hands forward
    expect(rel(get('knee_r flexion 90'), 'foot_r')[2]).toBeLessThan(-0.3);
    expect(rel(get('elbow_l flexion 90'), 'hand_l')[2]).toBeGreaterThan(0.2);
    expect(rel(get('shoulder_r flexion 90'), 'hand_r')[2]).toBeGreaterThan(0.5);
    // neck rotation +30 turns the head toward the character's left (+X)
    const s = readStates(world, get('neck rotation 30').ch!);
    const hi = 13 * get('neck rotation 30').ch!.rig.head;
    const [x, y, z, w] = [s[hi + 3]!, s[hi + 4]!, s[hi + 5]!, s[hi + 6]!];
    const faceX = 2 * (x * z + w * y); // world X of the head's local +Z
    expect(faceX).toBeGreaterThan(0.35);
  });
});
