/**
 * Joint-limit reachability spec (tests/core/reachSpec.ts, anatomical angles with
 * sources), checked
 *   1. on the analytic limit model (src/rig/limits.ts, which src/behaviours mirrors), and
 *   2. on the real Jolt constraints: a pinned, weightless character (self-collision
 *      off, so only the joint limits can stop it) is driven to every pose by its
 *      muscles; MUST-REACH poses must be reached with ~0 limit violation, and
 *      MUST-NOT-REACH poses must be stopped by the physics at the modelled limit.
 * Limb cases run on both sides with the same anatomical numbers. The spec is per joint of the two-segment constraint
 * table (humanoidBase.ts); the stock body's split spine derives its pair ranges from it (tests/core/spine4.test.ts).
 */
import { beforeAll, describe, expect, it } from 'vitest';
import { STATE_STRIDE } from '../../src/core/types.js';
import { DEG, qAngleBetween, qConj, qMul, type Q4 } from '../../src/core/math.js';
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { HUMANOID_BASE } from '../../src/rig/humanoidBase.js';
import { createLimitFrames, jointDelta, limitViolationDelta, type JointLimitFrame } from '../../src/rig/limits.js';
import type { RigInfo } from '../../src/rig/types.js';
import { createWorldWith } from '../../src/world/createWorld.js';
import { createStubBehaviourStack, createStubRng, createStubSensorSystem, type StubBehaviourStack } from '../../src/world/stubs.js';
import type { Character, World } from '../../src/world/types.js';
import { evalChainBounds, evalMustNotReach, evalMustReach } from './reachEval.js';
import { CHAIN_BOUNDS, MUST_NOT_REACH, MUST_REACH, anatDelta, inRestFrame, isMidline, sideName, type ReachCase } from './reachSpec.js';

const rig: RigInfo = createRigInfo(HUMANOID_BASE);

describe('reachability: analytic limit model', () => {
  it('MUST-REACH: every pose has 0 limit violation (both sides)', () => {
    const bad = evalMustReach(rig).filter((r) => r.violation > 1e-3).map((r) => `${r.side > 0 ? 'L' : 'R'} ${r.name}: ${r.violation.toFixed(2)} deg at ${r.worst}`);
    expect(bad).toEqual([]);
  });
  it('MUST-NOT-REACH: every pose violates the limits by at least its margin (both sides)', () => {
    const bad = evalMustNotReach(rig).filter((r) => r.violation < r.margin).map((r) => `${r.side > 0 ? 'L' : 'R'} ${r.name}: ${r.violation.toFixed(2)} < ${r.margin}`);
    expect(bad).toEqual([]);
  });
  it('MUST-NOT-REACH chains: summed pure reach stays below bound - margin', () => {
    const bad = evalChainBounds(rig).filter((r) => r.reach > r.bound - r.margin).map((r) => `${r.name}: ${r.reach.toFixed(1)} > ${r.bound - r.margin}`);
    expect(bad).toEqual([]);
  });
  it('left and right limits are mirror images (same violation for every case)', () => {
    const r = evalMustNotReach(rig);
    for (const c of MUST_NOT_REACH) {
      const v = r.filter((x) => x.name === c.name);
      if (v.length === 2) expect(Math.abs(v[0]!.violation - v[1]!.violation)).toBeLessThan(1e-3);
    }
  });
});

// ---------------------------------------------------------------------------------------------
// physics
// ---------------------------------------------------------------------------------------------
const STEPS = 75; // 1.25 s at 60 Hz
const TRACK_TOL = 2.5; // deg: reached pose within this of the target
const LIMIT_TOL = 1.5; // deg: Jolt's (soft, position-iterated) limits may be exceeded by this under full motor torque

interface Bench { w: World; c: Character; frames: JointLimitFrame[]; states: Float32Array }
let bench: Bench;

beforeAll(async () => {
  const createWorld = createWorldWith({ createSensorSystem: createStubSensorSystem, createBehaviourStack: createStubBehaviourStack, createRng: createStubRng, allowSleep: false });
  const w = await createWorld();
  const c = w.spawnCharacter({ position: [0, 1.5, 0], definition: HUMANOID_BASE }); // the two-segment constraint table the spec is written for
  c.setPinned(c.rig.pelvis, true);
  for (let i = 0; i < c.bodies.length; i++) {
    w.backend.setGravityFactor(c.bodies[i]!, 0);
    for (let k = i + 1; k < c.bodies.length; k++) w.backend.setPairCollision(c.bodies[i]!, c.bodies[k]!, false);
  }
  bench = { w, c, frames: createLimitFrames(c.rig), states: new Float32Array(c.rig.partCount * STATE_STRIDE) };
});

/** Drive the given joint deltas (others at rest) and return the reached deltas. */
function drive(targets: Map<number, Q4>): Map<number, Q4> {
  const { w, c, frames, states } = bench;
  const s = c.behaviours as StubBehaviourStack;
  c.reset([0, 1.5, 0], 0);
  c.setPinned(c.rig.pelvis, true);
  const pose = s.frame.pose;
  for (let j = 0; j < c.rig.jointCount; j++) {
    const q = targets.get(j) ?? [0, 0, 0, 1];
    pose.set(q, 4 * j);
  }
  s.frame.tone.fill(2);
  s.frame.torqueScale.fill(1);
  for (let i = 0; i < STEPS; i++) w.step();
  w.backend.readStates(c.bodies, states);
  const out = new Map<number, Q4>();
  for (const j of targets.keys()) {
    const ch = c.rig.jointChild[j]!, pa = c.rig.partParent[ch]!;
    const rot = (p: number): Q4 => [states[p * STATE_STRIDE + 3]!, states[p * STATE_STRIDE + 4]!, states[p * STATE_STRIDE + 5]!, states[p * STATE_STRIDE + 6]!];
    out.set(j, jointDelta(frames[j]!, qMul(qConj(rot(pa)), rot(ch))));
  }
  return out;
}

const sidesOf = (c: ReachCase): number[] => (c.joints.every((j) => isMidline(j.cls)) ? [1] : [1, -1]);
function targetsOf(c: ReachCase, side: number): Map<number, Q4> {
  const m = new Map<number, Q4>();
  for (const j of c.joints) {
    const ji = rig.jointIndex(sideName(j.joint, side, isMidline(j.cls)));
    m.set(ji, inRestFrame(rig, ji, j.cls, j.delta(side)));
  }
  return m;
}

describe('reachability: Jolt constraints (pinned weightless character)', () => {
  it('MUST-REACH poses are reached (error <= 2.5 deg) with ~0 limit violation', () => {
    const bad: string[] = [];
    for (const c of MUST_REACH) {
      for (const side of sidesOf(c)) {
        const t = targetsOf(c, side);
        const got = drive(t);
        for (const [j, q] of t) {
          const err = qAngleBetween(q, got.get(j)!) / DEG;
          const viol = limitViolationDelta(bench.frames[j]!, got.get(j)!) / DEG;
          if (err > TRACK_TOL || viol > LIMIT_TOL) bad.push(`${side > 0 ? 'L' : 'R'} ${c.name} @${rig.jointNames[j]}: error ${err.toFixed(2)}, violation ${viol.toFixed(2)}`);
        }
      }
    }
    expect(bad).toEqual([]);
  }, 120_000);

  it('MUST-NOT-REACH poses are stopped by the physics at the modelled limit', () => {
    const bad: string[] = [];
    for (const c of MUST_NOT_REACH) {
      for (const side of sidesOf(c)) {
        const t = targetsOf(c, side);
        const got = drive(t);
        for (const [j, q] of t) {
          const viol = limitViolationDelta(bench.frames[j]!, got.get(j)!) / DEG;
          const short = qAngleBetween(q, got.get(j)!) / DEG;
          if (viol > LIMIT_TOL || short < c.margin - LIMIT_TOL) bad.push(`${side > 0 ? 'L' : 'R'} ${c.name} @${rig.jointNames[j]}: reached-pose violation ${viol.toFixed(2)}, distance to target ${short.toFixed(2)}`);
        }
      }
    }
    expect(bad).toEqual([]);
  }, 120_000);

  it('MUST-NOT-REACH chains: driving every joint of the chain past its limit stays below bound - margin', () => {
    const bad: string[] = [];
    for (const b of CHAIN_BOUNDS) {
      const t = new Map<number, Q4>();
      const per = (b.bound / b.joints.length) * 1.3; // each joint asked for more than its share
      for (const j of b.joints) {
        const a = [0, 0, 0];
        a[b.dof] = b.sign * per;
        t.set(rig.jointIndex(j), anatDelta(b.cls, 1, a));
      }
      const got = drive(t);
      let sum = 0;
      for (const [j] of t) {
        const q = got.get(j)!;
        sum += qAngleBetween([0, 0, 0, 1], q) / DEG;
        const viol = limitViolationDelta(bench.frames[j]!, q) / DEG;
        if (viol > LIMIT_TOL) bad.push(`${b.name} @${rig.jointNames[j]}: violation ${viol.toFixed(2)}`);
      }
      if (sum > b.bound - b.margin + LIMIT_TOL) bad.push(`${b.name}: reached ${sum.toFixed(1)}`);
    }
    expect(bad).toEqual([]);
  }, 60_000);
});
