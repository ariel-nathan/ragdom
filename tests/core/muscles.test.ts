import { describe, expect, it } from 'vitest';
import { POSE_STRIDE } from '../../src/core/types.js';
import { DEG, qAngleBetween, qAxisAngle, qMul, qRotate } from '../../src/core/math.js';
import { createWorldWith } from '../../src/world/createWorld.js';
import { createStubBehaviourStack, createStubRng, createStubSensorSystem, type StubBehaviourStack } from '../../src/world/stubs.js';
import type { Character, World } from '../../src/world/types.js';

const createWorld = createWorldWith({
  createSensorSystem: createStubSensorSystem,
  createBehaviourStack: createStubBehaviourStack,
  createRng: createStubRng,
  allowSleep: false,
});

/** World with one character whose pelvis is pinned 0.5 m up (feet clear of the ground). */
async function pinnedWorld(): Promise<{ w: World; c: Character; stack: StubBehaviourStack }> {
  const w = await createWorld();
  w.addStatic({ shape: { kind: 'box', halfExtents: [20, 1, 20] }, position: [0, -1, 0] });
  const c = w.spawnCharacter({ position: [0, 0.5, 0] });
  c.setPinned('pelvis', true);
  return { w, c, stack: c.behaviours as StubBehaviourStack };
}

function partRot(w: World, c: Character, part: number): number[] {
  const poses = w.readPoses();
  const k = w.bodyViews.findIndex((v) => v.body === c.bodies[part]) * POSE_STRIDE;
  return Array.from(poses.subarray(k + 3, k + 7));
}
const restRot = (c: Character, part: number): number[] => Array.from(c.rig.partRestRotation.subarray(part * 4, part * 4 + 4));
const setDelta = (s: StubBehaviourStack, j: number, q: number[]): void => s.frame.pose.set(q, j * 4);
const run = (w: World, n: number): void => {
  for (let i = 0; i < n; i++) w.step();
};

describe('muscles', () => {
  it('hip D = -30 deg about +X flexes the thigh forward 30 +- 2 deg (pelvis pinned)', async () => {
    const { w, c, stack } = await pinnedWorld();
    const hip = c.rig.jointIndex('hip_l');
    const thigh = c.rig.partIndex('thigh_l');
    const D = qAxisAngle([1, 0, 0], -30 * DEG);
    setDelta(stack, hip, D);
    run(w, 120);
    const q = partRot(w, c, thigh);
    // whole rotation matches D·Rc0 (pelvis at rest) within 2 deg
    expect(qAngleBetween(q, qMul(D, restRot(c, thigh))) / DEG).toBeLessThan(2);
    // and the thigh's long axis now points forward-down at ~30 deg from vertical
    const down = qRotate(qMul(q, [-restRot(c, thigh)[0]!, -restRot(c, thigh)[1]!, -restRot(c, thigh)[2]!, restRot(c, thigh)[3]!]), [0, -1, 0]);
    const flex = Math.atan2(down[2], -down[1]) / DEG;
    expect(flex).toBeGreaterThan(28);
    expect(flex).toBeLessThan(32);
    w.dispose();
  });

  it('tone 0 is limp: a 90 deg shoulder target is not reached; tone 1 reaches it', async () => {
    const { w, c, stack } = await pinnedWorld();
    const sh = c.rig.jointIndex('shoulder_l');
    const ua = c.rig.partIndex('upperarm_l');
    const D = qAxisAngle([1, 0, 0], -90 * DEG);
    setDelta(stack, sh, D);
    const target = qMul(qMul(qMul(partRot(w, c, c.rig.partIndex('clavicle_l')), [-restRot(c, c.rig.partIndex('clavicle_l'))[0]!, -restRot(c, c.rig.partIndex('clavicle_l'))[1]!, -restRot(c, c.rig.partIndex('clavicle_l'))[2]!, restRot(c, c.rig.partIndex('clavicle_l'))[3]!]), D), restRot(c, ua));
    stack.frame.tone.fill(0);
    run(w, 90);
    expect(qAngleBetween(partRot(w, c, ua), target) / DEG).toBeGreaterThan(60);
    stack.frame.tone.fill(1);
    run(w, 120);
    expect(c.diagnostics().maxPoseErrorDeg).toBeLessThan(6);
    w.dispose();
  });

  it('torqueScale limits strength: 5 % torque cannot hold the arm forward', async () => {
    const { w, c, stack } = await pinnedWorld();
    const sh = c.rig.jointIndex('shoulder_l');
    setDelta(stack, sh, qAxisAngle([1, 0, 0], -90 * DEG));
    run(w, 120);
    const strong = c.diagnostics().maxPoseErrorDeg;
    stack.frame.torqueScale.fill(0.05);
    run(w, 120);
    const weak = c.diagnostics().maxPoseErrorDeg;
    expect(strong).toBeLessThan(6);
    expect(weak).toBeGreaterThan(30);
    w.dispose();
  });

  it('assists are applied and summed', async () => {
    const { w, c, stack } = await pinnedWorld();
    stack.frame.assists.addForce(c.rig.head, [0, 30, 40]);
    stack.frame.assists.addTorque(c.rig.chest, [0, 2, 0]);
    w.step();
    const d = c.diagnostics();
    expect(d.assistForce).toBeCloseTo(50, 4);
    expect(d.assistTorque).toBeCloseTo(2, 4);
    stack.frame.assists.clear();
    w.step();
    expect(c.diagnostics().assistForce).toBe(0);
    w.dispose();
  });
});
