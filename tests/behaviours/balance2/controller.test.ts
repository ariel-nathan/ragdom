/**
 * bodyBalanceB controller on a static sensor frame (no physics): public face, outputs, determinism.
 * Physics behaviour (stages, pushes) is covered in tests/integration/balance2.
 */
import { describe, expect, it } from 'vitest';
import { createBehaviourStack, createRng, describeBehaviour, type ControlFrame } from '../../../src/behaviours/index.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import { LIBRARY } from '../../../src/behaviours/library/index.js';
import { buildRig, DT, neutralSensors, noWorld } from '../fixtures.js';

const rig = buildRig();

function runFrames(n: number, params: Record<string, number | boolean> = {}, seed = 7): { frame: ControlFrame; events: string[]; poses: Float32Array[] } {
  const stack = createBehaviourStack(rig, createRng(seed));
  stack.start(bodyBalanceB, params);
  const sensors = neutralSensors(rig);
  let frame!: ControlFrame;
  const events: string[] = [];
  const poses: Float32Array[] = [];
  for (let k = 0; k < n; k++) {
    frame = stack.update(sensors, noWorld, k * DT, DT);
    for (const e of stack.events) events.push(e.type);
    poses.push(Float32Array.from(frame.pose as ArrayLike<number>));
  }
  return { frame, events, poses };
}

describe('bodyBalanceB public face', () => {
  it("is registered as 'bodyBalanceB' with documented params and works with defaults", () => {
    expect(bodyBalanceB.id).toBe('bodyBalanceB');
    expect(LIBRARY.map((d) => d.id)).toContain('bodyBalanceB');
    const desc = describeBehaviour(bodyBalanceB);
    expect(desc.params.length).toBeGreaterThan(10);
    for (const p of desc.params) expect(p.doc.length).toBeGreaterThan(10);
    const names = desc.params.map((p) => p.name);
    for (const n of ['strength', 'stepTrigger', 'maxSteps', 'stanceWidth', 'feedForward']) expect(names).toContain(n);
  });

  it('standing on a static neutral frame: no step / balanceLost events, finite pose, feed-forward is torque pairs only', () => {
    const { frame, events } = runFrames(120);
    expect(events).not.toContain('step');
    expect(events).not.toContain('balanceLost');
    for (let i = 0; i < frame.pose.length; i++) expect(Number.isFinite(frame.pose[i]!)).toBe(true);
    const a = frame.assists;
    expect(a.count).toBeGreaterThan(0); // gravity compensation / stance forces as internal torques
    const net = [0, 0, 0];
    for (let i = 0; i < a.count; i++) {
      expect(a.kind[i]).toBe(1);
      for (let k = 0; k < 3; k++) net[k]! += a.vector[3 * i + k]!;
    }
    for (let k = 0; k < 3; k++) expect(Math.abs(net[k]!)).toBeLessThan(1e-2);
  });

  it('feedForward = 0 writes no assists at all', () => {
    const { frame } = runFrames(30, { feedForward: 0 });
    expect(frame.assists.count).toBe(0);
  });

  it('is deterministic for a seed (identical pose sequences)', () => {
    const a = runFrames(90, {}, 3).poses, b = runFrames(90, {}, 3).poses;
    for (let k = 0; k < a.length; k++) expect(Array.from(a[k]!)).toEqual(Array.from(b[k]!));
  });
});
