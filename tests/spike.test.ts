import { describe, expect, it } from 'vitest';
import { FRAME_STRIDE } from '../src/contract/phase0.js';
import { createSpikeSim, createSpikeSimInternal, HUMANOID_TOTAL_MASS, loadJolt } from '../src/spike/index.js';

const DT = 1 / 60;

describe('Jolt humanoid spike', () => {
  it('creates and disposes 1 and 3 characters', async () => {
    for (const characters of [1, 3]) {
      const sim = await createSpikeSim({ characters });
      const chars = new Set(sim.bodies.filter((b) => b.role === 'character').map((b) => b.character));
      expect(chars.size).toBe(characters);
      expect(sim.bodies.filter((b) => b.role === 'static')).toHaveLength(1);
      sim.bodies.forEach((b, i) => expect(b.id).toBe(i));
      sim.step(DT);
      sim.dispose();
      sim.dispose(); // idempotent
    }
  });

  it('character mass is 75 +- 0.5 kg', async () => {
    expect(Math.abs(HUMANOID_TOTAL_MASS - 75)).toBeLessThanOrEqual(0.5);
    const sim = await createSpikeSim({ characters: 2 });
    for (const c of [0, 1]) {
      const m = sim.bodies.filter((b) => b.character === c).reduce((s, b) => s + b.mass, 0);
      expect(Math.abs(m - 75)).toBeLessThanOrEqual(0.5);
    }
    sim.dispose();
  });

  it('readFrame has bodies*7 floats and no NaN after 120 steps', async () => {
    const sim = await createSpikeSim({ characters: 2 });
    for (let i = 0; i < 120; i++) sim.step(DT);
    const frame = sim.readFrame();
    expect(frame.length).toBe(sim.bodies.length * FRAME_STRIDE);
    expect(frame.every((x) => Number.isFinite(x))).toBe(true);
    const out = new Float32Array(frame.length);
    expect(sim.readFrame(out)).toBe(out);
    const d = sim.diagnostics();
    for (const k of ['comHeight', 'maxLinearSpeed', 'maxAngularSpeed', 'maxJointSeparation', 'maxPoseErrorDeg', 'numActiveBodies']) {
      expect(Number.isFinite(d[k])).toBe(true);
    }
    sim.dispose();
  });

  it('pinned pelvis holds the rest pose (error < 3 deg after 2 s)', async () => {
    const sim = await createSpikeSim({ pinPelvis: true });
    for (let i = 0; i < 120; i++) sim.step(DT);
    const d = sim.diagnostics();
    expect(d.maxPoseErrorDeg).toBeLessThan(3);
    expect(d.maxJointSeparation).toBeLessThan(0.005);
    sim.dispose();
  });

  it('limp collapse (small nudge) ends low with no explosion', async () => {
    const sim = await createSpikeSim({ muscleScale: 0 });
    const chest = sim.bodies.find((b) => b.name === 'spine_upper' && b.character === 0)!;
    sim.applyImpulse(chest.id, [0, 0, 2]); // breaks the perfectly balanced initial stance
    let peakSpeed = 0;
    let peakSep = 0;
    for (let i = 0; i < 240; i++) {
      sim.step(DT);
      const d = sim.diagnostics();
      peakSpeed = Math.max(peakSpeed, d.maxLinearSpeed!);
      peakSep = Math.max(peakSep, d.maxJointSeparation!);
      expect(d.hasNaN).toBe(0);
    }
    const d = sim.diagnostics();
    expect(d.comHeight).toBeLessThan(0.4);
    expect(peakSpeed).toBeLessThan(50);
    expect(peakSep).toBeLessThan(0.15);
    sim.dispose();
  });

  it('reset() restores the rest pose', async () => {
    const sim = await createSpikeSim({ muscleScale: 1 });
    const initial = sim.readFrame();
    sim.applyImpulse(0, [0, 0, 40]);
    sim.setMuscleScale(0.2);
    for (let i = 0; i < 90; i++) sim.step(DT);
    const moved = sim.readFrame();
    expect(Math.max(...moved.map((x, i) => Math.abs(x - initial[i]!)))).toBeGreaterThan(0.05);
    sim.reset();
    const after = sim.readFrame();
    for (let i = 0; i < initial.length; i++) expect(Math.abs(after[i]! - initial[i]!)).toBeLessThan(1e-4);
    const d = sim.diagnostics();
    expect(d.maxLinearSpeed).toBe(0);
    sim.dispose();
  });

  it('is deterministic for identical inputs', async () => {
    const run = async (): Promise<Float32Array> => {
      const sim = await createSpikeSim({ characters: 2 });
      for (let i = 0; i < 300; i++) {
        if (i === 30) sim.applyImpulse(2, [0, 0, 25]);
        if (i === 100) sim.setMuscleScale(0.4);
        sim.step(DT);
      }
      const f = sim.readFrame();
      sim.dispose();
      return f;
    };
    const a = await run();
    const b = await run();
    expect(Array.from(b)).toEqual(Array.from(a));
  });

  it('internal per-joint targets move the limb and are reported back', async () => {
    const sim = await createSpikeSimInternal({ pinPelvis: true, allowSleeping: false });
    const knee = sim.jointIndex(0, 'knee_l');
    sim.setHingeTarget(knee, Math.PI / 2);
    for (let i = 0; i < 90; i++) sim.step(DT);
    const m = sim.jointMetrics();
    expect(m.hingeAngleDeg[knee]).toBeGreaterThan(85);
    expect(m.poseErrorDeg[knee]).toBeLessThan(5);
    sim.dispose();
  });

  it('dispose frees the native memory it allocated', async () => {
    const J = await loadJolt();
    const warm = await createSpikeSim({ characters: 2 });
    warm.step(DT);
    warm.dispose();
    const before = J.JoltInterface.prototype.sGetFreeMemory();
    const sim = await createSpikeSim({ characters: 2 });
    for (let i = 0; i < 60; i++) sim.step(DT);
    sim.readFrame();
    sim.diagnostics();
    sim.dispose();
    const after = J.JoltInterface.prototype.sGetFreeMemory();
    expect(before - after).toBeLessThanOrEqual(1024);
  });
});
