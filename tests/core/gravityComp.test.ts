/**
 * Gravity-compensation feed-forward (MuscleOptions.gravityCompensation) and its per-joint frame channel
 * ControlFrame.gravityScale:
 *  - blending (multiplicative by layer weight, NaN → no influence, joints outside a layer's mask → 1);
 *  - off by default: no feed-forward torque array, no torque;
 *  - the `regions` mask limits it to the listed joints (['arm']: clavicle, shoulder, elbow, wrist);
 *  - a layer writing gravityScale 0 switches it off for its joints, and it comes back when the layer stops;
 *  - horizontal arms (pelvis pinned, tone 0.3) sag less with it than without.
 */
import { describe, expect, it } from 'vitest';
import { STATE_STRIDE } from '../../src/core/types.js';
import { blendLayer, createControlFrame, setToRest } from '../../src/behaviours/controlFrame.js';
import { defineBehaviour, holdPose } from '../../src/behaviours/index.js';
import { createWorld } from '../../src/world/index.js';
import type { MuscleOptions } from '../../src/muscles/types.js';
import type { Character, World } from '../../src/world/types.js';

const noGravity = defineBehaviour({
  id: 'gcOffTest',
  doc: 'Writes gravityScale 0 on every joint (test helper).',
  params: {},
  create() {
    return { update(ctx) { ctx.out.gravityScale!.fill(0); return 'running'; } };
  },
});

const gcOf = (ch: Character): Float64Array | undefined => (ch as unknown as { muscles: { gravityTorque?: Float64Array } }).muscles.gravityTorque;

async function tPose(muscles: MuscleOptions): Promise<{ world: World; ch: Character }> {
  const world = await createWorld({ seed: 2, muscles });
  const ch = world.spawnCharacter({ position: [0, 1, 0] });
  ch.setPinned('pelvis', true);
  ch.behaviours.start(holdPose, { pose: 'tPose', tone: 0.3 }, { fadeIn: 0 });
  return { world, ch };
}
/** Mean height of the hands relative to the upper arms (m): 0 when level, negative when sagging. */
function handRise(world: World, ch: Character): number {
  const s = new Float32Array(ch.rig.partCount * STATE_STRIDE);
  world.backend.readStates(ch.bodies, s);
  const r = ch.rig, S = STATE_STRIDE;
  const y = (n: string): number => s[r.partIndex(n) * S + 1]!;
  return 0.5 * (y('hand_l') - y('upperarm_l') + y('hand_r') - y('upperarm_r'));
}

describe('gravityScale blending', () => {
  it('multiplies by layer weight, defaults to 1, is joint-indexed', () => {
    const J = 4;
    const out = createControlFrame(J), a = createControlFrame(J), b = createControlFrame(J);
    setToRest(out);
    expect(Array.from(out.gravityScale!)).toEqual([1, 1, 1, 1]);
    a.gravityScale![1] = 0;
    b.gravityScale![2] = 0.5;
    b.gravityScale![3] = NaN;
    blendLayer(out, a, 0.5, out);
    blendLayer(out, b, 1, out);
    expect(out.gravityScale![1]).toBeCloseTo(0.5, 6);
    expect(out.gravityScale![2]).toBeCloseTo(0.5, 6);
    expect(out.gravityScale![3]).toBe(1);
    expect(out.gravityScale![0]).toBe(1);
  });
});

describe('gravity compensation on the Jolt backend', () => {
  it('is off by default and reduces arm sag when on', async () => {
    const off = await tPose({});
    const on = await tPose({ gravityCompensation: { scale: 1 } });
    expect(gcOf(off.ch)).toBeUndefined();
    for (let k = 0; k < 120; k++) { off.world.step(); on.world.step(); }
    const sOff = handRise(off.world, off.ch), sOn = handRise(on.world, on.ch);
    expect(sOn).toBeGreaterThan(sOff + 0.03);
    expect(Math.abs(sOn)).toBeLessThan(0.02);
    off.world.dispose(); on.world.dispose();
  });

  it('honours the region mask and a layer writing gravityScale 0 (restored when it stops)', async () => {
    const { world, ch } = await tPose({ gravityCompensation: { scale: 1, regions: ['arm'] } });
    const r = ch.rig, t = gcOf(ch)!;
    for (let k = 0; k < 30; k++) world.step();
    const arm = ['clavicle_l', 'shoulder_l', 'elbow_l', 'wrist_l'].map((n) => r.jointIndex(n));
    const other = ['lumbar', 'hip_l', 'knee_l', 'neck'].map((n) => r.jointIndex(n)).filter((j) => j >= 0);
    expect(arm.every((j) => j >= 0)).toBe(true);
    expect(t[r.jointIndex('shoulder_l')]!).toBeGreaterThan(1);
    for (const j of other) expect(t[j]).toBe(0);
    const id = ch.behaviours.start(noGravity, {}, { fadeIn: 0 });
    world.step();
    for (const j of arm) expect(t[j]).toBe(0);
    id.stop(0);
    world.step(); world.step();
    expect(t[r.jointIndex('shoulder_l')]!).toBeGreaterThan(1);
    world.dispose();
  });
});
