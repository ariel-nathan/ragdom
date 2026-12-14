/**
 * Inertia-scaled gains (MuscleOptions.inertiaGains):
 *  - off by default (no ratio array, drives untouched);
 *  - in the rest pose with nothing supporting the body the ratio is 1 (I(q) = rig.jointChainInertia);
 *  - arms out raise the trunk joints' ratio, and the drives sent are the rig's times that ratio;
 *  - reroot: standing, the stance-leg joints sit at ratioMax.
 */
import { describe, expect, it } from 'vitest';
import { holdPose } from '../../src/behaviours/index.js';
import { createWorld } from '../../src/world/index.js';
import type { MuscleOptions } from '../../src/muscles/types.js';
import type { Character } from '../../src/world/types.js';

type M = { inertiaRatio?: Float64Array; drives: Float32Array };
const mus = (ch: Character): M => (ch as unknown as { muscles: M }).muscles;

async function run(muscles: MuscleOptions, pose: 'rest' | 'tPose', pinned: boolean): Promise<Character> {
  const w = await createWorld({ seed: 1, muscles });
  w.addStatic({ shape: { kind: 'box', halfExtents: [20, 0.5, 20] }, position: [0, -0.5, 0] });
  const ch = w.spawnCharacter({ position: [0, pinned ? 1 : 0, 0] });
  if (pinned) ch.setPinned('pelvis', true);
  ch.behaviours.start(holdPose, { pose, tone: 1 }, { fadeIn: 0 });
  for (let k = 0; k < 60; k++) w.step();
  return ch;
}

describe('inertia-scaled gains', () => {
  it('is off by default', async () => {
    const ch = await run({}, 'rest', true);
    expect(mus(ch).inertiaRatio).toBeUndefined();
    const j = ch.rig.jointIndex('lumbar');
    expect(mus(ch).drives[3 * j]).toBeCloseTo(ch.rig.jointStiffness[j]!, 3);
  });

  it('gives r = 1 in the rest pose (unsupported) and r > 1 at the trunk with the arms out', async () => {
    const opts = { inertiaGains: { ratioMin: 0.01, ratioMax: 100, tau: 0 } };
    const rest = await run(opts, 'rest', true);
    for (const r of mus(rest).inertiaRatio!) expect(r).toBeCloseTo(1, 1);
    const t = await run(opts, 'tPose', true);
    const j = t.rig.jointIndex('thoracic');
    const r = mus(t).inertiaRatio![j]!;
    expect(r).toBeGreaterThan(1.5);
    expect(mus(t).drives[3 * j]! / t.rig.jointStiffness[j]!).toBeCloseTo(r, 3);
  });

  it('with reroot, standing puts the stance legs at ratioMax', async () => {
    const ch = await run({ inertiaGains: { reroot: true, ratioMax: 4, tau: 0 } }, 'rest', false);
    for (const n of ['knee_l', 'ankle_r']) expect(mus(ch).inertiaRatio![ch.rig.jointIndex(n)]).toBeCloseTo(4, 6);
  });
});
