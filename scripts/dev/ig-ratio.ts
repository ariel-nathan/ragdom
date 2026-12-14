/** Print the inertia-gain ratio per joint for a few poses: npx tsx scripts/dev/ig-ratio.ts */
import { createWorld } from '../../src/world/index.js';
import { holdPose } from '../../src/behaviours/index.js';
for (const [label, pose, pinned] of [['rest pinned', 'rest', true], ['crouch pinned', 'crouch', true], ['tPose pinned', 'tPose', true], ['rest standing', 'rest', false], ['crouch standing', 'crouch', false]] as const) {
  const w = await createWorld({ seed: 1, muscles: { inertiaGains: { ratioMin: 0.01, ratioMax: 1000, guard: false } } });
  w.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
  const ch = w.spawnCharacter({ position: [0, pinned ? 1 : 0, 0] });
  if (pinned) ch.setPinned('pelvis', true);
  ch.behaviours.start(holdPose, { pose: pose as never, tone: 1 }, { fadeIn: 0 });
  for (let k = 0; k < 90; k++) w.step();
  const r = (ch as unknown as { muscles: { inertiaRatio: Float64Array } }).muscles.inertiaRatio;
  console.log(label.padEnd(16), ch.rig.jointNames.map((n, j) => `${n}:${r[j]!.toFixed(2)}`).join(' '));
  w.dispose();
}
