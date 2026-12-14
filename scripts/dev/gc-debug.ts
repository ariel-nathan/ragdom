/** Trace a holdPose statue (POSE env, default crouch) with gravity compensation: npx tsx scripts/dev/gc-debug.ts <tone> [off | <GravityCompensationOptions JSON>] */
import { createWorld } from '../../src/world/index.js';
import { holdPose } from '../../src/behaviours/index.js';
const tone = Number(process.argv[2] ?? 1);
const mode = process.argv[3] === 'off' ? {} : { gravityCompensation: JSON.parse(process.argv[3] ?? '{"scale":1}') };
const w = await createWorld({ seed: 3, muscles: mode });
w.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
const ch = w.spawnCharacter({ position: [0, 0, 0] });
ch.behaviours.start(holdPose, { pose: (process.env.POSE ?? 'crouch') as any, tone }, { fadeIn: 0 });
const m = (ch as any).muscles;
const rig = ch.rig;
const J = ['ankle_l', 'knee_l', 'hip_l', 'lumbar'].map((n) => rig.jointIndex(n));
for (let k = 0; k < 200; k++) {
  w.step();
  const s = ch.sensors;
  if (k % 5 === 0) console.log(k, 'pel', s.states[1]!.toFixed(3), 'com', [s.com[0], s.com[1], s.com[2]].map((x) => x!.toFixed(3)).join(','), 'sup', m.gravitySupport().toFixed(2), 'ff', J.map((j) => m.gravityTorque ? m.gravityTorque[j].toFixed(1) : '-').join(' '), 'fz', s.footL.position[2]!.toFixed(3), 'wf', (s.weightFraction ?? 0).toFixed(2));
}
