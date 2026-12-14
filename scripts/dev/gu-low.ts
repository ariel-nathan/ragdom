// Lowest part of each built-in clip over time (dev): npx tsx scripts/dev/gu-low.ts [clip]
import { HUMANOID } from '../../src/rig/humanoid.js';
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { buildClip } from '../../src/behaviours/library/getup/author.js';
import { BUILTIN_CLIPS } from '../../src/behaviours/library/getup/clips.js';
import { createGetUpSample } from '../../src/behaviours/library/getup/clip.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';
import { partLowestY } from '../../src/behaviours/library/getup/geom.js';

const rig = createRigInfo(HUMANOID);
for (const spec of BUILTIN_CLIPS) {
  if (process.argv[2] && spec.name !== process.argv[2]) continue;
  const { clip } = buildClip(rig, spec);
  const smp = createGetUpSample(rig), st = new Float64Array(7 * rig.partCount);
  for (let t = 0; t <= clip.duration; t += 1 / 60) {
    clip.sample(t, smp);
    forwardKinematics(rig, smp.pose, smp.rootPosition, smp.rootRotation, st, 7);
    let low = Infinity, li = -1;
    for (let i = 0; i < rig.partCount; i++) { const l = partLowestY(rig, st, 7, i); if (l < low) { low = l; li = i; } }
    if (low < -0.001) console.log(spec.name, t.toFixed(3), rig.partNames[li], low.toFixed(4), 'contacts', Array.from(smp.contact).join(''), 'stage', smp.stage);
  }
}
