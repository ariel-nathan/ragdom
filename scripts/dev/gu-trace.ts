// Dev: trace parts of one built-in clip over a time window (position and speed per frame).
//   npx tsx scripts/dev/gu-trace.ts <clip> <t0> <t1> <part,...> [dt]
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { defaultHumanoid } from '../../src/rig/variants.js';
import { buildClip } from '../../src/behaviours/library/getup/author.js';
import { BUILTIN_CLIPS } from '../../src/behaviours/library/getup/clips.js';
import { createGetUpSample } from '../../src/behaviours/library/getup/clip.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';
const rig = createRigInfo(defaultHumanoid());
const [name, a, b, parts] = process.argv.slice(2);
const { clip } = buildClip(rig, BUILTIN_CLIPS.find((c) => c.name === name)!);
const smp = createGetUpSample(rig), st = new Float64Array(7 * rig.partCount), prev = new Float64Array(7 * rig.partCount);
const ids = parts!.split(',').map((p) => rig.partIndex(p));
const dt = Number(process.argv[6] ?? 1 / 60);
for (let t = Number(a); t <= Number(b) + 1e-9; t += dt) {
  clip.sample(t, smp); forwardKinematics(rig, smp.pose, smp.rootPosition, smp.rootRotation, st, 7);
  const row = ids.map((i) => { const o = 7 * i; const v = Math.hypot(st[o]! - prev[o]!, st[o + 1]! - prev[o + 1]!, st[o + 2]! - prev[o + 2]!) / dt;
    return `${rig.partNames[i]} (${st[o]!.toFixed(2)},${st[o + 1]!.toFixed(2)},${st[o + 2]!.toFixed(2)}) v${v.toFixed(1)}`; });
  console.log(t.toFixed(3), row.join('  '), smp.contact.join(''));
  prev.set(st);
}
