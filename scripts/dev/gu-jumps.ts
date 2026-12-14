/** Dev: largest per-step part movement of every built-in clip sampled at 60 Hz (clip frame), with where. */
import { createWorld } from '../../src/world/index.js';
import { builtinLibrary } from '../../src/behaviours/library/getup/select.js';
import { createGetUpSample } from '../../src/behaviours/library/getup/clip.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';
const world = await createWorld({ seed: 1 });
const c = world.spawnCharacter();
const rig = c.rig, P = rig.partCount;
const lib = builtinLibrary(rig);
const smp = createGetUpSample(rig);
for (const src of lib) {
  if (src.mirrored) continue;
  const a = new Float64Array(7 * P), b = new Float64Array(7 * P);
  let worst = 0, wt = 0, wp = '';
  const hist: string[] = [];
  for (let f = 0; f * (1 / 60) <= src.duration; f++) {
    src.sample(f / 60, smp);
    forwardKinematics(rig, smp.pose, smp.rootPosition, smp.rootRotation, b, 7);
    if (f > 0) for (let i = 0; i < P; i++) {
      const d = Math.hypot(b[7 * i]! - a[7 * i]!, b[7 * i + 1]! - a[7 * i + 1]!, b[7 * i + 2]! - a[7 * i + 2]!) * 60;
      if (d > worst) { worst = d; wt = f / 60; wp = rig.partNames[i]!; }
      if (d > 2.5) hist.push(`${(f / 60).toFixed(2)}:${rig.partNames[i]}:${d.toFixed(1)}`);
    }
    a.set(b);
  }
  console.log(src.name, 'max', worst.toFixed(2), 'm/s at', wt.toFixed(2), wp, hist.slice(0, 12).join(' '));
}
world.dispose();
