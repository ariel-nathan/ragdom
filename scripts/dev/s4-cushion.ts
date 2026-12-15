// @ts-nocheck
// Per-joint peak limit violation of the endRange cushion case (shoulder flexion 200 into the stop, pelvis pinned).
// Usage: [RAGDOM_SPINE=4] npx tsx scripts/dev/s4-cushion.ts [endRangeStiffness]
import { createWorld } from '../../src/world/index.js';
import { createHoldPose, definePose } from '../../src/behaviours/index.js';
import { createLimitFrames, limitViolation } from '../../src/rig/limits.js';
const K = Number(process.argv[2] ?? 1);
const w = await createWorld({ seed: 1, muscles: { endRangeStiffness: K } });
w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [60, 0.5, 60] }, position: [0, -0.5, 0] });
const c = w.spawnCharacter({ position: [0, 0, 0] });
c.setPinned('pelvis', true);
c.behaviours.start(createHoldPose({ id: 'p', pose: (rig) => definePose(rig, { shoulder: { flexion: 200 } }, { limits: 'ignore' }) }), { tone: 1.5 }, { fadeIn: 0.3 });
const rig = c.rig, F = createLimitFrames(rig), rot = new Float32Array(4 * rig.jointCount), peak = new Float64Array(rig.jointCount), at = new Int32Array(rig.jointCount);
const st = c.sensors.states, wpk = new Float64Array(rig.partCount), xs = new Float64Array(rig.partCount);
for (let k = 0; k < 120; k++) {
  w.step();
  for (let p = 0; p < rig.partCount; p++) { const o = p * 13; const a = Math.hypot(st[o + 10], st[o + 11], st[o + 12]); if (k > 40 && a > wpk[p]) wpk[p] = a; xs[p] = Math.max(xs[p], Math.abs(st[o]) * (k > 40 ? 1 : 0)); }
  w.backend.readJointRotations(c.joints, rot);
  for (let j = 0; j < rig.jointCount; j++) {
    const v = limitViolation(F[j], [rot[4 * j], rot[4 * j + 1], rot[4 * j + 2], rot[4 * j + 3]]) * 180 / Math.PI;
    if (v > peak[j]) { peak[j] = v; at[j] = k; }
  }
}
console.log('K', K, 'diag', c.diagnostics().maxLimitViolationDeg.toFixed(2), rig.jointNames.map((n, j) => [n, peak[j], at[j]]).filter((x) => x[1] > 0.3).map((x) => `${x[0]} ${x[1].toFixed(2)}@${x[2]}`).join(', '));
console.log('  w peak k>40', rig.partNames.map((n, p) => [n, wpk[p], xs[p]]).filter((x) => /spine|chest|lumbar|thor|abdomen|neck|head/.test(x[0])).map((x) => `${x[0]} ${x[1].toFixed(3)} |x| ${(x[2]*1000).toFixed(1)}mm`).join(', '));
w.dispose();
