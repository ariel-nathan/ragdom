/** Dev: a limp body on flat ground (endRange.real's sleep case): awake bodies, fastest part and end-range torque over time. npx tsx scripts/dev/limp-sleep.ts [endRange] [seed] [def: stock|base] */
import { createWorld } from '../../src/world/index.js';
import { limp } from '../../src/behaviours/index.js';
import { HUMANOID_BASE } from '../../src/rig/humanoidBase.js';
import { STATE_STRIDE } from '../../src/core/types.js';
const er = Number(process.argv[2] ?? 1), seed = Number(process.argv[3] ?? 5);
const w = await createWorld({ seed, muscles: { endRangeStiffness: er } });
w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [60, 0.5, 60] }, position: [0, -0.5, 0] });
const c = w.spawnCharacter({ position: [0, 0, 0], ...(process.argv[4] === 'base' ? { definition: HUMANOID_BASE } : {}) });
for (let k = 0; k < 60; k++) w.step();
c.behaviours.start(limp, { rampTime: 0.3 });
const ert = (c as unknown as { muscles: { endRangeTorque: Float64Array } }).muscles.endRangeTorque;
for (let k = 0; k < 900; k++) {
  w.step();
  if (k % 60 === 59) {
    const st = c.sensors.states; let vmax = 0, who = '';
    for (let i = 0; i < c.rig.partCount; i++) { const v = Math.hypot(st[i * STATE_STRIDE + 7]!, st[i * STATE_STRIDE + 8]!, st[i * STATE_STRIDE + 9]!); if (v > vmax) { vmax = v; who = c.rig.partNames[i]!; } }
    let tm = 0, tj = '';
    for (let j = 0; j < c.rig.jointCount; j++) if (Math.abs(ert[j]!) > tm) { tm = Math.abs(ert[j]!); tj = c.rig.jointNames[j]!; }
    const awake = Array.from(c.bodies).filter((b) => w.backend.isActive(b)).length;
    console.log(`t ${((k + 1) / 60).toFixed(1)} awake ${awake} vmax ${vmax.toFixed(4)} (${who}) erTorque ${tm.toFixed(3)} (${tj})`);
  }
}
