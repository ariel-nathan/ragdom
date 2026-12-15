// @ts-nocheck
// Frame trace of one phase 3 or free-fall run: COM, capture point vs feet, leg and spine joint angles (measured, pair over
// the leader on a split spine), joint tones. Usage: [RAGDOM_SPINE=4] npx tsx scripts/dev/body-trace2.ts <scenario> [seed] [t0] [t1] [every]
import { runScenario } from '../../src/harness/runner.js';
import { PHASE3_SCENARIOS } from '../../src/harness/scenarios/phase3/index.js';
import { FREEFALL_SCENARIOS } from '../../src/harness/scenarios/freefall/index.js';
import { createWorld } from '../../src/world/index.js';
import { measureJoint } from '../../src/behaviours/library/falls/fall.js';
import { getJointAngles } from '../../src/behaviours/anatomy.js';
const base = [...PHASE3_SCENARIOS, ...FREEFALL_SCENARIOS].find((s) => s.name === process.argv[2]);
const seed = Number(process.argv[3] ?? 1), t0 = Number(process.argv[4] ?? 0.95), t1 = Number(process.argv[5] ?? 3), every = Number(process.argv[6] ?? 3);
let step = 0;
const q = new Float32Array(4 * 40), ang = {};
const sc = { ...base, onAfterStep(ctx) {
  base.onAfterStep?.(ctx); step++;
  const c = ctx.character, t = step / 60;
  if (t < t0 || t > t1 || step % every !== 0) return;
  const s = c.sensors, st = s.states, r = c.rig;
  const fl = r.footL * 13, fr = r.footR * 13;
  const ex = s.capturePoint[0] - 0.5 * (st[fl] + st[fr]), ez = s.capturePoint[2] - 0.5 * (st[fl + 2] + st[fr + 2]);
  const js = (process.env.JOINTS ?? 'hip_l,knee_l,ankle_l,lumbar,thoracic,neck').split(',').map((n) => {
    const j = r.jointIndex(n); measureJoint(r, st, j, q, 4 * j); for (const k in ang) delete ang[k]; getJointAngles(r, q, j, ang);
    const v = Object.values(ang).map((x) => (x * 57.3).toFixed(0)).join(','); for (const k in ang) delete ang[k]; getJointAngles(r, c.control.pose, j, ang); const tv = Object.values(ang).map((x) => (x * 57.3).toFixed(0)).join(','); return n + ' ' + v + ' (t ' + tv + ')/' + (c.control.tone[j] * c.control.toneScale[j]).toFixed(2);
  }).join(' ');
  console.log(t.toFixed(3), 'com', s.com[1].toFixed(2), 'v', s.comVel.map((x) => x.toFixed(2)).join(','), 'cp-f', ex.toFixed(2), ez.toFixed(2), 'chestUp', [...s.chestUp].map((x) => x.toFixed(2)).join(','), '|', js);
} };
await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [seed] });
