// @ts-nocheck
// After the knockout mark: every 0.25 s the fastest part (linear) and the fastest-rotating part, plus their speeds.
// Usage: [RAGDOM_SPINE=4] npx tsx scripts/dev/s4-ko.ts <scenario> [seed]
import { runScenario } from '../../src/harness/runner.js';
import { PHASE3_SCENARIOS } from '../../src/harness/scenarios/phase3/index.js';
import { createWorld } from '../../src/world/index.js';
const base = PHASE3_SCENARIOS.find((s) => s.name === process.argv[2]);
let step = 0, k0 = -1;
const sc = { ...base, onAfterStep(ctx) {
  base.onAfterStep?.(ctx); step++;
  const c = ctx.character, st = c.sensors.states, r = c.rig;
  if (k0 < 0 && c.behaviours.layers.some((l) => l.behaviour === 'bodyFall') && process.env.FROMFALL) k0 = step;
  if (k0 < 0 && step > 240) { let mt = 0; for (let j = 0; j < r.jointCount; j++) mt = Math.max(mt, c.control.tone[j] * c.control.toneScale[j]); if (mt === 0) { k0 = step; console.log('tone 0 at', (step / 60).toFixed(2)); } }
  if (k0 < 0) return;
  if ((step - k0) % 15) return;
  let ml = 0, il = 0, ma = 0, ia = 0;
  for (let p = 0; p < r.partCount; p++) { const o = p * 13; const l = Math.hypot(st[o + 7], st[o + 8], st[o + 9]), a = Math.hypot(st[o + 10], st[o + 11], st[o + 12]); if (l > ml) { ml = l; il = p; } if (a > ma) { ma = a; ia = p; } }
  const cf = c.sensors.partForce; const fs = []; for (let p = 0; p < r.partCount; p++) if (c.sensors.partContact[p]) fs.push(r.partNames[p]);
  console.log(((step) / 60).toFixed(2), 'lin', ml.toFixed(3), r.partNames[il], 'ang', ma.toFixed(2), r.partNames[ia], '|', fs.join(','));
} };
await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [Number(process.argv[3] ?? 1)] });
