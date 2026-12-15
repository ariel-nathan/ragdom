// @ts-nocheck
// Balance events with data for one phase 3 / phase 2 run plus COM / feet every N frames. Usage: [RAGDOM_SPINE=4] npx tsx scripts/dev/s4-steps.ts <scenario> [seed] [t1] [every]
import { runScenario } from '../../src/harness/runner.js';
import { PHASE3_SCENARIOS } from '../../src/harness/scenarios/phase3/index.js';
import { PHASE2_SCENARIOS } from '../../src/harness/scenarios/phase2/index.js';
import { createWorld } from '../../src/world/index.js';
const base = [...PHASE3_SCENARIOS, ...PHASE2_SCENARIOS].find((s) => s.name === process.argv[2]);
const seed = Number(process.argv[3] ?? 1), t1 = Number(process.argv[4] ?? 2), every = Number(process.argv[5] ?? 6);
let step = 0;
const f2 = (a) => a.map((x) => x.toFixed(2)).join(',');
const sc = { ...base, onAfterStep(ctx) {
  base.onAfterStep?.(ctx); step++;
  const c = ctx.character, s = c.sensors, t = step / 60;
  if (t > t1) return;
  const ev = c.behaviours.events.filter((e) => !/footContact/.test(e.type));
  const st = s.states, fl = c.rig.footL * 13, fr = c.rig.footR * 13;
  if (ev.length || step % every === 0) console.log(t.toFixed(3), 'com', f2([s.com[0], s.com[1], s.com[2]]), 'v', f2([s.comVel[0], s.comVel[2]]), 'fL', f2([st[fl], st[fl + 1], st[fl + 2]]), 'fR', f2([st[fr], st[fr + 1], st[fr + 2]]), ev.map((e) => e.type + ' ' + JSON.stringify(e.data ?? {}).slice(0, 160)).join(' ; '));
} };
await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [seed] });
