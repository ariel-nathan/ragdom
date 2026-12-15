// @ts-nocheck
// One phase 4 run: hand-to-wound distance and the self / other contacts of both arms every EVERY steps from t0.
// Usage: [RAGDOM_SPINE=4] npx tsx scripts/dev/s4-p4c.ts <scenario> [seed] [t0] [t1]
import { runScenario } from '../../src/harness/index.js';
import { PHASE4_SCENARIOS } from '../../src/harness/scenarios/phase4/index.js';
import { createWorld } from '../../src/world/index.js';
const base = PHASE4_SCENARIOS.find((s) => s.name === process.argv[2]);
const seed = Number(process.argv[3] ?? 1), t0 = Number(process.argv[4] ?? 1.4), t1 = Number(process.argv[5] ?? 2.5), every = Number(process.env.EVERY ?? 3);
let step = 0;
const sc = { ...base, onAfterStep(ctx) {
  base.onAfterStep?.(ctx); step++;
  const t = step / 60; if (t < t0 || t > t1 || step % every) return;
  const c = ctx.character, r = c.rig, k = c.contacts, st = c.sensors.states;
  const arm = /hand|forearm|upperarm/;
  const cs = [];
  for (let i = 0; i < k.count; i++) {
    const p = r.partNames[k.part[i]];
    if (!arm.test(p)) continue;
    let o = '?';
    if (k.self[i] && k.other) { const ob = k.other[i]; const j = Array.from(c.bodies).indexOf(ob); o = j >= 0 ? r.partNames[j] : 'self'; } else if (!k.self[i]) o = 'world';
    cs.push(p + '>' + o);
  }
  const hl = r.partIndex('hand_l') * 13, hr = r.partIndex('hand_r') * 13;
  console.log(t.toFixed(3), 'hl', [st[hl], st[hl + 1], st[hl + 2]].map((v) => v.toFixed(3)).join(','), 'hr', [st[hr], st[hr + 1], st[hr + 2]].map((v) => v.toFixed(3)).join(','), [...new Set(cs)].join(' '));
} };
const [r] = await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [seed] });
console.log('pass', r.pass, r.checks.filter((c) => !c.pass).map((c) => c.name.slice(0, 40) + '=' + c.value).join('; '));
process.exit(0);
