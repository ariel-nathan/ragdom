// @ts-nocheck
// Pass / failed checks / head impulse for phase 3 scenarios over seeds (quick family probe).
// Usage: [RAGDOM_SPINE=4] npx tsx scripts/dev/s4-p3runs.ts <scenario regex> [nSeeds=10]
import { runScenario } from '../../src/harness/runner.js';
import { analyseFall, phase3HeightAt, PHASE3_SCENARIOS } from '../../src/harness/scenarios/phase3/index.js';
import { createWorld } from '../../src/world/index.js';
const re = new RegExp(process.argv[2]), n = Number(process.argv[3] ?? 10);
let tp = 0, tn = 0;
for (const sc of PHASE3_SCENARIOS.filter((s) => re.test(s.name))) {
  const rs = await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: Array.from({ length: n }, (_, i) => i + 1) });
  const pass = rs.filter((r) => r.checks.every((c) => c.pass)).length; tp += pass; tn += rs.length;
  const fails = {};
  for (const r of rs) for (const c of r.checks) if (!c.pass) fails[c.name] = (fails[c.name] ?? 0) + 1;
  const hj = rs.map((r) => analyseFall(r.recording, phase3HeightAt(sc.name)).headImpulse.toFixed(1)).join(' ');
  console.log(sc.name.padEnd(36), `${pass}/${rs.length}`, 'hJ', hj, JSON.stringify(fails));
}
console.log('total', tp, '/', tn);
