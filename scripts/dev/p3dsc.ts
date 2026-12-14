// @ts-nocheck
// Descent gate metrics over seeds: pelvis/head peak speed, head impact speed, final posture, failed judge checks, events.
// Usage: P3_FALL='{"descendRoute":"sit"}' npx tsx scripts/dev/p3dsc.ts [scenario regex, default descend-sink.*@protective] [nSeeds, default 3]
import { runScenario } from '../../src/harness/runner.js';
import { analyseFall, phase3HeightAt, PHASE3_SCENARIOS } from '../../src/harness/scenarios/phase3/index.js';
import { createWorld } from '../../src/world/index.js';
const re = new RegExp(process.argv[2] ?? 'descend-sink.*@protective'), n = Number(process.argv[3] ?? 3);
for (const sc of PHASE3_SCENARIOS.filter((s) => re.test(s.name))) {
  const rs = await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: Array.from({ length: n }, (_, i) => i + 1) });
  for (const r of rs) {
    const rec = r.recording, a = analyseFall(rec, phase3HeightAt(sc.name)), s0 = rec.events.find((e) => e.type === 'fallStart')?.step ?? 0;
    const evx = 0; const ev = rec.events.filter((e) => /descent|settl|lowered|atRest|impact/.test(e.type)).map((e) => e.type + (e.data?.stage ? ':' + e.data.stage : '') + (e.data?.part ? ':' + e.data.part : '') + '@' + ((e.step - s0) * rec.dt).toFixed(2)).slice(0, 8).join(' ');
    console.log(sc.name.replace('@protective', '').padEnd(24), r.seed, 'pel', a.pelvisPeakSpeed.toFixed(2), 'head', a.headPeakSpeed.toFixed(2), 'hImp', a.headImpactSpeed.toFixed(2), a.finalPosture, r.checks.every((c) => c.pass) ? 'PASS' : 'FAIL[' + r.checks.filter((c) => !c.pass).map((c) => c.name).join(',') + ']', ev);
  }
}
