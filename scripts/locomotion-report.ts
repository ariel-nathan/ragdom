/**
 * Locomotion acceptance report (character controller).
 *   npm run locomotion:report -- [--seeds 1,2,3] [--stage 1,2] [--filter substring] [--out reports/locomotion] [--params '{"swingLead":0.02}']
 * Runs every selected scenario × seed (sequentially), re-runs seed 1 of each for the determinism check, prints the
 * per-scenario pass table with the failing checks and writes <out>/summary.json.
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { judgeLocomotion, LOCO_SCENARIOS, PLANNED, runLocomotion } from '../src/harness/scenarios/locomotion/index.js';
import type { Check } from '../src/harness/types.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const { values } = parseArgs({ options: { seeds: { type: 'string', default: '1,2,3' }, stage: { type: 'string' }, filter: { type: 'string', multiple: true }, out: { type: 'string', default: 'reports/locomotion' }, params: { type: 'string' } }, strict: true });
const params = values.params ? JSON.parse(values.params) : undefined;
const seeds = values.seeds!.split(',').map(Number);
const stages = values.stage ? values.stage.split(',').map(Number) : undefined;
const selected = LOCO_SCENARIOS.filter((s) => (!stages || stages.includes(s.stage)) && (!values.filter || values.filter.some((f) => s.name.includes(f))));

interface Row { scenario: string; seed: number; pass: boolean; checks: Check[]; hash: string; msPerStep: number }
const rows: Row[] = [];
let detBad = 0, detN = 0;
for (const spec of selected) {
  for (const seed of seeds) {
    const run = await runLocomotion(spec, seed, params);
    const checks = judgeLocomotion(run, spec);
    rows.push({ scenario: spec.name, seed, pass: checks.every((c) => c.pass), checks, hash: run.hash, msPerStep: run.msPerStep });
  }
  const again = await runLocomotion(spec, seeds[0]!, params);
  detN++;
  if (again.hash !== rows.find((r) => r.scenario === spec.name && r.seed === seeds[0])!.hash) detBad++;
  const rs = rows.filter((r) => r.scenario === spec.name);
  console.log(`  ${spec.name}: ${rs.filter((r) => r.pass).length}/${rs.length}`);
}

const w = Math.max(...selected.map((s) => s.name.length)) + 2;
const lines = [`${'scenario'.padEnd(w)}stage pass   failing checks (runs) | key values (seed ${seeds[0]})`];
for (const spec of selected) {
  const rs = rows.filter((r) => r.scenario === spec.name);
  const failing: Record<string, number> = {};
  for (const r of rs) for (const c of r.checks) if (!c.pass) failing[c.name] = (failing[c.name] ?? 0) + 1;
  const f = Object.entries(failing).sort((a, b) => b[1] - a[1]).map(([k, v]) => `${k} (${v})`).join('; ');
  const r0 = rs[0]!;
  const val = (name: string): string => { const c = r0.checks.find((x) => x.name === name || x.name === `info: ${name}`); return c ? c.value.toFixed(2) : '-'; };
  lines.push(`${spec.name.padEnd(w)}${String(spec.stage).padEnd(6)}${`${rs.filter((r) => r.pass).length}/${rs.length}`.padEnd(7)}${f || '-'} | fellAt ${val('fell at')} steps ${val('footsteps')} v ${val('mean speed')}`);
}
lines.push('', `determinism: ${detN - detBad}/${detN} scenarios reproduce the seed-${seeds[0]} hash`);
lines.push(`not built yet: ${PLANNED.join(', ')}`);
lines.push('', `PASS ${rows.filter((r) => r.pass).length}/${rows.length} runs`);
console.log(lines.join('\n'));
const outDir = resolve(root, values.out!);
mkdirSync(outDir, { recursive: true });
writeFileSync(join(outDir, 'summary.json'), JSON.stringify({ seeds, rows, determinism: { n: detN, bad: detBad } }, null, 1));
