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
import { judgeLocomotion, LOCO_SCENARIOS, PLANNED, runLocomotion, staircaseRow, type StairRow } from '../src/harness/scenarios/locomotion/index.js';
import type { Check } from '../src/harness/types.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const { values } = parseArgs({ options: { seeds: { type: 'string', default: '1,2,3' }, stage: { type: 'string' }, filter: { type: 'string', multiple: true }, out: { type: 'string', default: 'reports/locomotion' }, params: { type: 'string' } }, strict: true });
const params = values.params ? JSON.parse(values.params) : undefined;
const seeds = values.seeds!.split(',').map(Number);
const stages = values.stage ? values.stage.split(',').map(Number) : undefined;
const selected = LOCO_SCENARIOS.filter((s) => (!stages || stages.includes(s.stage)) && (!values.filter || values.filter.some((f) => s.name.includes(f))));

interface Row { scenario: string; seed: number; pass: boolean; checks: Check[]; hash: string; msPerStep: number }
const rows: Row[] = [];
const stair: StairRow[] = [];
let detBad = 0, detN = 0;
for (const spec of selected) {
  for (const seed of seeds) {
    const run = await runLocomotion(spec, seed, params);
    const checks = judgeLocomotion(run, spec);
    stair.push(staircaseRow(run, spec));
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
{
  const p = (params ?? {}) as Record<string, number>, keys = ['assistForward', 'assistLateral', 'assistUpright', 'assistLift'];
  const on = keys.some((k) => (p[k] ?? 0) > 0) && (p.assistMax ?? 0.1) > 0;
  lines.push('', on ? `MODE: ASSISTED (${keys.map((k) => `${k} ${p[k] ?? 0}`).join(', ')}, assistMax ${p.assistMax ?? 0.1})` : 'MODE: pure physics (no assists)');
}
lines.push('', 'walking table (from 2 s after the command start until 0.5 s before a fall or the command end; per seed):');
lines.push('scenario         seed  cmd  survived steps  speed  stepL (model)  DS s (model)  pelvisY  chestPitch  ankleSat SS/DS  hipSat  fall  xiRMS  predErr  sway  width  slide mean/max  td vh/vy');
const f2 = (x: number, d = 2): string => (Number.isFinite(x) ? x.toFixed(d) : '-');
for (const r of stair) lines.push(`${r.scenario.padEnd(17)}${String(r.seed).padEnd(6)}${f2(r.commanded, 1).padEnd(5)}${f2(r.survived, 1).padEnd(9)}${String(r.steps).padEnd(7)}${f2(r.speed).padEnd(7)}${`${f2(r.stepLength)} (${f2(r.stepLengthModel)})`.padEnd(15)}${`${f2(r.dsTime)} (${f2(r.dsModel)})`.padEnd(14)}${f2(r.pelvisY, 3).padEnd(9)}${f2(r.chestPitchDeg, 1).padEnd(12)}${`${f2(r.ankleSatSingle)}/${f2(r.ankleSatDouble)}`.padEnd(16)}${f2(r.hipSat).padEnd(8)}${r.fall.padEnd(6)}${f2(r.xiRms, 3).padEnd(7)}${f2(r.predErr, 3).padEnd(9)}${f2(r.sway).padEnd(6)}${f2(r.width).padEnd(7)}${`${f2(r.slideMean, 3)}/${f2(r.slideMax, 3)}`.padEnd(13)}${f2(r.tdVh)}/${f2(r.tdVy)}`);
lines.push('', 'swing tracking (pos m / vel m/s at 80 %, 90 %, touchdown), swing-hip saturation, assist mean/max (fraction of body weight; 0 = pure physics), capture-point margin at lift-off (lateral inward mean / p10, reach headroom mean / min; m):');
for (const r of stair) lines.push(`${r.scenario.padEnd(17)}${String(r.seed).padEnd(4)}80% ${f2(r.sw[0], 3)}/${f2(r.sw[1])}  90% ${f2(r.sw[2], 3)}/${f2(r.sw[3])}  td ${f2(r.sw[4], 3)}/${f2(r.sw[5])}  hipSat ${f2(r.swHipSat)}  assist ${f2(r.assistMean, 3)}/${f2(r.assistMax, 3)}  lat ${f2(r.latMargin, 3)}/${f2(r.latMarginP10, 3)}  reach ${f2(r.reach)}/${f2(r.reachMin)}`);
lines.push('', `determinism: ${detN - detBad}/${detN} scenarios reproduce the seed-${seeds[0]} hash`);
lines.push(`not built yet: ${PLANNED.join(', ')}`);
lines.push('', `PASS ${rows.filter((r) => r.pass).length}/${rows.length} runs`);
console.log(lines.join('\n'));
const outDir = resolve(root, values.out!);
mkdirSync(outDir, { recursive: true });
writeFileSync(join(outDir, 'summary.json'), JSON.stringify({ seeds, params, stair, rows, determinism: { n: detN, bad: detBad } }, null, 1));
