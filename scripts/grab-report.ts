/**
 * Hands report (grab / hang / brace / ledge catch).
 *   npm run grab:report -- [--family grab,hang,brace,ledge] [--filter substr] [--seeds 1,...,10] [--jobs N] [--name x] [--no-determinism]
 * RAGDOM_SPINE=4 runs the 21-part body. Writes reports/grab-<name>/summary.json and report.md.
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { HANDS_LIMITS, HANDS_SCENARIOS, HANDS_SEEDS, type HandsAnalysis } from '../src/harness/scenarios/hands/index.js';
import { defaultJobs, runPool } from './scenario-pool.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const { values } = parseArgs({
  options: {
    family: { type: 'string' }, filter: { type: 'string' }, seeds: { type: 'string' }, jobs: { type: 'string' }, name: { type: 'string', default: 'current' },
    'no-determinism': { type: 'boolean', default: false }, help: { type: 'boolean', default: false },
  },
  strict: true,
});
if (values.help) {
  console.log('Usage: npm run grab:report -- [--family grab,hang,brace,ledge] [--filter substr] [--seeds 1,2] [--jobs N] [--name x] [--no-determinism]');
  process.exit(0);
}
const fams = values.family?.split(',');
const selected = HANDS_SCENARIOS.filter((s) => (!fams || fams.includes(s.family)) && (!values.filter || s.name.includes(values.filter)));
const seeds = values.seeds ? values.seeds.split(',').map(Number) : [...HANDS_SEEDS];
const jobs = Math.min(8, values.jobs ? Number(values.jobs) : defaultJobs());
const tasks = selected.flatMap((s) => seeds.map((seed) => ({ scenario: s.name, seed })));
const body = process.env.RAGDOM_SPINE === '4' ? 'spine4 (21 parts)' : 'default (19 parts)';
const outDir = resolve(root, `reports/grab-${values.name}`);
mkdirSync(outDir, { recursive: true });
const workerFile = new URL('./grab-worker.ts', import.meta.url);
console.log(`hands: ${selected.length} scenarios, ${tasks.length} runs, ${jobs} job(s), body ${body}...`);
const t0 = performance.now();
const reports = await runPool(tasks, { jobs, save: 'none', outDir, diagEvery: 1, workerFile, onResult: (_r, done, total) => done % 100 === 0 && console.log(`  ${done}/${total}`) });
const runs = reports.filter((r) => r.analysis).map((r) => ({ ...r, a: r.analysis as HandsAnalysis }));
const errors = reports.filter((r) => !r.analysis);
for (const e of errors) console.log(`ERROR ${e.scenario}#${e.seed}: ${e.checks[0]?.name}`);

let det = 'determinism: not checked';
let detMismatch: string[] = [];
if (!values['no-determinism']) {
  const first = runs.filter((r) => r.seed === seeds[0]);
  const again = await runPool(first.map((r) => ({ scenario: r.scenario, seed: r.seed })), { jobs, save: 'none', outDir, diagEvery: 1, workerFile });
  const h = new Map(first.map((r) => [r.scenario, r.a.hash]));
  detMismatch = again.filter((x) => (x.analysis as HandsAnalysis | undefined)?.hash !== h.get(x.scenario)).map((x) => x.scenario);
  det = `determinism: ${again.length} seed-${seeds[0]} reruns, ${detMismatch.length} hash mismatches${detMismatch.length ? ': ' + detMismatch.join(', ') : ''}`;
}
const wall = (performance.now() - t0) / 1000;

const pct = (n: number, d: number): string => `${n}/${d}${d ? ` (${((100 * n) / d).toFixed(0)} %)` : ''}`;
const max = (xs: number[]): number => xs.reduce((m, x) => (x > m ? x : m), 0);
const mean = (xs: number[]): number => (xs.length ? xs.reduce((s, x) => s + x, 0) / xs.length : NaN);
const lines: string[] = [];
lines.push(`# Hands report (${values.name}), body ${body}`, '', `${tasks.length} runs, seeds ${seeds.join(',')}, ${wall.toFixed(0)} s wall, ${jobs} jobs. ${det}. Worker errors: ${errors.length}.`, '');
lines.push(`All runs passed: ${pct(runs.filter((r) => r.pass).length, runs.length)}.`, '');

// safety over everything
const W = runs[0]?.a.bodyWeight ?? 1;
lines.push('## Safety (all runs)', '', '| check | worst | limit |', '|---|---|---|');
lines.push(`| NaN runs | ${runs.filter((r) => r.a.nan).length} | 0 |`);
lines.push(`| grip load > capacity on a surviving step (steps) | ${runs.reduce((s, r) => s + r.a.gripViolations, 0)} | 0 |`);
lines.push(`| largest judged grip load / capacity while held | ${max(runs.map((r) => r.a.maxLoadRatio)).toFixed(3)} | <= 1 |`);
lines.push(`| peak part speed (m/s) | ${max(runs.map((r) => r.a.maxPartSpeed)).toFixed(1)} | ${HANDS_LIMITS.maxPartSpeed} |`);
lines.push(`| joint limit, standing families (deg) | ${max(runs.filter((r) => r.a.family !== 'ledge').map((r) => r.a.maxLimitDeg)).toFixed(2)} | ${HANDS_LIMITS.maxLimitViolationDeg} |`);
lines.push(`| joint limit while a hand acts, ledge (deg) | ${max(runs.filter((r) => r.a.family === 'ledge').map((r) => r.a.maxLimitHandsDeg)).toFixed(2)} | ${HANDS_LIMITS.maxLimitViolationDeg} |`);
lines.push(`| joint limit, ledge whole run incl. landing (deg, info) | ${max(runs.filter((r) => r.a.family === 'ledge').map((r) => r.a.maxLimitDeg)).toFixed(2)} | - |`);
lines.push(`| grip drift (m) | ${max(runs.map((r) => r.a.maxDrift)).toFixed(4)} | ${HANDS_LIMITS.maxGripDrift} |`);
lines.push(`| shoulder load, 50 ms low-pass (W = ${W.toFixed(0)} N) | ${(max(runs.map((r) => r.a.shoulderPeak)) / W).toFixed(2)} | ${HANDS_LIMITS.maxArmLoadW} |`);
lines.push(`| elbow load, 50 ms low-pass (W) | ${(max(runs.map((r) => r.a.elbowPeak)) / W).toFixed(2)} | ${HANDS_LIMITS.maxArmLoadW} |`);
lines.push(`| peak raw (unfiltered) grip load (W, info) | ${(max(runs.map((r) => r.a.peakRawGripLoad)) / W).toFixed(2)} | - |`, '');

const grab = runs.filter((r) => r.a.family === 'grab');
if (grab.length) {
  lines.push('## Grab (static knobs, both hands; prop)', '');
  const att = grab.filter((r) => r.a.attached);
  lines.push(`Attached: ${pct(att.length, grab.length)}; passed: ${pct(grab.filter((r) => r.pass).length, grab.length)}; mean attach time ${mean(att.map((r) => r.a.attachTime!)).toFixed(2)} s; still standing at end ${pct(grab.filter((r) => r.a.standingAtEnd).length, grab.length)}.`, '');
  lines.push('| target | attached | mean attach s | peak grip N |', '|---|---|---|---|');
  const by = new Map<string, typeof grab>();
  for (const r of grab) by.set(r.scenario, [...(by.get(r.scenario) ?? []), r]);
  for (const [n, rs] of by) lines.push(`| ${n} | ${rs.filter((r) => r.a.attached).length}/${rs.length} | ${mean(rs.filter((r) => r.a.attached).map((r) => r.a.attachTime!)).toFixed(2)} | ${max(rs.map((r) => r.a.peakGripLoad)).toFixed(0)} |`);
  lines.push('');
}
const hang = runs.filter((r) => r.a.family === 'hang');
if (hang.length) {
  lines.push('## Hang from a bar', '', '| scenario | passed | release s (mean) | predicted s (mean) | mean abs error s | held under full load s (mean) | peak shoulder W |', '|---|---|---|---|---|---|---|');
  for (const n of ['hang-strong', 'hang-endure', 'hang-weak', 'hang-wounded']) {
    const rs = hang.filter((r) => r.scenario === n);
    if (!rs.length) continue;
    const errs = rs.map((r) => Math.abs((r.a.releaseTime ?? NaN) - (r.a.predictedRelease ?? NaN))).filter(Number.isFinite);
    lines.push(`| ${n} | ${rs.filter((r) => r.pass).length}/${rs.length} | ${mean(rs.map((r) => r.a.releaseTime ?? NaN).filter(Number.isFinite)).toFixed(2)} | ${mean(rs.map((r) => r.a.predictedRelease ?? NaN).filter(Number.isFinite)).toFixed(2)} | ${errs.length ? mean(errs).toFixed(3) : '-'} | ${mean(rs.map((r) => r.a.heldFor ?? 0)).toFixed(2)} | ${(max(rs.map((r) => r.a.shoulderPeak)) / W).toFixed(2)} |`);
  }
  lines.push('');
}
const brace = runs.filter((r) => r.a.family === 'brace');
if (brace.length) {
  lines.push('## Brace on a wall: recovery rate', '', 'Recovered = at 5 s upright (> 0.85), pelvis above 85 % of standing, COM speed < 0.25 m/s, capture point inside the feet (standing on its own, not leaning).', '');
  lines.push('| D m | J N·s | dir | off | on | hook |', '|---|---|---|---|---|---|');
  const rate = (m: string, d: string, j: string, dir: string): string => {
    const rs = brace.filter((r) => r.scenario === `brace-${m}-${d}-${j}-${dir}`);
    return rs.length ? `${rs.filter((r) => r.a.recovered).length}/${rs.length}` : '-';
  };
  for (const d of ['0.4', '0.55', '0.7']) for (const j of ['40', '60', '75']) for (const dir of ['0', '45', '90']) lines.push(`| ${d} | ${j} | ${dir} | ${rate('off', d, j, dir)} | ${rate('on', d, j, dir)} | ${rate('hook', d, j, dir)} |`);
  const tot = (m: string): string => { const rs = brace.filter((r) => r.scenario.startsWith(`brace-${m}-`)); return pct(rs.filter((r) => r.a.recovered).length, rs.length); };
  lines.push(`| **all** | | | **${tot('off')}** | **${tot('on')}** | **${tot('hook')}** |`, '');
  for (const j of ['40', '60', '75']) {
    const t = (m: string): string => { const rs = brace.filter((r) => r.scenario.startsWith(`brace-${m}-`) && r.scenario.split('-')[3] === j); return pct(rs.filter((r) => r.a.recovered).length, rs.length); };
    lines.push(`- ${j} N·s: off ${t('off')}, on ${t('on')}, hook ${t('hook')}`);
  }
  lines.push('');
}
const ledge = runs.filter((r) => r.a.family === 'ledge');
if (ledge.length) {
  lines.push('## Ledge catch (1.5 m edge, grip 1.5 W per hand)', '', '| scenario | caught | mean time holding s | mean peak pelvis fall speed m/s | passed |', '|---|---|---|---|---|');
  const names = [...new Set(ledge.map((r) => r.scenario))];
  for (const n of names) {
    const rs = ledge.filter((r) => r.scenario === n);
    lines.push(`| ${n} | ${rs.filter((r) => r.a.caught).length}/${rs.length} | ${mean(rs.map((r) => r.a.catchHeld ?? 0)).toFixed(2)} | ${mean(rs.map((r) => r.a.impactSpeed ?? 0)).toFixed(2)} | ${rs.filter((r) => r.pass).length}/${rs.length} |`);
  }
  lines.push('');
}
const failed = runs.filter((r) => !r.pass);
if (failed.length) {
  lines.push('## Failed checks', '', '| run | check | value | limit |', '|---|---|---|---|');
  for (const r of failed.slice(0, 200)) for (const c of r.checks.filter((c) => !c.pass)) lines.push(`| ${r.scenario}#${r.seed} | ${c.name} | ${Number.isFinite(c.value) ? c.value.toFixed(3) : c.value} | ${c.op} ${c.limit} |`);
  lines.push('');
}
const md = lines.join('\n');
writeFileSync(join(outDir, 'report.md'), md);
writeFileSync(join(outDir, 'summary.json'), JSON.stringify({ name: values.name, body, seeds, wall, determinism: { mismatches: detMismatch }, runs: runs.map((r) => ({ scenario: r.scenario, seed: r.seed, pass: r.pass, analysis: r.a, failed: r.checks.filter((c) => !c.pass).map((c) => c.name) })) }, null, 1));
console.log(md);
console.log(`\nReport: ${join(outDir, 'report.md')}`);
process.exit(0);
