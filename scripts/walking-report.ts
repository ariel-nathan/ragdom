/**
 * Faster-walking report (tracked gait; docs/WALKING-NOTES.md).
 *   npm run walking:report -- [--seeds 1,2,3] [--filter substring] [--track '{"rootAssistMax":0.1}'] [--params '{...}'] [--out <dir>]
 * Runs every selected scenario x seed (sequentially), re-runs seed 1 of each for the determinism check, prints one row
 * per scenario (pass count, outcomes, speed error, slip, penetration, head / trunk, assist, boundary jumps) and writes
 * <out>/walking.json. --track: tracked-gait parameters (TRACK_PARAMS); --params: locomotion (walker) parameters.
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { judgeWalk, runWalk, WALK_SCENARIOS, type WalkJudgement } from '../src/harness/scenarios/locomotion/index.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const { values } = parseArgs({ options: { seeds: { type: 'string', default: '1,2,3' }, filter: { type: 'string', multiple: true }, out: { type: 'string', default: 'reports/walking' }, track: { type: 'string' }, params: { type: 'string' } }, strict: true });
const track = values.track ? JSON.parse(values.track) : undefined;
const params = values.params ? JSON.parse(values.params) : undefined;
const seeds = values.seeds!.split(',').map(Number);
const selected = WALK_SCENARIOS.filter((s) => !values.filter || values.filter.some((f) => s.name.includes(f)));

interface Row { scenario: string; seed: number; j: WalkJudgement; hash: string; msPerStep: number }
const rows: Row[] = [];
let detBad = 0, detN = 0;
const f2 = (x: number, d = 2): string => (Number.isFinite(x) ? x.toFixed(d) : '-');
for (const spec of selected) {
  for (const seed of seeds) {
    const run = await runWalk(spec, seed, track, params);
    rows.push({ scenario: spec.name, seed, j: judgeWalk(run, spec), hash: run.hash, msPerStep: run.msPerStep });
  }
  const again = await runWalk(spec, seeds[0]!, track, params);
  detN++;
  if (again.hash !== rows.find((r) => r.scenario === spec.name && r.seed === seeds[0])!.hash) detBad++;
  const rs = rows.filter((r) => r.scenario === spec.name);
  console.log(`  ${spec.name}: ${rs.filter((r) => r.j.pass).length}/${rs.length}`);
}
const med = (a: number[]): number => { const b = a.filter(Number.isFinite).sort((x, y) => x - y); return b.length ? b[Math.floor((b.length - 1) / 2)]! : Number.NaN; };
const w = Math.max(...selected.map((s) => s.name.length)) + 2;
const lines = [`${'scenario'.padEnd(w)}pass   outcomes (walked/recovered/fell-clean/fell)  fellAt(med)  speed  err    slip mean/p95  pen    headStd pitch/roll  pelvis trkErr assist mean/max  tracked  switches dy/dv (ordinary p95)   failing (runs)`];
for (const spec of selected) {
  const rs = rows.filter((r) => r.scenario === spec.name), J = rs.map((r) => r.j);
  const oc = ['walked', 'recovered', 'fell-clean', 'fell'].map((o) => J.filter((j) => j.outcome === o).length).join('/');
  const failing: Record<string, number> = {};
  for (const j of J) for (const f of j.failing) failing[f] = (failing[f] ?? 0) + 1;
  const fl = Object.entries(failing).map(([k, v]) => `${k} (${v})`).join('; ') || '-';
  const sw = J.reduce((a, j) => a + j.switches, 0);
  lines.push(`${spec.name.padEnd(w)}${`${J.filter((j) => j.pass).length}/${J.length}`.padEnd(7)}${oc.padEnd(45)}${f2(med(J.map((j) => j.fellAt)), 1).padEnd(13)}${f2(med(J.map((j) => j.speed))).padEnd(7)}${f2(med(J.map((j) => j.speedErr))).padEnd(7)}${`${f2(med(J.map((j) => j.slipMean)), 3)}/${f2(med(J.map((j) => j.slipP95)), 3)}`.padEnd(15)}${f2(Math.max(...J.map((j) => j.penMax)), 3).padEnd(7)}${f2(med(J.map((j) => j.headStd)), 3).padEnd(8)}${`${f2(med(J.map((j) => j.pitchRms)), 1)}/${f2(med(J.map((j) => j.rollRms)), 1)}`.padEnd(12)}${f2(med(J.map((j) => j.pelvisMean)), 3).padEnd(7)}${f2(med(J.map((j) => j.trackErr))).padEnd(7)}${`${f2(med(J.map((j) => j.assistMean)), 3)}/${f2(Math.max(...J.map((j) => j.assistMax)), 3)}`.padEnd(17)}${f2(med(J.map((j) => j.trackedFrac))).padEnd(9)}${`${sw} ${f2(Math.max(0, ...J.map((j) => j.switchDy)), 3)}/${f2(Math.max(0, ...J.map((j) => j.switchDv)))} (${f2(med(J.map((j) => j.ordinaryDy)), 3)}/${f2(med(J.map((j) => j.ordinaryDv)))})`.padEnd(32)}${fl}`);
}
const tp = (track ?? {}) as Record<string, number>;
lines.push('', (tp.rootAssistMax ?? 0) > 0 ? `MODE: ASSISTED (tracked-gait root assist cap ${tp.rootAssistMax} m·g)` : 'MODE: pure physics (root assist off)');
lines.push(`determinism: ${detN - detBad}/${detN} scenarios reproduce the seed-${seeds[0]} hash`);
lines.push('', `PASS ${rows.filter((r) => r.j.pass).length}/${rows.length} runs`);
console.log(lines.join('\n'));
const outDir = resolve(root, values.out!);
mkdirSync(outDir, { recursive: true });
writeFileSync(join(outDir, 'walking.json'), JSON.stringify({ seeds, track, params, rows, determinism: { n: detN, bad: detBad } }, null, 1));
