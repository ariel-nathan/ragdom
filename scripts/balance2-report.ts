/**
 * bodyBalanceB (balance implementation B) report.
 *   npx tsx scripts/balance2-report.ts [--skip-suite] [--jobs N] [--quick]
 *
 * 1. Stage tables S1 (swing tracking, pelvis pinned), S2 (single-leg stance), S3 (voluntary steps) on a real
 *    Jolt world, using the stage runner of tests/integration/balance2/stages.ts.
 * 2. The official phase 2 suite with `--balance B` (scripts/phase2-report.ts, worker pool), written to
 *    reports/balance2/phase2-B; its report.json gives the per-family pass counts, motion quality, net assist and cost.
 * Output: console tables plus reports/balance2/report.json and reports/balance2/report.md.
 * Thresholds are the task's acceptance targets; nothing here is relaxed to make a number pass.
 */
import { spawnSync } from 'node:child_process';
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { runStep, stepOffset, type SwingResult } from '../tests/integration/balance2/stages.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const { values } = parseArgs({ options: { 'skip-suite': { type: 'boolean' }, jobs: { type: 'string' }, quick: { type: 'boolean' } } });
const outDir = join(root, 'reports', 'balance2');
mkdirSync(outDir, { recursive: true });

const f = (x: number, k = 1): string => (Number.isFinite(x) ? x.toFixed(k) : 'n/a');
const md: string[] = ['# bodyBalanceB report', '', `generated ${new Date().toISOString()}`, ''];
const json: Record<string, unknown> = {};
function table(title: string, head: string[], rows: string[][]): void {
  console.log(`\n${title}`);
  const w = head.map((h, i) => Math.max(h.length, ...rows.map((r) => r[i]!.length)));
  const line = (r: string[]): string => r.map((c, i) => c.padEnd(w[i]!)).join('  ');
  console.log(line(head));
  for (const r of rows) console.log(line(r));
  md.push(`## ${title}`, '', `| ${head.join(' | ')} |`, `| ${head.map(() => '---').join(' | ')} |`, ...rows.map((r) => `| ${r.join(' | ')} |`), '');
}
const ok = (b: boolean): string => (b ? 'pass' : 'MISS');

// ---- S1 ------------------------------------------------------------------------------
const T = 0.38, H = 0.08, LEN = 0.35;
const s1Rows: string[][] = [];
const s1: unknown[] = [];
const dirs = values.quick ? [0, 90, 180] : [0, 45, 90, 135, 180, 225, 270, 315];
for (const foot of [0, 1]) {
  for (const d of dirs) {
    const side = foot === 0 ? 1 : -1;
    const [dx, dz] = stepOffset(d, LEN);
    if (dx * side < -0.05) continue; // across the stance leg: not reachable with the pelvis pinned (crossovers are S3)
    const r = await runStep({ foot, dx, dz, T, H, pinned: true, air: true });
    const pass = r.rmsError <= 0.03 && r.landError <= 0.02 && Math.abs(r.timeError) <= 0.0301;
    s1.push({ foot, dir: d, ...r, pass });
    s1Rows.push([foot === 0 ? 'L' : 'R', `${d}`, f(r.rmsError * 100), f(r.maxError * 100), f(r.landError * 100), f(r.timeError * 1000, 0), ok(pass)]);
  }
}
table(`S1 swing tracking (pelvis pinned, ${LEN} m, ${T} s, ${H * 100} cm clearance): RMS <= 3 cm, arrival <= 2 cm and <= 30 ms`,
  ['foot', 'dir deg', 'RMS cm', 'max cm', 'arrival cm', 'dt ms', 'result'], s1Rows);
json.s1 = s1;

// ---- S2 ------------------------------------------------------------------------------
const s2Rows: string[][] = [];
const s2: unknown[] = [];
for (const foot of [0, 1]) {
  const r = await runStep({ foot, dx: 0, dz: 0, T: 0.6, H: 0.08, hold: 1.5 });
  const pass = r.peakClearance > 0.07 && r.airTime >= 1.5 && r.supportSlide < 0.01 && r.pelvisDrop <= 0.02 && r.endBalanced;
  s2.push({ foot, ...r, pass });
  s2Rows.push([foot === 0 ? 'L' : 'R', f(r.peakClearance * 100), f(r.airTime, 2), f(r.supportSlide * 100), f(r.pelvisDrop * 100), f((r.stanceTiltMax * 180) / Math.PI), String(r.endBalanced), ok(pass)]);
}
table('S2 single-leg stance (lift 8 cm for 1.5 s): stance foot flat and still, pelvis drop <= 2 cm',
  ['foot', 'peak cm', 'air s', 'slide cm', 'pelvis drop cm', 'stance tilt deg', 'balanced', 'result'], s2Rows);
json.s2 = s2;

// ---- S3 ------------------------------------------------------------------------------
interface S3Case { name: string; foot: number; dx: number; dz: number }
const s3Cases: S3Case[] = [];
for (const foot of [0, 1]) {
  const side = foot === 0 ? 1 : -1;
  s3Cases.push({ name: 'in place', foot, dx: 0, dz: 0 });
  for (const [name, d, len] of [['forward 0.4', 0, 0.4], ['back 0.3', 180, 0.3], ['side 0.3', 90, 0.3], ['diag fwd 0.4', 45, 0.4], ['diag back 0.35', 135, 0.35]] as const) {
    const [ox, oz] = stepOffset(d, len);
    s3Cases.push({ name, foot, dx: ox * side, dz: oz });
  }
  if (!values.quick) {
    s3Cases.push({ name: 'crossover front', foot, dx: -side * 0.25, dz: 0.2 });
    s3Cases.push({ name: 'crossover behind', foot, dx: -side * 0.25, dz: -0.2 });
  }
}
const s3Rows: string[][] = [];
const s3: unknown[] = [];
for (const c of s3Cases) {
  const r: SwingResult = await runStep({ foot: c.foot, dx: c.dx, dz: c.dz, T, H });
  const normal = r.endBalanced && r.stanceWidth >= 0.1 && r.stanceWidth <= 0.45 && Math.abs(r.stanceFore) <= 0.35;
  const pass = r.landed && r.landError <= 0.04 && r.airTime >= 0.3 && r.airTime <= 0.45 && r.supportSlide < 0.01 && normal;
  s3.push({ ...c, ...r, pass });
  s3Rows.push([c.foot === 0 ? 'L' : 'R', c.name, f(r.landError * 100), f(r.airTime, 2), f(r.supportSlide * 100), f(r.rmsError * 100), String(r.endBalanced), f(r.stanceWidth, 2), f(r.stanceFore, 2), String(r.steps), ok(pass)]);
}
table('S3 voluntary steps (debug hook): land <= 4 cm, swing 0.3-0.45 s, support slide < 1 cm, balanced normal stance',
  ['foot', 'step', 'land err cm', 'air s', 'support slide cm', 'track RMS cm', 'balanced', 'width m', 'fore-aft m', 'steps', 'result'], s3Rows);
json.s3 = s3;

// ---- official suite --------------------------------------------------------------------
const suiteDir = join(outDir, 'phase2-B');
if (!values['skip-suite']) {
  console.log('\nofficial phase 2 suite with balance B (this takes a few minutes)...');
  const args = ['tsx', 'scripts/phase2-report.ts', '--balance', 'B', '--out', 'reports/balance2/phase2-B'];
  if (values.jobs) args.push('--jobs', values.jobs);
  spawnSync('npx', args, { cwd: root, stdio: 'inherit', shell: true });
}
const reportPath = join(suiteDir, 'report.json');
if (existsSync(reportPath)) {
  const rep = JSON.parse(readFileSync(reportPath, 'utf8')) as {
    generatedAt: string; totals: { runs: number; passed: number };
    families: { family: string; runs: number; passed: number }[];
    motion: { metric: string; n: number; median: number; p95: number; max: number }[];
    assist: { family: string; maxPeakForce: number; peakTorque: number; meanForce: number; internalPeakTorque: number }[];
    cost: { behavioursMsMean: number; behavioursMsMax: number };
    envelope: { dir: number; impulse: number; cls: string; steps: number; runs: number; passed: number }[];
  };
  table(`Official phase 2 suite, balance B (${rep.generatedAt}): ${rep.totals.passed}/${rep.totals.runs} runs pass`,
    ['family', 'passed', 'runs'], rep.families.map((x) => [x.family, String(x.passed), String(x.runs)]));
  const dirsE = [...new Set(rep.envelope.map((e) => e.dir))].sort((a, b) => a - b);
  const imps = [...new Set(rep.envelope.map((e) => e.impulse))].sort((a, b) => a - b);
  table('Push outcome matrix (seed-majority class, passed/runs)', ['dir \\ N·s', ...imps.map(String)],
    dirsE.map((d) => [String(d), ...imps.map((i) => { const e = rep.envelope.find((x) => x.dir === d && x.impulse === i); return e ? `${e.cls} ${e.passed}/${e.runs}` : '-'; })]));
  table('Motion quality (all runs)', ['metric', 'n', 'median', 'p95', 'max'],
    rep.motion.map((m) => [m.metric, String(m.n), f(m.median, 3), f(m.p95, 3), f(m.max, 3)]));
  const maxF = Math.max(...rep.assist.map((a) => a.maxPeakForce)), maxT = Math.max(...rep.assist.map((a) => a.peakTorque));
  const ffT = Math.max(...rep.assist.map((a) => a.internalPeakTorque));
  table('External help (net wrench about the COM) and feed-forward torque use', ['quantity', 'value'], [
    ['net external force, max peak (N)', f(maxF, 3)],
    ['net external torque, max peak (N·m)', f(maxT, 4)],
    ['internal FF torque pairs, max per-step magnitude sum (N·m)', f(ffT, 0)],
    ['behaviours cost mean / max (ms per character step)', `${f(rep.cost.behavioursMsMean, 4)} / ${f(rep.cost.behavioursMsMax, 3)}`],
  ]);
  json.suite = { totals: rep.totals, families: rep.families, motion: rep.motion, cost: rep.cost, netForceMax: maxF, netTorqueMax: maxT, ffTorquePeak: ffT };
} else {
  console.log('\n(no official suite report found: run without --skip-suite)');
}

writeFileSync(join(outDir, 'report.json'), JSON.stringify(json, null, 2) + '\n');
writeFileSync(join(outDir, 'report.md'), md.join('\n') + '\n');
console.log(`\nwritten ${join(outDir, 'report.md')} and report.json`);
