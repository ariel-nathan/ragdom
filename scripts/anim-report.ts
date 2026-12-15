/**
 * Animated locomotion report.
 *   npm run -s anim:report -- [--seeds 1,...,10] [--useeds 1,2,3] [--jobs N<=6] [--filter substring]... [--spine 2|4] [--source procedural|clip]
 *                             [--out reports/anim] [--verbose]
 * Undisturbed scenarios run with --useeds (default 1,2,3), take-over scenarios with --seeds (default 1..10). Seed 1 of
 * every scenario is run twice (determinism). Prints the undisturbed table, the take-over table (trigger x speed) and the
 * return-to-animation numbers, and writes <out>/summary.json with every run.
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { Worker } from 'node:worker_threads';
import { ANIM_SCENARIOS, type AnimRun } from '../src/harness/scenarios/animated/index.js';
import type { AnimTask } from './anim-worker.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const { values } = parseArgs({ options: { seeds: { type: 'string' }, useeds: { type: 'string' }, jobs: { type: 'string' }, filter: { type: 'string', multiple: true }, spine: { type: 'string' }, source: { type: 'string' }, out: { type: 'string', default: 'reports/anim' }, verbose: { type: 'boolean', default: false } }, strict: true });
const seeds = values.seeds ? values.seeds.split(',').map(Number) : [1, 2, 3, 4, 5, 6, 7, 8, 9, 10];
const useeds = values.useeds ? values.useeds.split(',').map(Number) : [1, 2, 3];
const jobs = Math.max(1, Math.min(6, values.jobs ? Number(values.jobs) : 6));
const spine = Number(values.spine ?? process.env.RAGDOM_SPINE ?? 2) === 4 ? 4 : 2;
const source: 'clip' | 'procedural' = values.source === 'clip' ? 'clip' : 'procedural';
const outDir = resolve(root, values.out!);
const selected = ANIM_SCENARIOS.filter((s) => !values.filter || values.filter.some((f) => s.name.includes(f)));

type Res = AnimRun & { error?: string };
async function pool(tasks: Omit<AnimTask, 'id'>[]): Promise<Res[]> {
  const res: Res[] = new Array(tasks.length);
  let next = 0, done = 0;
  const workers: Worker[] = [];
  await new Promise<void>((ok, fail) => {
    const give = (w: Worker): void => { if (next < tasks.length) { const id = next++; w.postMessage({ id, ...tasks[id]! } satisfies AnimTask); } };
    for (let i = 0; i < Math.min(jobs, tasks.length); i++) {
      const w = new Worker(new URL('./anim-worker.ts', import.meta.url));
      workers.push(w);
      w.on('message', (m: 'ready' | (Res & { id: number })) => {
        if (m === 'ready') { give(w); return; }
        res[m.id] = m; done++;
        if (done % 100 === 0) console.log(`  ${done}/${tasks.length}`);
        if (done >= tasks.length) ok(); else give(w);
      });
      w.on('error', fail);
    }
  });
  await Promise.all(workers.map((w) => w.terminate()));
  return res;
}

const f = (x: number, d = 3): string => (x === x ? x.toFixed(d) : '-');
const t0 = performance.now();
const plan = selected.flatMap((s) => (s.kind === 'undisturbed' ? useeds : seeds).map((seed) => ({ scenario: s.name, seed, spine, source })));
console.log(`anim: ${selected.length} scenarios, ${plan.length} runs, ${jobs} job(s), spine ${spine}, source ${source}...`);
const runs = await pool(plan);
const again = await pool(selected.map((s) => ({ scenario: s.name, seed: (s.kind === 'undisturbed' ? useeds : seeds)[0]!, spine, source })));
const errors = runs.filter((r) => r.error);
for (const e of errors) console.log(`ERROR ${e.scenario} seed ${e.seed}: ${e.error}`);
const ok = runs.filter((r) => !r.error);

// ---- determinism ----
let detOk = 0;
const detBad: string[] = [];
for (const a of again) {
  const r = ok.find((x) => x.scenario === a.scenario && x.seed === a.seed);
  if (r && !a.error && r.hash === a.hash) detOk++; else detBad.push(a.scenario);
}

// ---- undisturbed ----
const lines: string[] = [];
const out = (s: string): void => { lines.push(s); console.log(s); };
out('\n## Undisturbed (animated mode; slip = lowest-corner speed of a supporting foot, m/s; pen = foot corner below terrain, m)');
out('| scenario | seeds | take-overs | slip mean | slip p95 | slip max | foot pen max | part pen max | speed (cmd) | speed err | turn err | limit max (deg) | ms/step |');
out('|---|---|---|---|---|---|---|---|---|---|---|---|---|');
for (const s of selected.filter((x) => x.kind === 'undisturbed')) {
  const rs = ok.filter((r) => r.scenario === s.name);
  if (!rs.length) continue;
  const mx = (k: keyof AnimRun): number => { const v = rs.map((r) => Number(r[k])).filter((x) => x === x); return v.length ? Math.max(...v) : Number.NaN; };
  const mean = (k: keyof AnimRun): number => { const v = rs.map((r) => Number(r[k])).filter((x) => x === x); return v.length ? v.reduce((a, b) => a + b, 0) / v.length : Number.NaN; };
  out(`| ${s.name} | ${rs.length} | ${rs.reduce((a, r) => a + r.takeovers, 0)} | ${f(mean('slipMean'), 4)} | ${f(mx('slipP95'))} | ${f(mx('slipMax'))} | ${f(mx('footPenMax'), 4)} | ${f(mx('maxPenetration'), 4)} | ${f(mean('speed'))} (${s.speed ?? '-'}) | ${f(mx('speedErr'))} | ${f(mx('turnErr'))} | ${f(mx('maxLimitDeg'), 2)} | ${f(mean('msAnimated'), 3)} |`);
}

// ---- take-overs ----
const groups = new Map<string, Res[]>();
for (const r of ok.filter((x) => x.kind === 'takeover')) {
  const m = /^(push|shot|wall|ledge|host)-(\d\.\d)(?:-(\w+))?(?:-(\d+))?$/.exec(r.scenario);
  const trig = m ? (m[1] === 'push' ? `push ${m[4]} ${m[3]}` : m[1] === 'shot' ? `shot ${m[3]}` : m[1]!) : r.scenario;
  const key = `${trig}|${m ? m[2] : ''}`;
  if (!groups.has(key)) groups.set(key, []);
  groups.get(key)!.push(r);
}
out('\n## Take-overs (per trigger x speed; recovered = balance held, split from clean falls; continuity: part position change made by the switch (m) / COM velocity change made by the switch minus J/M (m/s); first step: horizontal COM velocity change over the first physical step minus J/M, the physics response)');
out('| trigger | speed | runs | took over | reason | recovered | returned to anim | clean fall | failed | steps (mean) | pos jump max | COM jump max | first step max | vel clamp max | pen max | limit max |');
out('|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|');
const order = [...groups.keys()].sort((a, b) => { const [ta, va] = a.split('|'); const [tb, vb] = b.split('|'); return ta! === tb! ? Number(va) - Number(vb) : ta!.localeCompare(tb!, 'en', { numeric: true }); });
const tot = { runs: 0, took: 0, rec: 0, ret: 0, fall: 0, fail: 0 };
for (const k of order) {
  const rs = groups.get(k)!, [trig, v] = k.split('|');
  const took = rs.filter((r) => r.takeovers > 0);
  const rec = rs.filter((r) => r.outcome === 'recovered').length, fall = rs.filter((r) => r.outcome === 'cleanFall').length, fail = rs.filter((r) => r.outcome === 'failed').length;
  const ret = rs.filter((r) => r.returned).length;
  const reasons = [...new Set(took.map((r) => r.takeoverReason))].join(',');
  const mx = (a: number[]): number => { const v = a.filter((x) => x === x); return v.length ? Math.max(...v) : Number.NaN; };
  tot.runs += rs.length; tot.took += took.length; tot.rec += rec; tot.ret += ret; tot.fall += fall; tot.fail += fail;
  out(`| ${trig} | ${v} | ${rs.length} | ${took.length} | ${reasons || '-'} | ${rec} | ${ret} | ${fall} | ${fail} | ${f(took.reduce((a, r) => a + r.balanceSteps, 0) / Math.max(1, took.length), 1)} | ${f(mx(took.map((r) => r.switchPosJump)), 4)} | ${f(mx(took.map((r) => r.switchComJump)))} | ${f(mx(took.map((r) => r.switchComStep)))} | ${f(mx(took.map((r) => r.velClamp)))} | ${f(mx(rs.map((r) => r.maxPenetration)), 3)} | ${f(mx(rs.map((r) => r.maxLimitDeg)), 1)} |`);
}
out(`\nTotals: ${tot.runs} runs, ${tot.took} took over, ${tot.rec} recovered (${tot.ret} returned to animation), ${tot.fall} clean falls, ${tot.fail} failed.`);

// ---- run-out (recovered runs) ----
out('\n## Run-out of recovered runs (bodyBalanceB movingStart: steps / COM distance from the take-over until below ~0.9 m/s; stop: until the COM is below 0.2 m/s; mean [min-max])');
out('| trigger | speed | recovered | run-outs | run-out steps | run-out dist (m) | stopped | stop steps | stop dist (m) |');
out('|---|---|---|---|---|---|---|---|---|');
for (const k of order) {
  const rs = groups.get(k)!.filter((r) => r.outcome === 'recovered'), [trig, v] = k.split('|');
  if (!rs.length) continue;
  const st = (a: number[], d = 2): string => { const x = a.filter((y) => y === y); return x.length ? `${f(x.reduce((p, q) => p + q, 0) / x.length, d)} [${f(Math.min(...x), d)}-${f(Math.max(...x), d)}]` : '-'; };
  const ro = rs.filter((r) => r.runOutSteps === r.runOutSteps), so = rs.filter((r) => r.stopDist === r.stopDist);
  out(`| ${trig} | ${v} | ${rs.length} | ${ro.length} | ${st(ro.map((r) => r.runOutSteps), 1)} | ${st(ro.map((r) => r.runOutDist))} | ${so.length} | ${st(so.map((r) => r.stopSteps), 1)} | ${st(so.map((r) => r.stopDist))} |`);
}

// ---- return to animation ----
const rets = ok.filter((r) => r.returned);
if (rets.length) {
  const v = (k: keyof AnimRun): number[] => rets.map((r) => Number(r[k])).filter((x) => x === x).sort((a, b) => a - b);
  const q = (a: number[], p: number): number => a[Math.min(a.length - 1, Math.floor(p * (a.length - 1)))]!;
  const sj = v('returnSpeedJump'), hj = v('returnHeightJump'), bj = v('baseSpeedJump'), dt = rets.map((r) => r.returnAt - r.takeoverAt).sort((a, b) => a - b);
  out(`\n## Return to animation (${rets.length} runs): pelvis speed jump per step over the blend + 0.5 s: median ${f(q(sj, 0.5))} p95 ${f(q(sj, 0.95))} max ${f(sj[sj.length - 1]!)} m/s (ordinary animated walking p95 per run: median ${f(q(bj, 0.5))}); pelvis height change over the blend + 0.5 s: median ${f(q(hj, 0.5))} max ${f(hj[hj.length - 1]!)} m; take-over to animated: median ${f(q(dt, 0.5), 2)} s.`);
}
const msA = ok.map((r) => r.msAnimated).filter((x) => x === x), msP = ok.map((r) => r.msPhysical).filter((x) => x === x);
const avg = (a: number[]): number => a.reduce((x, y) => x + y, 0) / Math.max(1, a.length);
out(`\nStep time (world.timings.total, ms/step, mean over runs): animated ${f(avg(msA))}, physical ${f(avg(msP))}.`);
out(`Determinism: ${detOk}/${again.length} scenarios reproduce their seed-${seeds[0]} hash${detBad.length ? ` (differ: ${detBad.join(', ')})` : ''}.`);
if (errors.length) out(`Errors: ${errors.length}`);
if (values.verbose) for (const r of ok) console.log(`${r.scenario} s${r.seed}: ${r.outcome} ${r.takeoverReason} fell ${f(r.fellAt, 2)} ${r.fallReason} ret ${r.returned} | ${r.events.join('; ')}`);
mkdirSync(outDir, { recursive: true });
writeFileSync(join(outDir, 'summary.json'), JSON.stringify({ spine, source, seeds, useeds, runs: ok.map(({ events: _e, ...r }) => r), errors: errors.length, determinism: { ok: detOk, of: again.length, differ: detBad } }, null, 1) + '\n');
writeFileSync(join(outDir, 'report.md'), lines.join('\n') + '\n');
console.log(`\n(${((performance.now() - t0) / 1000).toFixed(0)} s) ${join(outDir, 'summary.json')}`);
process.exit(0);
