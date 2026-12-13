/**
 * Landing map of bodyBalanceB: single commanded steps of the left foot over direction × distance × duration,
 * from standing and right after a push in the step direction; target vs. landing position and time, first
 * contact phase and which part of the sole struck, foot speed, drive saturation, joint-limit margins,
 * swing IK reach / limit corrections, pelvis drop and trunk tilt. Also the reach model for the planner.
 *
 *   npx tsx tests/integration/balance2/landmap.ts [--out name] [--states stand,push45,push60]
 *     [--dirs 0,45,...] [--dists 0.2,0.4,...] [--durs 0.25,0.35,...] [--seed 1] [--jobs 8]
 *     [--tune '{"key":value}'] [--rows all|reachable] [--quiet]
 *
 * Writes reports/landmap-<name>.json ({ config, results }) and prints, per state, a table
 * (rows direction/distance, columns duration; cell = landing error cm | contact time error ms |
 * first-contact phase % + strike t/h/f; '*' meets the acceptance: error <= 5 cm, |time| <= 40 ms,
 * contact phase >= 85 %; '~' after the row label = not reachable) and a summary of the causes.
 * Directions are in the character frame (0 forward, 90 left = outward for the left foot, 270 = crossover).
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { availableParallelism } from 'node:os';
import { Worker } from 'node:worker_threads';
import type { LandResult, LandTask } from './landmapRun.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const nums = (s: string): number[] => s.split(',').map(Number);
const name = opt('out', 'base');
const states = opt('states', 'stand,push45,push60').split(',');
const dirs = nums(opt('dirs', '0,45,90,135,180,225,270,315'));
const dists = nums(opt('dists', '0.2,0.4,0.6,0.8,1.0'));
const durs = nums(opt('durs', '0.25,0.35,0.45,0.6'));
const seed = Number(opt('seed', '1'));
const jobs = Number(opt('jobs', String(Math.max(1, Math.min(8, availableParallelism() - 1)))));
const tune = JSON.parse(opt('tune', process.env.B2TUNE ?? '{}')) as Record<string, number>;
const quiet = args.includes('--quiet');

const tasks: LandTask[] = [];
for (const state of states) for (const dir of dirs) for (const dist of dists) for (const T of durs) tasks.push({ id: tasks.length, state, dir, dist, T, seed, tune });

const results: LandResult[] = new Array(tasks.length);
const t0 = Date.now();
await new Promise<void>((resolve, reject) => {
  let next = 0, done = 0;
  const n = Math.min(jobs, tasks.length);
  for (let i = 0; i < n; i++) {
    const w = new Worker(new URL('./landmapWorker.ts', import.meta.url));
    const give = (): void => { if (next < tasks.length) w.postMessage(tasks[next++]); else void w.terminate(); };
    w.on('message', (m: 'ready' | LandResult | { id: number; error: string }) => {
      if (m === 'ready') { give(); return; }
      if ('error' in m) { reject(new Error(`task ${m.id}: ${m.error}`)); return; }
      results[m.id] = m;
      if (++done === tasks.length) resolve();
      give();
    });
    w.on('error', reject);
  }
});
mkdirSync('reports', { recursive: true });
const file = `reports/landmap-${name}.json`;
writeFileSync(file, JSON.stringify({ config: { states, dirs, dists, durs, seed, tune }, results }, null, 0));

const meets = (r: LandResult): boolean => r.lifted && r.err <= 0.05 && Math.abs(r.timeErr) <= 0.04 && r.contactPhase >= 0.85;
const pad = (s: string, n: number): string => s.padStart(n);
const fin = (x: number): boolean => Number.isFinite(x);
for (const state of states) {
  const rs = results.filter((r) => r.state === state);
  if (!quiet) {
    console.log(`\n== ${state} == cell: land err cm | contact time err ms | first-contact phase % + strike (t toe, h heel, f flat, - none); * = meets`);
    console.log(`${'dir/dist'.padEnd(10)}${durs.map((T) => pad(`T=${T}`, 17)).join('')}`);
    for (const dir of dirs) for (const dist of dists) {
      const row = durs.map((T) => rs.find((r) => r.dir === dir && r.dist === dist && r.T === T)!);
      const lbl = `${dir}/${dist}`;
      let line = (row[0]!.reachable ? lbl : `${lbl}~`).padEnd(10);
      for (const r of row) {
        const c = !r.lifted ? 'no lift' : `${fin(r.err) ? (r.err * 100).toFixed(0) : '?'}|${fin(r.timeErr) ? (r.timeErr * 1000).toFixed(0) : '?'}|${fin(r.contactPhase) ? (r.contactPhase * 100).toFixed(0) : '?'}${r.strike[0] === 'n' ? '-' : r.strike[0]}${meets(r) ? '*' : ' '}${r.fell ? 'F' : ''}`;
        line += pad(c, 17);
      }
      console.log(line);
    }
  }
  const re = rs.filter((r) => r.reachable);
  const ok = re.filter(meets).length;
  const med = (a: number[]): number => { const b = a.filter(fin).sort((x, y) => x - y); return b.length ? b[Math.floor(b.length / 2)]! : NaN; };
  const early = re.filter((r) => r.lifted && r.contactPhase < 0.85);
  const cnt = (a: LandResult[], f: (r: LandResult) => boolean): number => a.filter(f).length;
  console.log(`${state}: reachable ${re.length}/${rs.length}, meet ${ok}; median err ${(med(re.map((r) => r.err)) * 100).toFixed(1)} cm, |time err| ${(med(re.map((r) => Math.abs(r.timeErr))) * 1000).toFixed(0)} ms, short along ${(med(re.map((r) => -r.errLon)) * 100).toFixed(1)} cm`);
  console.log(`  of reachable: no lift ${cnt(re, (r) => !r.lifted)}, err>5cm ${cnt(re, (r) => r.err > 0.05)}, |time|>40ms ${cnt(re, (r) => Math.abs(r.timeErr) > 0.04)}, early contact (<85 %) ${early.length} [toe ${cnt(early, (r) => r.strike === 'toe')}, heel ${cnt(early, (r) => r.strike === 'heel')}, flat ${cnt(early, (r) => r.strike === 'flat')}], fell ${cnt(re, (r) => r.fell)}`);
  console.log(`  swing hip sat >20 % ${cnt(re, (r) => r.satSwing[0]! > 0.2)}, knee ${cnt(re, (r) => r.satSwing[1]! > 0.2)}, ankle ${cnt(re, (r) => r.satSwing[2]! > 0.2)}; stance hip ${cnt(re, (r) => r.satStance[0]! > 0.2)}, knee ${cnt(re, (r) => r.satStance[1]! > 0.2)}, ankle ${cnt(re, (r) => r.satStance[2]! > 0.2)}; IK short >1cm ${cnt(re, (r) => r.ikShort > 0.01)}, IK hip corr >0.05 ${cnt(re, (r) => r.ikCorr[0]! > 0.05)}, ankle corr >0.05 ${cnt(re, (r) => r.ikCorr[2]! > 0.05)}; hip ext <3deg ${cnt(re, (r) => r.limMargin[0]! < 3)}, plantar <3deg ${cnt(re, (r) => r.limMargin[3]! < 3)}`);
}
const all = results.filter((r) => r.reachable);
console.log(`\nALL reachable meet ${all.filter(meets).length}/${all.length}   (${results.length} runs, ${((Date.now() - t0) / 1000).toFixed(0)} s) -> ${file}`);
