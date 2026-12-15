// @ts-nocheck
// Rest diversity probe: many falls, the final rest of each (class + pose descriptor), distribution of rest classes by push
// direction and diversity numbers (mean pairwise joint-angle distance, within class and overall).
//   [RAGDOM_SPINE=4] [P3_FALL='{...}'] npx tsx scripts/dev/rest-div.ts run <name> [--jobs 5] [--seeds 1-10] [--only regex]
//   npx tsx scripts/dev/rest-div.ts show <name>            (tables of a saved run)
//   npx tsx scripts/dev/rest-div.ts cmp <nameA> <nameB>    (side by side)
// Saves reports/restdiv-<name>.json. Runs: phase 3 protective push100/150/200 x 8 directions, collapse-standing, ko-standing,
// ko-falling, slopes, trips, thrown, woundedDir (shot legs that collapse), and falls out of animated walking (1 and 2 m/s,
// pelvis push 100/150 N·s toward 0/90/180/270), each for the scenario's length + RD_EXTRA (3) s.
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { runPool } from '../scenario-pool.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '../..');
const [cmd, nameA, nameB] = process.argv.slice(2);
const arg = (k, d) => { const i = process.argv.indexOf('--' + k); return i > 0 ? process.argv[i + 1] : d; };
const file = (n) => resolve(root, `reports/restdiv-${n}.json`);

const LEGS = ['hip_l', 'knee_l', 'hip_r', 'knee_r'];
function vec(a) {
  const g = (j, d) => a.ang[j]?.[d] ?? 0;
  const sum = (re, d) => Object.keys(a.ang).filter((k) => re.test(k)).reduce((s, k) => s + (a.ang[k][d] ?? 0), 0);
  return [
    g('hip_l', 'flexion'), g('hip_l', 'abduction'), g('hip_l', 'rotation'), g('knee_l', 'flexion'),
    g('hip_r', 'flexion'), g('hip_r', 'abduction'), g('hip_r', 'rotation'), g('knee_r', 'flexion'),
    g('shoulder_l', 'flexion'), g('shoulder_l', 'abduction'), g('shoulder_l', 'rotation'), g('elbow_l', 'flexion'),
    g('shoulder_r', 'flexion'), g('shoulder_r', 'abduction'), g('shoulder_r', 'rotation'), g('elbow_r', 'flexion'),
    sum(/^(lumbar|thoracic|spine)/, 'lateralBend'), sum(/^(lumbar|thoracic|spine)/, 'rotation'),
    sum(/^(neck|head)/, 'rotation'), sum(/^(neck|head)/, 'flexion'),
  ];
}
const DIMS = ['hipLf', 'hipLa', 'hipLr', 'kneeL', 'hipRf', 'hipRa', 'hipRr', 'kneeR', 'shLf', 'shLa', 'shLr', 'elbL', 'shRf', 'shRa', 'shRr', 'elbR', 'trunkBend', 'trunkTwist', 'headTurn', 'headFlex'];
const dist = (u, v) => Math.sqrt(u.reduce((s, x, i) => s + (x - v[i]) ** 2, 0) / u.length);
function meanPair(vs) {
  let s = 0, n = 0;
  for (let i = 0; i < vs.length; i++) for (let k = i + 1; k < vs.length; k++) { s += dist(vs[i], vs[k]); n++; }
  return n ? s / n : NaN;
}
/** Leg crossing: signed separation of the feet along the pelvis's left axis (m; < 0 = crossed). */
function crossing(a) {
  const P = a.parts, p = (n) => { const i = P.indexOf(n); return [a.pos[3 * i], a.pos[3 * i + 1], a.pos[3 * i + 2]]; };
  const hl = p('thigh_l'), hr = p('thigh_r'), fl = p('foot_l'), fr = p('foot_r');
  const lx = hl[0] - hr[0], ly = hl[1] - hr[1], lz = hl[2] - hr[2], L = Math.hypot(lx, ly, lz) || 1;
  return ((fl[0] - fr[0]) * lx + (fl[1] - fr[1]) * ly + (fl[2] - fr[2]) * lz) / L;
}
/** The complained-of canonical rest: supine, both legs straight, both arms out a little, elbows near straight. */
function canonical(a) {
  const v = vec(a);
  return a.cls === 'supine' && Math.max(v[0], v[4]) < 25 && Math.max(v[3], v[7]) < 25 && Math.max(v[11], v[15]) < 40;
}
function group(r) {
  const m = /^p3-push(\d+)-(\d+)@/.exec(r.scenario);
  if (m) return `push ${m[2]}`;
  const w = /^walk-([\d.]+)-(\d+)-/.exec(r.scenario);
  if (w) return `walk ${w[2]}`;
  return r.scenario.replace(/^p3-/, '').replace(/@protective$/, '').replace(/-[lr]$/, '').replace(/^(slope|trip|thrown|woundedDir)-.*/, '$1');
}
const CLS = ['supine', 'prone', 'side_l', 'side_r', 'seated', 'kneeling', 'allFours', 'other'];

function tables(runs0) {
  const lines = [];
  // falls only: a run in which no bodyFall ever ran (a walker that recovered) is not a rest
  const runs = runs0.filter((r) => r.a.fallPhase !== -1);
  if (runs.length !== runs0.length) lines.push(`(${runs0.length - runs.length} runs without a fall left out)`);
  const groups = [...new Set(runs.map(group))];
  lines.push('| group | n | ' + CLS.join(' | ') + ' | canonical | diversity (deg) |');
  lines.push('|---|---|' + CLS.map(() => '---').join('|') + '|---|---|');
  for (const g of groups) {
    const rs = runs.filter((r) => group(r) === g);
    const c = CLS.map((k) => rs.filter((r) => r.a.cls === k).length);
    lines.push(`| ${g} | ${rs.length} | ${c.join(' | ')} | ${rs.filter((r) => canonical(r.a)).length} | ${meanPair(rs.map((r) => vec(r.a))).toFixed(1)} |`);
  }
  const all = runs.map((r) => vec(r.a));
  const c = CLS.map((k) => runs.filter((r) => r.a.cls === k).length);
  lines.push(`| **all** | ${runs.length} | ${c.join(' | ')} | ${runs.filter((r) => canonical(r.a)).length} | ${meanPair(all).toFixed(1)} |`);
  lines.push('');
  lines.push('Diversity within class (mean pairwise RMS joint-angle distance, deg; n):');
  for (const k of CLS) { const vs = runs.filter((r) => r.a.cls === k).map((r) => vec(r.a)); if (vs.length > 1) lines.push(`  ${k}: ${meanPair(vs).toFixed(1)} (n ${vs.length})`); }
  // per-dim spread within supine
  for (const k of ['supine', 'prone', 'side_l', 'side_r']) {
    const vs = runs.filter((r) => r.a.cls === k).map((r) => vec(r.a));
    if (vs.length < 3) continue;
    const mean = DIMS.map((_, i) => vs.reduce((s, v) => s + v[i], 0) / vs.length);
    const sd = DIMS.map((_, i) => Math.sqrt(vs.reduce((s, v) => s + (v[i] - mean[i]) ** 2, 0) / vs.length));
    lines.push(`  ${k} mean/sd: ` + DIMS.map((d, i) => `${d} ${mean[i].toFixed(0)}/${sd[i].toFixed(0)}`).join(', '));
  }
  // settle class (bodyFall's 'settling' posture) -> final class
  const tr = {};
  for (const r of runs) { const k = `${r.a.settling || '-'}->${r.a.cls}`; tr[k] = (tr[k] ?? 0) + 1; }
  lines.push('Settle class -> final class: ' + Object.entries(tr).sort((a, b) => b[1] - a[1]).map(([k, n]) => `${k} ${n}`).join(', '));
  // time to rest (from the fall layer start; phase 3 runs only) by picked variant
  const tt = runs.filter((r) => r.a.ttr !== undefined && r.a.ttr >= 0);
  if (tt.length) {
    lines.push(`Time to rest (fall start to all parts < 0.1 m/s): mean ${(tt.reduce((s, r) => s + r.a.ttr, 0) / tt.length).toFixed(2)} s, > 4 s in ${tt.filter((r) => r.a.ttr > 4).length}/${tt.length}`);
    const G = ['armL', 'armR', 'legL', 'legR', 'spine', 'neck'];
    for (const k of ['prone', 'supine', 'side_l', 'side_r']) {
      const rs = tt.filter((r) => r.a.fallRest === k && r.a.pick?.length);
      if (!rs.length) continue;
      lines.push(`  ${k} (n ${rs.length}): ` + G.map((g, gi) => g + ' ' + [0, 1, 2, 3, 4].map((v) => { const x = rs.filter((r) => r.a.pick[gi] === v); return x.length ? `${v}:${x.length}/${(x.reduce((s, r) => s + r.a.ttr, 0) / x.length).toFixed(1)}` : ''; }).filter(Boolean).join(' ')).join(' | '));
    }
  }
  const cr = runs.map((r) => crossing(r.a));
  lines.push(`Legs crossed (feet swapped sides): ${cr.filter((x) => x < 0).length}/${runs.length}; feet separation mean ${(cr.reduce((s, x) => s + x, 0) / cr.length).toFixed(2)} m`);
  const moving = runs.filter((r) => r.a.maxSpeed > 0.1).length, pen = runs.filter((r) => r.a.lowest < -0.03).length;
  lines.push(`At the end: part speed > 0.1 m/s in ${moving}/${runs.length}; part below ground > 3 cm in ${pen}/${runs.length}; fall phase != REST in ${runs.filter((r) => r.a.fallPhase !== 4 && r.a.fallPhase !== -1).length}`);
  return lines.join('\n');
}

if (cmd === 'run') {
  const jobs = Number(arg('jobs', '5'));
  const [s0, s1] = arg('seeds', '1-10').split('-').map(Number);
  const seeds = []; for (let s = s0; s <= (s1 ?? s0); s++) seeds.push(s);
  const sc = [];
  for (const J of [100, 150, 200]) for (const d of [0, 45, 90, 135, 180, 225, 270, 315]) sc.push(`p3-push${J}-${String(d).padStart(3, '0')}@protective`);
  sc.push('p3-collapse-standing@protective', 'p3-ko-standing@protective', 'p3-ko-falling@protective',
    'p3-slope-down-forward@protective', 'p3-slope-up-backward@protective', 'p3-slope-across-side@protective',
    'p3-trip-forward@protective', 'p3-trip-slip@protective', 'p3-trip-sweep@protective',
    'p3-thrown-backward@protective', 'p3-thrown-side@protective', 'p3-thrown-forward@protective',
    'p3-woundedDir-shin-l@protective', 'p3-woundedDir-knee-r@protective', 'p3-woundedDir-thigh-l@protective');
  for (const v of ['1.0', '2.0']) for (const d of [0, 90, 180, 270]) for (const J of [150, 250]) sc.push(`walk-${v}-${d}-${J}`);
  const only = arg('only'); const list = only ? sc.filter((s) => new RegExp(only).test(s)) : sc;
  const tasks = []; for (const s of list) for (const seed of seeds) tasks.push({ scenario: s, seed });
  console.log(`restdiv ${nameA}: ${tasks.length} runs, ${jobs} jobs, spine ${process.env.RAGDOM_SPINE ?? 2}, P3_FALL ${process.env.P3_FALL ?? '{}'}`);
  const t0 = performance.now();
  const reps = await runPool(tasks, { jobs, save: 'none', outDir: resolve(root, 'reports'), diagEvery: 0, workerFile: new URL('./rest-div-w.ts', import.meta.url), onResult: (_r, d, n) => d % 50 === 0 && console.log(`  ${d}/${n}`) });
  const runs = reps.filter((r) => r.analysis).map((r) => ({ scenario: r.scenario, seed: r.seed, a: r.analysis }));
  for (const e of reps.filter((r) => !r.analysis)) console.log('ERROR', e.scenario, e.seed, e.checks[0]?.name);
  mkdirSync(resolve(root, 'reports'), { recursive: true });
  writeFileSync(file(nameA), JSON.stringify({ name: nameA, spine: process.env.RAGDOM_SPINE ?? '2', fall: process.env.P3_FALL ?? '{}', runs }));
  console.log(`${((performance.now() - t0) / 1000).toFixed(0)} s`);
  console.log(tables(runs));
} else if (cmd === 'show') {
  console.log(tables(JSON.parse(readFileSync(file(nameA), 'utf8')).runs));
} else if (cmd === 'cmp') {
  const A = JSON.parse(readFileSync(file(nameA), 'utf8')).runs, B = JSON.parse(readFileSync(file(nameB), 'utf8')).runs;
  console.log(`## ${nameA}\n` + tables(A) + `\n\n## ${nameB}\n` + tables(B));
}
process.exit(0);
