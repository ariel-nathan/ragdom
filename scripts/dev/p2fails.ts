// @ts-nocheck
// Failed-check counts per scenario prefix of two phase 2 summaries. Usage: npx tsx scripts/dev/p2fails.ts a/summary.json b/summary.json [scenario regex]
import { readFileSync } from 'node:fs';
const [a, b] = process.argv.slice(2, 4).map((f) => JSON.parse(readFileSync(f, 'utf8')));
const re = new RegExp(process.argv[4] ?? '.');
const cnt = (s) => { const m = {}; for (const r of s.runs) if (re.test(r.scenario + " J" + r.meta.J)) for (const c of r.checks) if (!c.pass) m[c.name] = (m[c.name] ?? 0) + 1; return m; };
const A = cnt(a), B = cnt(b);
for (const k of new Set([...Object.keys(A), ...Object.keys(B)])) if ((A[k] ?? 0) !== (B[k] ?? 0)) console.log(String(A[k] ?? 0).padStart(4), String(B[k] ?? 0).padStart(4), k);
const key = (r) => r.scenario + '#' + r.seed, M = new Map(a.runs.map((r) => [key(r), r]));
const fl = {}; for (const r of b.runs) { if (!re.test(r.scenario + " J" + r.meta.J)) continue; const o = M.get(key(r)); if (o && o.pass !== r.pass) { const k = (r.pass ? '+ ' : '- ') + r.scenario; fl[k] = (fl[k] ?? 0) + 1; } }
for (const [k, v] of Object.entries(fl).sort()) console.log(v, k);
