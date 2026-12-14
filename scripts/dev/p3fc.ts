// @ts-nocheck
// Failed-check counts of two phase 3 summaries for scenarios matching a regex. Usage: npx tsx scripts/dev/p3fc.ts a b regex
import { readFileSync } from 'node:fs';
const [a, b] = process.argv.slice(2, 4).map((f) => JSON.parse(readFileSync(f, 'utf8')));
const re = new RegExp(process.argv[4] ?? '.');
const cnt = (s) => { const m = {}; for (const r of s.runs) if (re.test(r.scenario)) for (const c of (r.failed ?? [])) m[c.name ?? c] = (m[c.name] ?? 0) + 1; return m; };
const A = cnt(a), B = cnt(b);
for (const k of new Set([...Object.keys(A), ...Object.keys(B)])) console.log(String(A[k] ?? 0).padStart(4), String(B[k] ?? 0).padStart(4), k);
for (const s of [a, b]) { const m = {}; for (const r of s.runs) if (re.test(r.scenario) && !r.pass) m[r.scenario] = (m[r.scenario] ?? '') + r.seed + ','; console.log(JSON.stringify(m)); }
