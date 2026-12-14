// @ts-nocheck
// Compare two phase 3 summaries run by run: pass flips, hash (poses) differences, totals.
// Usage: npx tsx scripts/dev/p3cmp.ts reports/phase3-a/summary.json reports/phase3-b/summary.json
import { readFileSync } from 'node:fs';
const [a, b] = process.argv.slice(2, 4).map((f) => JSON.parse(readFileSync(f, 'utf8')));
const key = (r) => r.scenario + '#' + r.seed;
const A = new Map(a.runs.map((r) => [key(r), r]));
let flips = 0, hashDiff = 0, missing = 0;
const pa = a.runs.filter((r) => r.pass).length, pb = b.runs.filter((r) => r.pass).length;
for (const r of b.runs) {
  const o = A.get(key(r));
  if (!o) { missing++; continue; }
  if (o.pass !== r.pass) { flips++; console.log((r.pass ? 'FAIL->PASS ' : 'PASS->FAIL ') + key(r)); }
  if (o.analysis?.hash !== r.analysis?.hash) hashDiff++;
}
console.log(`runs ${a.runs.length} / ${b.runs.length}, pass ${pa} -> ${pb}, flips ${flips}, poses-hash differences ${hashDiff}, missing ${missing}`);
