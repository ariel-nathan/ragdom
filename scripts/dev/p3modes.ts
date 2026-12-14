// @ts-nocheck
// Pass counts per mode and per family of phase 3 summaries side by side. Usage: npx tsx scripts/dev/p3modes.ts a/summary.json b/summary.json ...
import { readFileSync } from 'node:fs';
const S = process.argv.slice(2).map((f) => JSON.parse(readFileSync(f, 'utf8')));
const keyM = (r) => r.scenario.split('@')[1], keyF = (r) => r.scenario.replace(/^p3-/, '').split('-')[0] + '@' + r.scenario.split('@')[1];
for (const key of [keyM, keyF]) {
  const ks = [...new Set(S[0].runs.map(key))].sort();
  for (const k of ks) {
    const v = S.map((s) => s.runs.filter((r) => key(r) === k && r.pass).length);
    if (key === keyF && v.every((x) => x === v[0])) continue;
    console.log(k.padEnd(24), v.join('  '), v.length > 1 ? '(' + (v[v.length - 1] - v[0]) + ')' : '');
  }
  console.log('--');
}
console.log('total', S.map((s) => s.runs.filter((r) => r.pass).length).join('  '));
