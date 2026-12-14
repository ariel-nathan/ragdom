// @ts-nocheck
// Per-variant pass counts and failed-check counts of a phase 3 summary.json: npx tsx scripts/dev/p3fails.ts <summary.json> [family]
import { readFileSync } from 'node:fs';
const j = JSON.parse(readFileSync(process.argv[2], 'utf8'));
const fam = process.argv[3];
const by = new Map();
for (const r of j.runs) {
  if (fam && !r.scenario.startsWith(`p3-${fam}-`)) continue;
  const v = r.scenario.replace(/^p3-/, '');
  const e = by.get(v) ?? { n: 0, p: 0, f: new Map(), seeds: [] };
  e.n++; if (r.pass) e.p++; else e.seeds.push(r.seed);
  for (const c of r.failed ?? []) { const k = c.replace(/ \(.*$/, '').slice(0, 60); e.f.set(k, (e.f.get(k) ?? 0) + 1); }
  by.set(v, e);
}
for (const [k, e] of by) console.log(k.padEnd(34), `${e.p}/${e.n}`.padStart(6), e.seeds.length ? `fail seeds ${e.seeds.join(',')}` : '', [...e.f].map(([c, n]) => `\n      ${n}x ${c}`).join(''));
