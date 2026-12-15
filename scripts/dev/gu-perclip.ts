// Dev: per-clip table from a phase 5 summary.json (runs whose first get-up played that clip; mirror images together).
//   npx tsx scripts/dev/gu-perclip.ts reports/phase5-<name>/summary.json
import { readFileSync } from 'node:fs';
interface A { clip: string; stood: boolean; timeToStand: number; blendJump: number; blendSpeed: number; playSpeed: number; clipPenetration: number; slipHand: number; slipFoot: number; limitViolationDeg: number; attempts: number }
const j = JSON.parse(readFileSync(process.argv[2]!, 'utf8')) as { runs: { scenario: string; pass: boolean; analysis: A }[] };
const by = new Map<string, { scenario: string; pass: boolean; analysis: A }[]>();
for (const r of j.runs) { if (!r.analysis.clip) continue; const k = r.analysis.clip.replace(/~m$/, ''); (by.get(k) ?? by.set(k, []).get(k)!).push(r); }
const mx = (xs: number[]): number => xs.reduce((a, b) => (Number.isFinite(b) ? Math.max(a, b) : a), 0);
const med = (xs: number[]): number => { const v = xs.filter(Number.isFinite).sort((a, b) => a - b); return v.length ? v[Math.floor(v.length / 2)]! : NaN; };
console.log('| clip | runs (passed) | time to stand s (median / max) | blend jump mm (max) | part speed m/s (max) | clip penetration mm (max) | slip mm (max) | limit deg (max) |');
console.log('|---|---|---|---|---|---|---|---|');
for (const [k, rs] of [...by.entries()].sort()) {
  const a = rs.map((r) => r.analysis);
  console.log(`| ${k} | ${rs.length} (${rs.filter((r) => r.pass).length}) | ${med(a.map((x) => x.timeToStand)).toFixed(1)} / ${mx(a.map((x) => x.timeToStand)).toFixed(1)} | ${(1000 * mx(a.map((x) => x.blendJump))).toFixed(1)} | ${mx(a.map((x) => Math.max(x.blendSpeed, x.playSpeed))).toFixed(2)} | ${(1000 * mx(a.map((x) => x.clipPenetration))).toFixed(1)} | ${(1000 * mx(a.map((x) => Math.max(x.slipHand, x.slipFoot)))).toFixed(1)} | ${mx(a.map((x) => x.limitViolationDeg)).toFixed(1)} |`);
}
