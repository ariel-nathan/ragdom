import './tune.js';
/**
 * Clean-fall sanity numbers of one run (dev tool, measurement only): peak joint separation, peak limit violation and peak part speed
 * against the judge's CLEAN_FALL limits, and the time of each peak.
 *   npx tsx tests/integration/balance2/sanitytrace.ts --scen random-001 --seed 1
 */
import { runOfficial } from './official.js';
import { peakPartSpeed } from '../../../src/harness/scenarios/phase2/judge.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const r = await runOfficial(opt('scen', 'random-001'), Number(opt('seed', '1')), { keepRecording: true });
const rec = r.recording!;
const peak = (name: string): string => {
  const t = (rec.tracks as unknown as Record<string, ArrayLike<number>>)[name];
  if (!t) return `${name} n/a`;
  let m = -Infinity, at = -1;
  for (let i = 0; i < t.length; i++) if (t[i]! > m) { m = t[i]!; at = i; }
  return `${name} ${m.toFixed(3)} at ${(at * rec.dt).toFixed(2)} s`;
};
console.log(peak('maxJointSeparation'), '| limit 0.03');
console.log(peak('maxLimitViolationDeg'), '| limit 5');
console.log(peak('maxPartSpeed'), `| judged peak (impulse-aware) ${peakPartSpeed(rec, 15).toFixed(2)} | limit 15`);
console.log(r.analysis?.summary, '| balanceLost', r.analysis?.balanceLostAt, r.analysis?.balanceLostReason);
// Per-body pose speed over the push window (what peakPartSpeed scans), top entries.
{
  const nb = rec.bodies.length, stride = rec.poses.length / (rec.steps * nb);
  const w0 = Math.max(1, Math.round(Number(rec.meta?.tFirst ?? 0) / rec.dt));
  const out: string[] = [];
  for (let i = w0; i <= w0 + 3; i++) {
    const row: [number, string][] = [];
    rec.bodies.forEach((b, k) => {
      if (b.role !== 'character' || b.character !== 0) return;
      const o = (i * nb + k) * stride, p = ((i - 1) * nb + k) * stride;
      const v = Math.hypot(rec.poses[o]! - rec.poses[p]!, rec.poses[o + 1]! - rec.poses[p + 1]!, rec.poses[o + 2]! - rec.poses[p + 2]!) / rec.dt;
      row.push([v, (b as { name?: string }).name ?? String(k)]);
    });
    row.sort((a, b) => b[0] - a[0]);
    out.push(`frame ${i}: ` + row.slice(0, 4).map(([v, n]) => `${n} ${v.toFixed(1)}`).join(', '));
  }
  console.log(`struck part ${String(rec.meta?.part)} J ${String(rec.meta?.J)}\n` + out.join('\n'));
}
