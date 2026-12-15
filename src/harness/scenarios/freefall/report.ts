/** Free-fall report tables: per family and variant, by mode. */
import type { Check } from '../../types.js';
import type { FreefallAnalysis } from './judge.js';
import { FF_MODES } from './targets.js';

export interface FfRun {
  readonly scenario: string;
  readonly seed: number;
  readonly pass: boolean;
  readonly checks: readonly Check[];
  readonly analysis: FreefallAnalysis;
}

export function parseFfName(name: string): { family: string; variant: string; mode: string } {
  const m = /^ff-([^-]+)-(.+)@(\w+)$/.exec(name);
  return m ? { family: m[1]!, variant: m[2]!, mode: m[3]! } : { family: name, variant: '', mode: '' };
}

function quant(xs: number[], q: number): number {
  const v = xs.filter((x) => Number.isFinite(x)).sort((a, b) => a - b);
  const inf = xs.filter((x) => x === Infinity).length;
  const all = [...v, ...new Array<number>(inf).fill(Infinity)];
  if (!all.length) return Number.NaN;
  return all[Math.min(all.length - 1, Math.floor(q * (all.length - 1) + 0.5))]!;
}
const n1 = (x: number): string => (Number.isNaN(x) ? '-' : x === Infinity ? 'inf' : x.toFixed(1));
const n2 = (x: number): string => (Number.isNaN(x) ? '-' : x === Infinity ? 'inf' : x.toFixed(2));

/** One row per (key, mode): pass, feet-first, stood, fell, head v / J, limit, rest, first-contact groups. */
export function ffTable(runs: readonly FfRun[], key: (r: FfRun) => string, title: string, modes: readonly string[] = FF_MODES): string {
  const g = new Map<string, Map<string, FfRun[]>>();
  for (const r of runs) {
    const k = key(r), { mode } = parseFfName(r.scenario);
    if (!g.has(k)) g.set(k, new Map());
    const m = g.get(k)!;
    if (!m.has(mode)) m.set(mode, []);
    m.get(mode)!.push(r);
  }
  const head = `| ${title} | mode | pass | feet first | stood | fell | head v med/max (m/s) | head J med/max (N·s) | limit max (deg) | rest med/max (s) | net assist max (N) | first contact |`;
  const lines = [head, `|${head.split('|').slice(1, -1).map(() => '---').join('|')}|`];
  for (const [k, m] of g) {
    for (const mode of modes) {
      const rs = m.get(mode);
      if (!rs) continue;
      const A = rs.map((r) => r.analysis);
      const groups = new Map<string, number>();
      for (const a of A) groups.set(a.firstGroup || 'none', (groups.get(a.firstGroup || 'none') ?? 0) + 1);
      const fc = [...groups].sort((a, b) => b[1] - a[1]).map(([n, c]) => `${n} ${c}`).join(', ');
      lines.push(`| ${k} | ${mode} | ${rs.filter((r) => r.pass).length}/${rs.length} | ${A.filter((a) => a.firstGroup === 'foot').length}/${A.length} | ${A.filter((a) => a.stood).length} | ${A.filter((a) => a.fell).length} | ${n1(quant(A.map((a) => a.headImpactSpeed), 0.5))} / ${n1(Math.max(...A.map((a) => a.headImpactSpeed)))} | ${n1(quant(A.map((a) => a.headImpulse), 0.5))} / ${n1(Math.max(...A.map((a) => a.headImpulse)))} | ${n1(Math.max(...A.map((a) => a.limitViolationDeg)))} | ${n1(quant(A.map((a) => a.timeToRest), 0.5))} / ${n1(quant(A.map((a) => a.timeToRest), 1))} | ${n2(Math.max(...A.map((a) => a.netAssist)))} | ${fc} |`);
    }
  }
  return lines.join('\n');
}

/** Per check name: how many runs of each mode failed it. */
export function ffFailureTable(runs: readonly FfRun[], modes: readonly string[] = FF_MODES): string {
  const counts = new Map<string, Map<string, number>>();
  for (const r of runs) {
    const { mode } = parseFfName(r.scenario);
    for (const c of r.checks) {
      if (c.pass) continue;
      const name = c.name.replace(/\s*\(.*?\)\s*$/, '').trim();
      if (!counts.has(name)) counts.set(name, new Map());
      const m = counts.get(name)!;
      m.set(mode, (m.get(mode) ?? 0) + 1);
    }
  }
  const lines = [`| failed check | ${modes.join(' | ')} |`, `|---|${modes.map(() => '---').join('|')}|`];
  for (const [n, m] of counts) lines.push(`| ${n} | ${modes.map((md) => m.get(md) ?? 0).join(' | ')} |`);
  return lines.join('\n');
}
