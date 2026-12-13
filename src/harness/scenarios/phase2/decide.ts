/**
 * Decision mode: compare two phase 2 summaries family by family (pass and recovered rates) with a two-proportion z test.
 * A change is marked significant when |z| >= 2 (about p < 0.05, a rough screen, not a corrected multiple-comparison test).
 */
import type { SummaryJson } from '../../report.js';
import { familyTable, type FamilyRow } from './report.js';

export const SIGNIFICANT_Z = 2;

/** Two-proportion z (pooled) of b vs a: positive = b higher. 0 when undefined (empty or degenerate samples). */
export function twoProportionZ(a: number, na: number, b: number, nb: number): number {
  if (na <= 0 || nb <= 0) return 0;
  const pooled = (a + b) / (na + nb);
  const se = Math.sqrt(pooled * (1 - pooled) * (1 / na + 1 / nb));
  return se > 0 ? (b / nb - a / na) / se : 0;
}

export interface FamilyDelta {
  readonly family: string;
  readonly recoveryRequired: boolean;
  readonly base: { runs: number; passed: number; recovered: number };
  readonly cur: { runs: number; passed: number; recovered: number };
  readonly zPass: number;
  readonly zRecovered: number;
}

export interface Comparison {
  readonly deltas: readonly FamilyDelta[];
  readonly base: { runs: number; passed: number; recovered: number; requiredRuns: number; requiredRecovered: number };
  readonly cur: { runs: number; passed: number; recovered: number; requiredRuns: number; requiredRecovered: number };
  readonly zPass: number;
  readonly zRecovered: number;
  /** Families whose pass or recovered rate got significantly worse. */
  readonly worse: readonly string[];
  readonly better: readonly string[];
}

const zero = { runs: 0, passed: 0, recovered: 0 };
const pick = (r: FamilyRow | undefined): { runs: number; passed: number; recovered: number } => (r ? { runs: r.runs, passed: r.passed, recovered: r.recovered } : zero);

export function compareSummaries(baseline: SummaryJson, current: SummaryJson): Comparison {
  const b = familyTable(baseline);
  const c = familyTable(current);
  const names = [...new Set([...c.rows.map((r) => r.family), ...b.rows.map((r) => r.family)])];
  const deltas = names.map((family): FamilyDelta => {
    const br = b.rows.find((r) => r.family === family);
    const cr = c.rows.find((r) => r.family === family);
    const base = pick(br);
    const cur = pick(cr);
    return {
      family,
      recoveryRequired: (cr ?? br)!.recoveryRequired,
      base,
      cur,
      zPass: twoProportionZ(base.passed, base.runs, cur.passed, cur.runs),
      zRecovered: twoProportionZ(base.recovered, base.runs, cur.recovered, cur.runs),
    };
  });
  const worse = deltas.filter((d) => d.zPass <= -SIGNIFICANT_Z || d.zRecovered <= -SIGNIFICANT_Z).map((d) => d.family);
  const better = deltas.filter((d) => d.zPass >= SIGNIFICANT_Z || d.zRecovered >= SIGNIFICANT_Z).map((d) => d.family);
  const reqRuns = (t: typeof b.totals): { runs: number; passed: number; recovered: number; requiredRuns: number; requiredRecovered: number } => ({ runs: t.runs, passed: t.passed, recovered: t.recovered, requiredRuns: t.requiredRuns, requiredRecovered: t.requiredRecovered });
  return {
    deltas,
    base: reqRuns(b.totals),
    cur: reqRuns(c.totals),
    zPass: twoProportionZ(b.totals.passed, b.totals.runs, c.totals.passed, c.totals.runs),
    zRecovered: twoProportionZ(b.totals.requiredRecovered, b.totals.requiredRuns, c.totals.requiredRecovered, c.totals.requiredRuns),
    worse,
    better,
  };
}

const mark = (z: number): string => (z >= SIGNIFICANT_Z ? '+*' : z <= -SIGNIFICANT_Z ? '-*' : '  ');
const signed = (n: number): string => (n > 0 ? `+${n}` : String(n));
const pct = (n: number, d: number): string => (d > 0 ? `${((100 * n) / d).toFixed(0)}%` : '-');

/** Console table: per family baseline -> current (counts, delta in percentage points, significance mark), totals, and the worse list. */
export function formatComparison(c: Comparison, labels: { base: string; cur: string } = { base: 'baseline', cur: 'current' }): string {
  const w = Math.max(6, ...c.deltas.map((d) => d.family.length)) + 4;
  const cell = (b: { runs: number; passed: number; recovered: number }, k: 'passed' | 'recovered', cur: { runs: number; passed: number; recovered: number }, z: number): string => {
    const dp = cur.runs > 0 && b.runs > 0 ? Math.round((100 * cur[k]) / cur.runs - (100 * b[k]) / b.runs) : 0;
    return `${`${b[k]}/${b.runs} -> ${cur[k]}/${cur.runs}`.padEnd(20)}${`${signed(dp)}pp`.padStart(7)} ${mark(z)}`;
  };
  const lines = [`${labels.base} -> ${labels.cur}   (+* / -* = two-proportion |z| >= ${SIGNIFICANT_Z})`, `${'family'.padEnd(w)}${'pass'.padEnd(32)}recovered`];
  for (const d of c.deltas) lines.push(`${(d.family + (d.recoveryRequired ? ' *' : '')).padEnd(w)}${cell(d.base, 'passed', d.cur, d.zPass).padEnd(32)}${cell(d.base, 'recovered', d.cur, d.zRecovered)}`);
  lines.push('* = recovery required');
  lines.push(`PASS      ${c.base.passed}/${c.base.runs} (${pct(c.base.passed, c.base.runs)}) -> ${c.cur.passed}/${c.cur.runs} (${pct(c.cur.passed, c.cur.runs)})  ${mark(c.zPass)}  z=${c.zPass.toFixed(1)}`);
  lines.push(`RECOVERED ${c.base.requiredRecovered}/${c.base.requiredRuns} (${pct(c.base.requiredRecovered, c.base.requiredRuns)}) -> ${c.cur.requiredRecovered}/${c.cur.requiredRuns} (${pct(c.cur.requiredRecovered, c.cur.requiredRuns)})  ${mark(c.zRecovered)}  z=${c.zRecovered.toFixed(1)}  (recovery-required families)`);
  lines.push(c.worse.length ? `SIGNIFICANTLY WORSE: ${c.worse.join(', ')}` : 'significantly worse: none');
  if (c.better.length) lines.push(`significantly better: ${c.better.join(', ')}`);
  return lines.join('\n');
}
