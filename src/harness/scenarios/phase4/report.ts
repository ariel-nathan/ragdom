/**
 * Phase 4 report: per-scenario pass counts, the failing checks, and the cross-run checks (impulse scaling,
 * distinct location signatures, determinism) computed from the per-run `info:` values and run hashes.
 */
import type { Check } from '../../types.js';
import { REACT_IMPULSES, REACT_PARTS, FROM, ZONE_CASES } from './targets.js';
import { SIG_TRACKS } from './judge.js';

export interface Phase4Run {
  readonly scenario: string;
  readonly seed: number;
  readonly pass: boolean;
  readonly checks: readonly Check[];
  /** FNV-1a hash of the recorded poses and tracks (determinism). */
  readonly hash: string;
  readonly wallMs: number;
}

/** Cross-run thresholds (see targets.ts for the per-run ones). */
export const CROSS = {
  /** Struck part displacement in the first 0.1 s, 25 vs 10 N·s: the impulse ratio is 2.5 (momentum alone gives ~2.5 before the muscles act). */
  comScaleMin: 1.5,
  /** Summed reaction signature (deg), 25 vs 10 N·s: the reaction grows with the hit. */
  sigScaleMin: 1.2,
  /** Smallest distance (deg, Euclidean over the 15 signature joints) between the mean signatures of two hit locations. */
  sigDistMin: 5,
} as const;

const SIG = SIG_TRACKS;

const infoOf = (r: Phase4Run, name: string): number => r.checks.find((c) => c.name === `info: ${name}`)?.value ?? Number.NaN;
const mean = (xs: number[]): number => { const v = xs.filter(Number.isFinite); return v.length ? v.reduce((a, b) => a + b, 0) / v.length : Number.NaN; };

export interface CrossCheck { readonly name: string; readonly pass: boolean; readonly value: number; readonly limit: number; readonly op: string }

export function crossChecks(runs: readonly Phase4Run[]): CrossCheck[] {
  const out: CrossCheck[] = [];
  const by = (name: string): Phase4Run[] => runs.filter((r) => r.scenario === name);
  const [jLo, jHi] = [REACT_IMPULSES[0]!, REACT_IMPULSES[REACT_IMPULSES.length - 1]!];
  for (const p of REACT_PARTS) for (const from of FROM) {
    const lo = by(`p4-react-${p.label}-${from}-${jLo}`), hi = by(`p4-react-${p.label}-${from}-${jHi}`);
    if (!lo.length || !hi.length) continue;
    const com = mean(hi.map((r) => infoOf(r, 'struck part displacement along the hit'))) / mean(lo.map((r) => infoOf(r, 'struck part displacement along the hit')));
    out.push({ name: `scaling ${p.label}-${from}: struck part displacement (0.1 s) ${jHi}/${jLo} N·s`, pass: com >= CROSS.comScaleMin, value: com, limit: CROSS.comScaleMin, op: '>=' });
    const sum = (r: Phase4Run): number => SIG.reduce((a, s) => a + infoOf(r, `signature ${s}`), 0);
    const sig = mean(hi.map(sum)) / mean(lo.map(sum));
    out.push({ name: `scaling ${p.label}-${from}: summed signature ${jHi}/${jLo} N·s`, pass: sig >= CROSS.sigScaleMin, value: sig, limit: CROSS.sigScaleMin, op: '>=' });
  }
  // mean signature per location (heavy hits, every direction and seed)
  const sigs = [
    ...REACT_PARTS.map((p) => ({ label: p.label, rs: runs.filter((r) => r.scenario.startsWith(`p4-react-${p.label}-`) && r.scenario.endsWith(`-${jHi}`)) })),
    ...ZONE_CASES.map((z) => ({ label: z.label, rs: runs.filter((r) => r.scenario.startsWith(`p4-zone-${z.label}-`)) })),
  ].map(({ label, rs }) => ({ label, v: SIG.map((s) => mean(rs.map((r) => infoOf(r, `signature ${s}`)))) })).filter((s) => s.v.every(Number.isFinite));
  for (let a = 0; a < sigs.length; a++) for (let b = a + 1; b < sigs.length; b++) {
    const d = Math.hypot(...sigs[a]!.v.map((x, i) => x - sigs[b]!.v[i]!));
    out.push({ name: `signature distinct: ${sigs[a]!.label} vs ${sigs[b]!.label}`, pass: d >= CROSS.sigDistMin, value: d, limit: CROSS.sigDistMin, op: '>=' });
  }
  return out;
}

/** Determinism: runs of the same (scenario, seed) must share a hash. */
export function determinismCheck(a: readonly Phase4Run[], b: readonly Phase4Run[]): CrossCheck {
  let bad = 0, n = 0;
  for (const r of b) {
    const o = a.find((x) => x.scenario === r.scenario && x.seed === r.seed);
    if (!o) continue;
    n++;
    if (o.hash !== r.hash) bad++;
  }
  return { name: `determinism: same seed → same hash (${n} pairs)`, pass: bad === 0 && n > 0, value: bad, limit: 0, op: '==' };
}

export interface Phase4Summary {
  readonly runs: number;
  readonly passed: number;
  readonly scenarios: readonly { name: string; runs: number; passed: number; failing: Record<string, number> }[];
  readonly cross: readonly CrossCheck[];
}

export function summarise(runs: readonly Phase4Run[], extra: readonly CrossCheck[] = []): Phase4Summary {
  const names = [...new Set(runs.map((r) => r.scenario))];
  const scenarios = names.map((name) => {
    const rs = runs.filter((r) => r.scenario === name);
    const failing: Record<string, number> = {};
    for (const r of rs) for (const c of r.checks) if (!c.pass) failing[c.name] = (failing[c.name] ?? 0) + 1;
    return { name, runs: rs.length, passed: rs.filter((r) => r.pass).length, failing };
  });
  return { runs: runs.length, passed: runs.filter((r) => r.pass).length, scenarios, cross: [...crossChecks(runs), ...extra] };
}

export function formatSummary(s: Phase4Summary): string {
  const w = Math.max(...s.scenarios.map((x) => x.name.length)) + 2;
  const lines = [`${'scenario'.padEnd(w)}pass   failing checks (runs)`];
  for (const x of s.scenarios) {
    const f = Object.entries(x.failing).sort((a, b) => b[1] - a[1]).map(([k, v]) => `${k} (${v})`).join('; ');
    lines.push(`${x.name.padEnd(w)}${`${x.passed}/${x.runs}`.padEnd(7)}${f}`);
  }
  lines.push('', 'cross-run checks:');
  for (const c of s.cross) lines.push(`  ${c.pass ? 'PASS' : 'FAIL'}  ${c.name}: ${Number.isFinite(c.value) ? c.value.toFixed(2) : String(c.value)} ${c.op} ${c.limit}`);
  const cp = s.cross.filter((c) => c.pass).length;
  lines.push('', `PASS ${s.passed}/${s.runs} runs; cross-run ${cp}/${s.cross.length}`);
  return lines.join('\n');
}
