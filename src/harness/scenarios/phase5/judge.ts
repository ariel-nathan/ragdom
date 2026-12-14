/**
 * Phase 5 judge: per-run checks and the report tables. Honest by construction: every run starts from a real fall (no staged
 * poses), and a getUp run passes only if the body stood up, was handed over to the balancer and then held HOLD s including a
 * light push.
 */
import type { Check } from '../../types.js';
import { HOLD, LIGHT_PUSH, PHASE5_SCENARIOS, type Phase5Analysis, type Phase5Scenario } from './run.js';

export const LIMITS = {
  /** Deepest part origin below the ground (m): an origin under the surface means the part went through it. */
  penetration: 0.0,
  /** Peak joint limit violation (deg), as the generic sanity check. */
  limitViolationDeg: 5,
  /** Peak head speed while getting up (m/s): information, an eye on violent stages. */
  peakHeadSpeed: 4,
} as const;

const check = (name: string, pass: boolean, value: number, limit: number, unit: string, op: Check['op']): Check => ({ name, pass, value, limit, unit, op });

export function phase5Checks(s: Phase5Scenario, a: Phase5Analysis): Check[] {
  const out: Check[] = [];
  out.push(check('fell (the run starts from a real fall)', a.fell, a.fell ? 1 : 0, 1, '', '=='));
  if (s.kind === 'getUp') {
    out.push(check('handed over to the balancer', a.handovers > 0, a.handovers, 1, '', '>='));
    out.push(check(`stood: balancer held ${HOLD} s incl. a ${LIGHT_PUSH} N·s push`, a.stood, a.stood ? 1 : 0, 1, '', '=='));
  } else if (s.kind === 'refuse') {
    out.push(check('stayed down (never acted)', !a.acted, a.acted ? 1 : 0, 0, '', '=='));
  } else {
    out.push(check('interrupted', a.interrupted > 0, a.interrupted, 1, '', '>='));
    out.push(check('bodyFall running again after the shove', a.fallRestarted, a.fallRestarted ? 1 : 0, 1, '', '=='));
  }
  out.push(check('no part through the ground', a.penetration <= LIMITS.penetration, a.penetration, LIMITS.penetration, 'm', '<='));
  out.push(check('joint limits', a.limitViolationDeg <= LIMITS.limitViolationDeg, a.limitViolationDeg, LIMITS.limitViolationDeg, 'deg', '<='));
  return out;
}

export interface Phase5Run {
  readonly scenario: string;
  readonly seed: number;
  readonly pass: boolean;
  readonly checks: readonly Check[];
  readonly analysis: Phase5Analysis;
}

const byName = new Map(PHASE5_SCENARIOS.map((s) => [s.name, s]));

function median(xs: number[]): number {
  if (xs.length === 0) return Number.NaN;
  const v = [...xs].sort((a, b) => a - b);
  return v[Math.floor(v.length / 2)]!;
}

const f = (x: number, d = 1): string => (Number.isFinite(x) ? x.toFixed(d) : '-');

/** One row per scenario: pass count, stood, attempts, furthest stage histogram, times, head speed, penetration, limits. */
export function scenarioTable(runs: readonly Phase5Run[]): string {
  const rows = ['| scenario | kind | pass | stood | start poses | furthest stage (prone plan) | attempts (mean) | time to stand s (median) | peak head m/s (max) | penetration m (max) | limit deg (max) |', '|---|---|---|---|---|---|---|---|---|---|---|'];
  for (const s of PHASE5_SCENARIOS) {
    const rs = runs.filter((r) => r.scenario === s.name);
    if (rs.length === 0) continue;
    const poses = new Map<string, number>(), stages = new Map<string, number>();
    for (const r of rs) {
      poses.set(r.analysis.startPose || '-', (poses.get(r.analysis.startPose || '-') ?? 0) + 1);
      const k = r.analysis.furthest < 0 ? '-' : `${r.analysis.furthest}:${r.analysis.furthestName}`;
      stages.set(k, (stages.get(k) ?? 0) + 1);
    }
    const hist = (m: Map<string, number>): string => [...m.entries()].sort().map(([k, v]) => `${k} x${v}`).join(', ');
    rows.push(`| ${s.name} | ${s.kind} | ${rs.filter((r) => r.pass).length}/${rs.length} | ${rs.filter((r) => r.analysis.stood).length} | ${hist(poses)} | ${hist(stages)} | ${f(rs.reduce((a, r) => a + r.analysis.attempts, 0) / rs.length)} | ${f(median(rs.filter((r) => Number.isFinite(r.analysis.timeToStand)).map((r) => r.analysis.timeToStand)))} | ${f(Math.max(...rs.map((r) => r.analysis.peakHeadSpeed)))} | ${f(Math.max(...rs.map((r) => r.analysis.penetration)), 3)} | ${f(Math.max(...rs.map((r) => r.analysis.limitViolationDeg)))} |`);
  }
  return rows.join('\n');
}

/** Failed-check counts over all runs. */
export function failureTable(runs: readonly Phase5Run[]): string {
  const m = new Map<string, number>();
  for (const r of runs) for (const c of r.checks) if (!c.pass) m.set(c.name, (m.get(c.name) ?? 0) + 1);
  return ['| check | failed runs |', '|---|---|', ...[...m.entries()].sort((a, b) => b[1] - a[1]).map(([k, v]) => `| ${k} | ${v} |`)].join('\n');
}

export function scenarioOf(name: string): Phase5Scenario | undefined {
  return byName.get(name);
}
