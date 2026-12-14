/**
 * Phase 3 report: tables of the falls suite, protective vs limp vs rigid vs today, per family and per fall direction.
 */
import type { Check } from '../../types.js';
import type { FallAnalysis } from './judge.js';
import { FALL, FALL_MODES, LYING } from './targets.js';

export interface Phase3Run {
  readonly scenario: string;
  readonly seed: number;
  readonly pass: boolean;
  readonly checks: readonly Check[];
  readonly analysis: FallAnalysis;
}

export interface Cell {
  runs: number; falls: number; passed: number;
  headSpeedMed: number; headSpeedP90: number; headImpulseMed: number; headImpulseP90: number; headContactPct: number;
  protectedPct: number; elbowOkPct: number; elbowRuns: number; limitMax: number; limitP90: number; restMed: number; restP90: number;
  lyingStablePct: number; residualMax: number;
}

export function parseName(name: string): { family: string; variant: string; mode: string } {
  const m = /^p3-([^-]+)-(.+)@(\w+)$/.exec(name);
  return m ? { family: m[1]!, variant: m[2]!, mode: m[3]! } : { family: name, variant: '', mode: '' };
}

/** Direction group of a push variant (degrees from which... the push direction in the character frame). */
export function directionGroup(family: string, variant: string): string {
  if (!family.startsWith('push')) return family;
  const d = Number(variant);
  if (d === 0 || d === 45 || d === 315) return 'push-forward';
  if (d === 90) return 'push-left';
  if (d === 270) return 'push-right';
  return 'push-backward';
}

function pct(n: number, d: number): number {
  return d > 0 ? (100 * n) / d : Number.NaN;
}

function quant(xs: number[], q: number): number {
  const v = xs.filter((x) => Number.isFinite(x)).sort((a, b) => a - b);
  if (!v.length) return xs.some((x) => x === Infinity) ? Infinity : Number.NaN;
  // Infinity values (never at rest) count at the top
  const inf = xs.filter((x) => x === Infinity).length;
  const all = [...v, ...new Array<number>(inf).fill(Infinity)];
  return all[Math.min(all.length - 1, Math.floor(q * (all.length - 1) + 0.5))]!;
}

export function cellOf(runs: readonly Phase3Run[]): Cell {
  const f = runs.filter((r) => r.analysis.fell);
  const A = f.map((r) => r.analysis);
  const el = A.filter((a) => Number.isFinite(a.elbowAtLoad));
  return {
    runs: runs.length, falls: f.length, passed: f.filter((r) => r.pass).length,
    headSpeedMed: quant(A.map((a) => a.headImpactSpeed), 0.5), headSpeedP90: quant(A.map((a) => a.headImpactSpeed), 0.9),
    headImpulseMed: quant(A.map((a) => a.headImpulse), 0.5), headImpulseP90: quant(A.map((a) => a.headImpulse), 0.9),
    headContactPct: pct(A.filter((a) => a.headContact).length, A.length),
    protectedPct: pct(A.filter((a) => a.protectedFirst).length, A.length),
    elbowOkPct: pct(el.filter((a) => a.elbowAtLoad >= FALL.elbowMinDeg).length, el.length), elbowRuns: el.length,
    limitMax: A.length ? Math.max(...A.map((a) => a.limitViolationDeg)) : Number.NaN, limitP90: quant(A.map((a) => a.limitViolationDeg), 0.9),
    restMed: quant(A.map((a) => a.timeToRest), 0.5), restP90: quant(A.map((a) => a.timeToRest), 0.9),
    lyingStablePct: pct(A.filter((a) => (LYING as readonly string[]).includes(a.finalPosture) && a.postureStable).length, A.length),
    residualMax: A.length ? Math.max(...A.map((a) => a.residualSpeed)) : Number.NaN,
  };
}

const n1 = (x: number): string => (Number.isNaN(x) ? '-' : x === Infinity ? 'inf' : x.toFixed(1));
const n0 = (x: number): string => (Number.isNaN(x) ? '-' : x.toFixed(0));

export function groupRuns(runs: readonly Phase3Run[], key: (r: Phase3Run) => string): Map<string, Map<string, Phase3Run[]>> {
  const out = new Map<string, Map<string, Phase3Run[]>>();
  for (const r of runs) {
    const { mode } = parseName(r.scenario);
    const k = key(r);
    if (!out.has(k)) out.set(k, new Map());
    const m = out.get(k)!;
    if (!m.has(mode)) m.set(mode, []);
    m.get(mode)!.push(r);
  }
  return out;
}

/** Console / markdown table: one row per (group, mode). */
export function formatTable(runs: readonly Phase3Run[], key: (r: Phase3Run) => string, title: string): string {
  const g = groupRuns(runs, key);
  const head = `| ${title} | mode | falls/runs | pass | head v med/p90 (m/s) | head J med/p90 (N·s) | head hit % | protected-first % | elbow ok % (n) | limit max/p90 (deg) | rest med/p90 (s) | lying+stable % |`;
  const lines = [head, `|${head.split('|').slice(1, -1).map(() => '---').join('|')}|`];
  for (const [k, m] of g) {
    for (const mode of FALL_MODES) {
      const rs = m.get(mode);
      if (!rs) continue;
      const c = cellOf(rs);
      lines.push(`| ${k} | ${mode} | ${c.falls}/${c.runs} | ${c.passed}/${c.falls} | ${n1(c.headSpeedMed)} / ${n1(c.headSpeedP90)} | ${n1(c.headImpulseMed)} / ${n1(c.headImpulseP90)} | ${n0(c.headContactPct)} | ${n0(c.protectedPct)} | ${n0(c.elbowOkPct)} (${c.elbowRuns}) | ${n1(c.limitMax)} / ${n1(c.limitP90)} | ${n1(c.restMed)} / ${n1(c.restP90)} | ${n0(c.lyingStablePct)} |`);
    }
  }
  return lines.join('\n');
}

export function familyKey(r: Phase3Run): string {
  return parseName(r.scenario).family;
}

export function directionKey(r: Phase3Run): string {
  const p = parseName(r.scenario);
  return directionGroup(p.family, p.variant);
}

/** Per check name: how many falls of each mode failed it. */
export function failureTable(runs: readonly Phase3Run[]): string {
  const counts = new Map<string, Map<string, number>>();
  for (const r of runs) {
    if (!r.analysis.fell) continue;
    const { mode } = parseName(r.scenario);
    for (const c of r.checks) {
      if (c.pass) continue;
      const name = c.name.replace(/\(.*?\)$/, '').replace(/lying \(.*\)/, 'lying').trim();
      if (!counts.has(name)) counts.set(name, new Map());
      const m = counts.get(name)!;
      m.set(mode, (m.get(mode) ?? 0) + 1);
    }
  }
  const lines = [`| failed check | ${FALL_MODES.join(' | ')} |`, `|---|${FALL_MODES.map(() => '---').join('|')}|`];
  for (const [n, m] of counts) lines.push(`| ${n} | ${FALL_MODES.map((md) => m.get(md) ?? 0).join(' | ')} |`);
  return lines.join('\n');
}
