/**
 * Phase 5 judge: per-run checks and the report tables. Honest by construction: every run starts from a real fall (no staged
 * poses), and a getUp run passes only if the body stood up, was handed over to the balancer and then held HOLD s including a
 * light push.
 */
import type { Check } from '../../types.js';
import { HOLD, LIGHT_PUSH, PHASE5_SCENARIOS, type Phase5Analysis, type Phase5Scenario } from './run.js';

export const LIMITS = {
  /** Deepest part SURFACE below the ground (m), whole run: the solver's own contact depth is allowed (physics phases). */
  penetration: 0.03,
  /** During the kinematic clip: the posed body may touch the ground but not go into it more than this (m). */
  clipPenetration: 0.01,
  /** Peak joint limit violation (deg), as the generic sanity check. */
  limitViolationDeg: 5,
  /** Blend-in: the first kinematic step may move a part this far from where it lay (m). */
  blendJump: 0.02,
  /** Peak part speed of the kinematic motion (blend and clip, m/s). */
  partSpeed: 4.5,
  /** Planted hand / foot slip per step while weight-bearing (m). */
  slip: 0.005,
  /** Hand-over: part velocity change over the switch to dynamic (m/s). */
  handoverDv: 1.5,
  /** After an interrupting shove: peak part speed in 1 s (m/s): above this the body exploded. */
  shoveSpeed: 15,
} as const;

const check = (name: string, pass: boolean, value: number, limit: number, unit: string, op: Check['op']): Check => ({ name, pass, value, limit, unit, op });

export function phase5Checks(s: Phase5Scenario, a: Phase5Analysis): Check[] {
  const out: Check[] = [];
  out.push(check('fell (the run starts from a real fall)', a.fell, a.fell ? 1 : 0, 1, '', '=='));
  const played = a.attempts > 0;
  if (s.obstacle === 'side') out.push(check('the blocked best clip was passed over (rank > 0)', a.rank > 0, a.rank, 1, '', '>='));
  if (s.kind === 'getUp' || s.obstacle === 'side') {
    out.push(check('handed over', a.handovers > 0, a.handovers, 1, '', '>='));
    out.push(check(`stood: held ${HOLD} s incl. a ${LIGHT_PUSH} N·s push`, a.stood, a.stood ? 1 : 0, 1, '', '=='));
  } else if (s.kind === 'refuse') {
    out.push(check('stayed down (never started)', !played, a.attempts, 0, '', '=='));
    out.push(check(`refusal reason ${s.reason ?? ''}`, a.refused === (s.reason ?? a.refused), a.refused === s.reason ? 1 : 0, 1, '', '=='));
  } else if (s.kind === 'blocked') {
    out.push(check('getUpBlocked reported', a.blocked > 0, a.blocked, 1, '', '>='));
    out.push(check('stayed down (never started)', !played, a.attempts, 0, '', '=='));
  } else {
    const late = s.shoveAt === 'standing';
    out.push(check(late ? 'shove after standing: to the balancer (hand-over)' : 'interrupted', late ? a.handovers > 0 : a.interrupted > 0, late ? a.handovers : a.interrupted, 1, '', '>='));
    if (!late) out.push(check('bodyFall running again after the shove', a.fallRestarted, a.fallRestarted ? 1 : 0, 1, '', '=='));
    out.push(check('no explosion after the shove (peak part speed)', a.shoveSpeed <= LIMITS.shoveSpeed, a.shoveSpeed, LIMITS.shoveSpeed, 'm/s', '<='));
  }
  out.push(check('no part through the ground (surface depth)', a.penetration <= LIMITS.penetration, a.penetration, LIMITS.penetration, 'm', '<='));
  if (played) {
    out.push(check('clip: no part into the ground', a.clipPenetration <= LIMITS.clipPenetration, a.clipPenetration, LIMITS.clipPenetration, 'm', '<='));
    out.push(check('blend-in first-step jump', a.blendJump <= LIMITS.blendJump, a.blendJump, LIMITS.blendJump, 'm', '<='));
    out.push(check('kinematic part speed', Math.max(a.blendSpeed, a.playSpeed) <= LIMITS.partSpeed, Math.max(a.blendSpeed, a.playSpeed), LIMITS.partSpeed, 'm/s', '<='));
    out.push(check('planted hand / foot slip', Math.max(a.slipHand, a.slipFoot) <= LIMITS.slip, Math.max(a.slipHand, a.slipFoot), LIMITS.slip, 'm', '<='));
  }
  if (a.handovers > 0 && s.kind !== 'interrupt') out.push(check('hand-over velocity change', a.handoverDv <= LIMITS.handoverDv, a.handoverDv, LIMITS.handoverDv, 'm/s', '<='));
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

/** One row per scenario: outcome counts, start poses / clips, times, continuity, penetration, slip, limits. */
export function scenarioTable(runs: readonly Phase5Run[]): string {
  const rows = [
    '| scenario | kind | pass | stood | interrupted | refused | blocked | alternate clip | start pose / clip | rest→start s | time to stand s (median / max) | blend jump m (max) | kin. speed m/s (max) | hand-over dv m/s (max) | penetration m (max all / clip) | slip mm (max) | limit deg (max) |',
    '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|',
  ];
  const mx = (xs: number[]): number => (xs.length ? Math.max(...xs) : Number.NaN);
  for (const s of PHASE5_SCENARIOS) {
    const rs = runs.filter((r) => r.scenario === s.name);
    if (rs.length === 0) continue;
    const poses = new Map<string, number>();
    for (const r of rs) { const k = r.analysis.startPose ? `${r.analysis.startPose}/${r.analysis.clip}` : '-'; poses.set(k, (poses.get(k) ?? 0) + 1); }
    const hist = [...poses.entries()].sort().map(([k, v]) => `${k} x${v}`).join(', ');
    const tts = rs.filter((r) => Number.isFinite(r.analysis.timeToStand)).map((r) => r.analysis.timeToStand);
    const rts = rs.filter((r) => Number.isFinite(r.analysis.restToStart)).map((r) => r.analysis.restToStart);
    const pl = rs.filter((r) => r.analysis.attempts > 0);
    rows.push(`| ${s.name} | ${s.kind} | ${rs.filter((r) => r.pass).length}/${rs.length} | ${rs.filter((r) => r.analysis.stood).length} | ${rs.filter((r) => r.analysis.interrupted > 0).length} | ${rs.filter((r) => r.analysis.refused).length} | ${rs.filter((r) => r.analysis.blocked > 0).length} | ${rs.filter((r) => r.analysis.rank > 0).length} | ${hist} | ${f(median(rts))} | ${f(median(tts))} / ${f(mx(tts))} | ${f(mx(pl.map((r) => r.analysis.blendJump)), 3)} | ${f(mx(pl.map((r) => Math.max(r.analysis.blendSpeed, r.analysis.playSpeed))))} | ${f(mx(rs.filter((r) => r.analysis.handovers > 0).map((r) => r.analysis.handoverDv)), 2)} | ${f(mx(rs.map((r) => r.analysis.penetration)), 3)} / ${f(mx(pl.map((r) => r.analysis.clipPenetration)), 3)} | ${f(1000 * mx(pl.map((r) => Math.max(r.analysis.slipHand, r.analysis.slipFoot))), 1)} | ${f(mx(rs.map((r) => r.analysis.limitViolationDeg)))} |`);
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
