/**
 * Phase 2 report: aggregates a suite summary (see `SummaryJson`, runs with `meta` + `analysis`)
 * into the recovery envelope, per-target tables, step statistics, assist budget, worst cases and
 * a diff against a previous summary, and renders it as ONE self-contained HTML file (no external
 * assets). Pure functions: no file or process access.
 *
 * Colour: Okabe-Ito palette (colour-blind safe). Meaning is never carried by colour alone: every
 * cell has a text label, and pass/fail always shows PASS/FAIL or a check/cross mark.
 */
import type { SummaryJson } from '../../report.js';
import { BEHAVIOUR_COST_MS, DIRECTIONS, PUSH_BANDS, STEP_MS, STRENGTH } from './targets.js';

// ---- input shapes (analysis after a JSON round trip: NaN became null) ------------------------

type N = number | null | undefined;
const num = (x: N): number => (typeof x === 'number' ? x : Number.NaN);

interface AnalysisJson {
  outcome: 'recovered' | 'fell-clean' | 'fell-unclean' | 'unsettled';
  summary: string;
  recoveryTime: N;
  stepsEvents: number;
  stepsContacts: number;
  stepsQuality?: number;
  shuffles?: number;
  steps: { foot: string; swing: N; length: N; kind?: string; airTime?: N; peakClearance?: N; meetsQuality?: boolean }[];
  landingErrors: N[];
  retargets?: { events: number; valid: number; tooLate: number; second: number; noOpenStep: number; revision: N[] };
  phantomSteps: number;
  unreportedSteps: number;
  assistNet?: boolean;
  assistInternal?: { forcePeakFraction: N; forceMeanFraction: N; torquePeak: N; torqueMean: N };
  motion: { airTimeMin?: N; clearanceMin?: N; supportSlideP95: N; supportSlideOriginP95?: N; dragP95?: N; dragOriginP95?: N; legGapMin: N; feetOverlap?: N; feetOverlapFall?: N; pelvisVertAccPeak: N; trunkTiltPeakDeg: N; timeToStill: N; stepLengthMin: N; stepLengthMax: N; swingMin: N; swingMax: N };
  assist: { forcePeakFraction: N; forceMeanFraction: N; torquePeak: N; torqueMean: N };
  behavioursMsMean: N;
  stepMsMean?: N;
  spawnSettling?: { settledAt: number; steps: number; shuffles: number };
  duringFall?: { stepEvents: number; footDownEvents: number; liftOffs: number };
}

type RunJson = SummaryJson['runs'][number];
interface Run {
  readonly key: string;
  readonly raw: RunJson;
  readonly a: AnalysisJson | undefined;
  readonly meta: Readonly<Record<string, number | string | boolean>>;
  readonly family: string;
}

// ---- report data ---------------------------------------------------------------------------------

export type CellClass = 'no-step' | 'steps' | 'fell-clean' | 'failed';

export interface EnvelopeCell {
  readonly dir: number;
  readonly impulse: number;
  readonly cls: CellClass;
  /** Largest step count over seeds (for `steps`). */
  readonly steps: number;
  /** Largest number of shuffles (foot moved > 3 cm without counting as a step) over seeds. */
  readonly shuffles: number;
  readonly runs: number;
  readonly passed: number;
}

export interface TargetRow {
  readonly family: string;
  readonly check: string;
  readonly runs: number;
  readonly passed: number;
  readonly worst: number;
  readonly limit: number;
  readonly unit: string;
  readonly op: string;
}

export interface Histogram {
  readonly title: string;
  readonly unit: string;
  readonly edges: readonly number[];
  readonly counts: readonly number[];
  readonly n: number;
}

export interface WorstCase {
  readonly key: string;
  readonly scenario: string;
  readonly seed: number;
  readonly summary: string;
  readonly failing: readonly string[];
  readonly recordingFile?: string;
}

export interface Diff {
  readonly previousGeneratedAt: string;
  readonly regressions: readonly { key: string; was: string; now: string }[];
  readonly fixes: readonly { key: string; was: string; now: string }[];
  readonly changedOutcome: readonly { key: string; was: string; now: string }[];
  readonly added: number;
  readonly removed: number;
  readonly familyDelta: readonly { family: string; before: string; after: string; regression: boolean }[];
}

export interface Phase2Report {
  readonly generatedAt: string;
  readonly balance?: string;
  readonly tune?: Readonly<Record<string, number | boolean | string>>;
  readonly suiteWallSeconds?: number;
  readonly jobs?: number;
  readonly totals: { runs: number; passed: number; scenarios: number };
  readonly families: readonly { family: string; runs: number; passed: number }[];
  readonly envelope: readonly EnvelopeCell[];
  readonly targets: readonly TargetRow[];
  readonly histograms: readonly Histogram[];
  readonly assist: readonly { family: string; runs: number; net: boolean; meanForce: number; p95PeakForce: number; maxPeakForce: number; meanTorque: number; peakTorque: number; internalMeanForce: number; internalMaxPeakForce: number; internalPeakTorque: number }[];
  /** Step quality over all stepping runs: counted steps (air >= 0.1 s, clearance >= 2 cm), those meeting the target (>= 0.25 s, >= 4 cm), shuffles. */
  readonly stepQuality: { counted: number; meetsTarget: number; shuffles: number; runsWithShuffles: number; runsWithSteps: number };
  readonly motion: readonly { metric: string; unit: string; n: number; min: number; median: number; p95: number; max: number }[];
  readonly cost: { behavioursMsMean: number; behavioursMsMax: number; overWarn: number; overFail: number; warn: number; fail: number; stepMsMean: number; stepMsMedian: number; stepMsP95: number; stepOverBudget: number; behavioursMsMedian: number; behavioursMsP95: number };
  /** Step / footDown events and lift-offs after the fall began (excluded from the phantom / unreported / landing checks). */
  /** Foot activity during the spawn landing / settling (not counted as steps or shuffles). */
  readonly spawnSettling: { runs: number; steps: number; shuffles: number; settledMedian: number };
  readonly duringFall: { runs: number; stepEvents: number; footDownEvents: number; liftOffs: number };
  readonly random: readonly { bin: string; runs: number; recovered: number; fellClean: number; failed: number }[];
  readonly strength: readonly { direction: number; strength: number; largestRecovered: number; recoveredImpulses: readonly number[]; recovered: number; runs: number }[];
  readonly worst: readonly WorstCase[];
  readonly diff?: Diff;
}

// ---- helpers -------------------------------------------------------------------------------------------

function percentile(values: readonly number[], p: number): number {
  const v = values.filter((x) => Number.isFinite(x)).sort((a, b) => a - b);
  if (v.length === 0) return Number.NaN;
  return v[Math.min(v.length - 1, Math.max(0, Math.ceil((p / 100) * v.length) - 1))]!;
}
const meanOf = (v: readonly number[]): number => {
  const f = v.filter((x) => Number.isFinite(x));
  return f.length ? f.reduce((a, b) => a + b, 0) / f.length : Number.NaN;
};
const maxOfArr = (v: readonly number[]): number => {
  const f = v.filter((x) => Number.isFinite(x));
  return f.length ? Math.max(...f) : Number.NaN;
};

const FAMILY_ORDER = ['quiet standing', 'push', 'hit', 'shove', 'double push', 'terrain quiet', 'terrain push', 'ledge', 'strength', 'random'];

function familyOf(m: Readonly<Record<string, number | string | boolean>>): string {
  const kind = String(m.p2kind ?? '');
  switch (kind) {
    case 'quiet':
      return 'quiet standing';
    case 'push':
      return `push ${m.J} N·s`;
    case 'hit':
      return `hit ${m.J} N·s`;
    case 'shove':
      return 'shove';
    case 'double':
      return 'double push';
    case 'terrain-quiet':
      return `terrain quiet (${m.terrain}${m.facing ? ' ' + String(m.facing) : ''})`;
    case 'terrain-push':
      return `terrain push (${m.terrain}${m.facing ? ' ' + String(m.facing) : ''})`;
    case 'ledge':
      return 'ledge';
    case 'drop':
      return `drop onto uneven footing (${m.terrain})`;
    case 'strength':
      return `strength ${m.strength}`;
    case 'random':
      return 'random';
    default:
      return kind || 'other';
  }
}

function familyRank(f: string): number {
  const i = FAMILY_ORDER.findIndex((p) => f.startsWith(p));
  const base = i < 0 ? FAMILY_ORDER.length : i;
  return base * 1000 + (Number.parseInt(f.replace(/\D+/g, ' ').trim().split(' ')[0] ?? '0', 10) || 0);
}

/** Strip the dynamic description of the outcome check so it can be grouped and diffed. */
export function stableCheckName(name: string): string {
  return name.replace(/^outcome \[.*\] \(need (.*)\)$/, 'outcome (need $1)');
}

function classOf(a: AnalysisJson | undefined): { cls: CellClass; steps: number; shuffles: number } {
  if (!a) return { cls: 'failed', steps: 0, shuffles: 0 };
  const sh = a.shuffles ?? 0;
  if (a.outcome === 'recovered') {
    const steps = a.stepsContacts;
    return steps === 0 && sh === 0 ? { cls: 'no-step', steps: 0, shuffles: 0 } : { cls: 'steps', steps, shuffles: sh };
  }
  if (a.outcome === 'fell-clean') return { cls: 'fell-clean', steps: a.stepsEvents, shuffles: sh };
  return { cls: 'failed', steps: a.stepsEvents, shuffles: sh };
}

const SEVERITY: Record<CellClass, number> = { 'no-step': 0, steps: 1, 'fell-clean': 2, failed: 3 };

// ---- aggregation -------------------------------------------------------------------------------------------

export function aggregate(summary: SummaryJson, previous?: SummaryJson): Phase2Report {
  const runs: Run[] = summary.runs.map((raw) => {
    const meta = raw.meta ?? {};
    return { key: `${raw.scenario}#${raw.seed}`, raw, a: raw.analysis as AnalysisJson | undefined, meta, family: familyOf(meta) };
  });

  // families
  const famMap = new Map<string, Run[]>();
  for (const r of runs) {
    const list = famMap.get(r.family) ?? [];
    list.push(r);
    famMap.set(r.family, list);
  }
  const sortedFamilies = [...famMap.entries()].sort((a, b) => familyRank(a[0]) - familyRank(b[0]));
  const families = sortedFamilies.map(([family, rs]) => ({ family, runs: rs.length, passed: rs.filter((r) => r.raw.pass).length }));

  // envelope: chest pushes
  const envelope: EnvelopeCell[] = [];
  const impulses = PUSH_BANDS.flatMap((b) => b.impulses);
  for (const dir of DIRECTIONS) {
    for (const J of impulses) {
      const rs = runs.filter((r) => r.meta.p2kind === 'push' && r.meta.dir === dir && r.meta.J === J);
      if (rs.length === 0) continue;
      let cls: CellClass = 'no-step';
      let steps = 0;
      let shuffles = 0;
      for (const r of rs) {
        const c = classOf(r.a);
        if (SEVERITY[c.cls] > SEVERITY[cls]) cls = c.cls;
        if (c.cls === 'steps') {
          steps = Math.max(steps, c.steps);
          shuffles = Math.max(shuffles, c.shuffles);
        }
      }
      envelope.push({ dir, impulse: J, cls, steps, shuffles, runs: rs.length, passed: rs.filter((r) => r.raw.pass).length });
    }
  }

  // targets table: per family x check
  const targets: TargetRow[] = [];
  for (const [family, rs] of sortedFamilies) {
    const byCheck = new Map<string, { pass: number; n: number; worst: number; limit: number; unit: string; op: string }>();
    for (const r of rs) {
      for (const c of r.raw.checks) {
        const name = stableCheckName(c.name);
        const value = typeof c.value === 'number' ? c.value : Number.NaN;
        const limit = typeof c.limit === 'number' ? c.limit : Number.NaN;
        const e = byCheck.get(name) ?? { pass: 0, n: 0, worst: Number.NaN, limit, unit: c.unit, op: c.op };
        const first = e.n === 0;
        e.n++;
        if (c.pass) e.pass++;
        const lowerIsBad = c.op === '>=' || c.op === '>';
        if (first) e.worst = value;
        else if (!Number.isFinite(value) && !Number.isFinite(e.worst)) e.worst = value;
        else if (!Number.isFinite(value)) e.worst = value;
        else if (Number.isFinite(e.worst) && (lowerIsBad ? value < e.worst : value > e.worst)) e.worst = value;
        byCheck.set(name, e);
      }
    }
    for (const [check, e] of byCheck) targets.push({ family, check, runs: e.n, passed: e.pass, worst: e.worst, limit: e.limit, unit: e.unit, op: e.op });
  }

  // histograms
  const withA = runs.filter((r) => r.a);
  const real = (a: AnalysisJson): AnalysisJson['steps'] => a.steps.filter((s) => (s.kind ?? 'step') === 'step');
  const lengths = withA.flatMap((r) => real(r.a!).map((s) => num(s.length)).filter(Number.isFinite));
  const swings = withA.flatMap((r) => real(r.a!).map((s) => num(s.swing)).filter(Number.isFinite));
  const clearances = withA.flatMap((r) => real(r.a!).map((s) => num(s.peakClearance)).filter(Number.isFinite));
  const counts = withA.filter((r) => r.a!.outcome === 'recovered').map((r) => r.a!.stepsContacts);
  const recov = withA.map((r) => num(r.a!.recoveryTime)).filter(Number.isFinite);
  const landing = withA.flatMap((r) => r.a!.landingErrors.map(num).filter(Number.isFinite));
  const hist = (title: string, unit: string, values: number[], lo: number, hi: number, bins: number): Histogram => {
    const edges = Array.from({ length: bins + 1 }, (_v, i) => lo + ((hi - lo) * i) / bins);
    const c = new Array<number>(bins).fill(0);
    for (const v of values) c[Math.min(bins - 1, Math.max(0, Math.floor(((v - lo) / (hi - lo)) * bins)))]!++;
    return { title, unit, edges, counts: c, n: values.length };
  };
  const histograms = [
    hist('Step length (from foot contacts)', 'm', lengths, 0, 1.2, 12),
    hist('Air time per counted step (raw foot contact)', 's', swings, 0, 0.9, 9),
    hist('Peak sole clearance per counted step', 'm', clearances, 0, 0.16, 16),
    hist('Steps per recovered run (counted)', 'steps', counts, 0, 8, 8),
    hist('Recovery time after the last push', 's', recov, 0, 6, 12),
    hist('Landing error vs step target', 'm', landing, 0, 0.3, 12),
  ];

  // assist per family
  const assist = families.map(({ family }) => {
    const rs = famMap.get(family)!.filter((r) => r.a);
    return {
      family,
      runs: rs.length,
      net: rs.length > 0 && rs.every((r) => r.a!.assistNet),
      meanForce: meanOf(rs.map((r) => num(r.a!.assist.forceMeanFraction))),
      p95PeakForce: percentile(rs.map((r) => num(r.a!.assist.forcePeakFraction)), 95),
      maxPeakForce: maxOfArr(rs.map((r) => num(r.a!.assist.forcePeakFraction))),
      meanTorque: meanOf(rs.map((r) => num(r.a!.assist.torqueMean))),
      peakTorque: maxOfArr(rs.map((r) => num(r.a!.assist.torquePeak))),
      internalMeanForce: meanOf(rs.map((r) => num(r.a!.assistInternal?.forceMeanFraction))),
      internalMaxPeakForce: maxOfArr(rs.map((r) => num(r.a!.assistInternal?.forcePeakFraction))),
      internalPeakTorque: maxOfArr(rs.map((r) => num(r.a!.assistInternal?.torquePeak))),
    };
  });

  // motion-quality stats over stepping runs
  const stepping = withA.filter((r) => r.a!.stepsEvents + r.a!.stepsContacts + (r.a!.shuffles ?? 0) > 0 && r.a!.outcome !== 'fell-unclean');
  const stat = (metric: string, unit: string, f: (a: AnalysisJson) => N): Phase2Report['motion'][number] => {
    const v = stepping.map((r) => num(f(r.a!))).filter(Number.isFinite);
    return { metric, unit, n: v.length, min: v.length ? Math.min(...v) : Number.NaN, median: percentile(v, 50), p95: percentile(v, 95), max: v.length ? Math.max(...v) : Number.NaN };
  };
  const motion = [
    stat('loaded-support slide per stance, at the sole (p95)', 'm', (a) => a.motion.supportSlideP95),
    stat('loaded-support slide per stance, at the foot origin (old, p95)', 'm', (a) => a.motion.supportSlideOriginP95 ?? null),
    stat('foot drag while lightly loaded, at the sole contact (p95 per step)', 'm', (a) => a.motion.dragP95 ?? null),
    stat('foot drag while lightly loaded, at the foot origin (old, p95 per step)', 'm', (a) => a.motion.dragOriginP95 ?? null),
    stat('shortest step length', 'm', (a) => a.motion.stepLengthMin),
    stat('longest step length', 'm', (a) => a.motion.stepLengthMax),
    stat('shortest swing (air time)', 's', (a) => a.motion.swingMin),
    stat('smallest peak clearance', 'm', (a) => a.motion.clearanceMin),
    stat('longest swing', 's', (a) => a.motion.swingMax),
    stat('leg-leg min surface gap', 'm', (a) => a.motion.legGapMin),
    stat('feet overlap before balanceLost (plan view, the check)', 'm', (a) => a.motion.feetOverlap ?? null),
    stat('feet overlap from balanceLost on (information)', 'm', (a) => a.motion.feetOverlapFall ?? null),
    stat('pelvis vertical acceleration peak', 'm/s²', (a) => a.motion.pelvisVertAccPeak),
    stat('trunk tilt peak', 'deg', (a) => a.motion.trunkTiltPeakDeg),
    stat('time to still after the last push', 's', (a) => a.motion.timeToStill),
    stat('shuffles per run (foot moved > 3 cm, not a step)', 'moves', (a) => a.shuffles ?? 0),
    stat('step events without foot motion', 'steps', (a) => a.phantomSteps),
    stat('foot lift-offs without step event', 'steps', (a) => a.unreportedSteps),
  ];
  // stepRetarget: only listed when some run emitted any (per run: events, and the distance between the first and the final target of its revised steps).
  if (stepping.some((r) => (r.a!.retargets?.events ?? 0) > 0)) {
    const rev = (pick: (v: number[]) => number) => (a: AnalysisJson): N => { const v = (a.retargets?.revision ?? []).map(num).filter(Number.isFinite); return v.length ? pick(v) : null; };
    motion.push(
      stat('stepRetarget events per run', 'events', (a) => a.retargets?.events ?? 0),
      stat('invalid stepRetarget events per run (too late, second, no open step)', 'events', (a) => (a.retargets ? a.retargets.tooLate + a.retargets.second + a.retargets.noOpenStep : 0)),
      stat('target revision, max per run (first to final target; runs with a revision)', 'm', rev((v) => Math.max(...v))),
      stat('target revision, median per run (runs with a revision)', 'm', rev((v) => percentile(v, 50))),
    );
  }

  // step quality
  const sq = { counted: 0, meetsTarget: 0, shuffles: 0, runsWithShuffles: 0, runsWithSteps: 0 };
  for (const r of withA) {
    sq.counted += r.a!.stepsContacts;
    sq.meetsTarget += r.a!.stepsQuality ?? 0;
    sq.shuffles += r.a!.shuffles ?? 0;
    if ((r.a!.shuffles ?? 0) > 0) sq.runsWithShuffles++;
    if (r.a!.stepsContacts > 0) sq.runsWithSteps++;
  }

  // cost
  const bms = withA.map((r) => num(r.a!.behavioursMsMean)).filter(Number.isFinite);
  const stepMs = withA.map((r) => num(r.a!.stepMsMean ?? null)).filter(Number.isFinite);
  const cost = {
    behavioursMsMean: meanOf(bms),
    behavioursMsMax: maxOfArr(bms),
    overWarn: bms.filter((v) => v > 0.05).length,
    overFail: bms.filter((v) => v > 0.15).length,
    warn: 0.05,
    fail: 0.15,
    stepMsMean: meanOf(stepMs),
    stepMsMedian: percentile(stepMs, 50),
    stepMsP95: percentile(stepMs, 95),
    stepOverBudget: stepMs.filter((v) => v > STEP_MS).length,
    behavioursMsMedian: percentile(bms, 50),
    behavioursMsP95: percentile(bms, 95),
  };
  const fallRuns = withA.filter((r) => !!r.a!.duringFall && r.a!.duringFall!.stepEvents + r.a!.duringFall!.footDownEvents + r.a!.duringFall!.liftOffs > 0);
  const spawnRuns = withA.filter((r) => !!r.a!.spawnSettling && r.a!.spawnSettling.steps + r.a!.spawnSettling.shuffles > 0);
  const spawnSettling = {
    runs: spawnRuns.length,
    steps: spawnRuns.reduce((s, r) => s + r.a!.spawnSettling!.steps, 0),
    shuffles: spawnRuns.reduce((s, r) => s + r.a!.spawnSettling!.shuffles, 0),
    settledMedian: percentile(withA.map((r) => r.a!.spawnSettling?.settledAt ?? Number.NaN).filter(Number.isFinite), 50),
  };
  const duringFall = {
    runs: fallRuns.length,
    stepEvents: fallRuns.reduce((s, r) => s + r.a!.duringFall!.stepEvents, 0),
    footDownEvents: fallRuns.reduce((s, r) => s + r.a!.duringFall!.footDownEvents, 0),
    liftOffs: fallRuns.reduce((s, r) => s + r.a!.duringFall!.liftOffs, 0),
  };

  // random pushes by impulse bin (largest impulse of the run)
  const bins = [10, 30, 50, 70, 90];
  const random = bins.slice(0, -1).map((lo, i) => {
    const hi = bins[i + 1]!;
    const last = i === bins.length - 2;
    const rs = runs.filter((r) => r.meta.p2kind === 'random' && typeof r.meta.J === 'number' && r.meta.J >= lo && (last ? r.meta.J <= hi : r.meta.J < hi));
    const cls = rs.map((r) => classOf(r.a).cls);
    return {
      bin: `${lo}-${last ? hi : hi - 1} N·s`,
      runs: rs.length,
      recovered: cls.filter((c) => c === 'no-step' || c === 'steps').length,
      fellClean: cls.filter((c) => c === 'fell-clean').length,
      failed: cls.filter((c) => c === 'failed').length,
    };
  });

  // strength envelope: largest J recovered, strength 1 (push family) vs reduced
  const strength: Phase2Report['strength'][number][] = [];
  const reduced = new Set(runs.filter((r) => r.meta.p2kind === 'strength').map((r) => Number(r.meta.strength)));
  if (reduced.size > 0) {
    for (const dir of STRENGTH.directions) {
      for (const s of [1, ...[...reduced].sort((a, b) => b - a)]) {
        const rs = runs.filter(
          (r) => (s === 1 ? r.meta.p2kind === 'push' : r.meta.p2kind === 'strength' && Number(r.meta.strength) === s) && r.meta.dir === dir && (STRENGTH.impulses as readonly number[]).includes(Number(r.meta.J)),
        );
        const rec = [...new Set(rs.filter((r) => r.a?.outcome === 'recovered').map((r) => Number(r.meta.J)))].sort((a, b) => a - b);
        strength.push({ direction: dir, strength: s, largestRecovered: rec.length ? rec[rec.length - 1]! : 0, recoveredImpulses: rec, recovered: rs.filter((r) => r.a?.outcome === 'recovered').length, runs: rs.length });
      }
    }
  }

  // worst cases: unclean outcomes first, then by failing-check count
  const worstScore = (r: Run): number => {
    const failing = r.raw.checks.filter((c) => !c.pass).length;
    const o = r.a?.outcome;
    return (o === 'fell-unclean' ? 1000 : o === 'unsettled' ? 900 : 0) + failing * 10;
  };
  const worst: WorstCase[] = runs
    .filter((r) => !r.raw.pass)
    .sort((x, y) => worstScore(y) - worstScore(x) || x.key.localeCompare(y.key))
    .slice(0, 25)
    .map((r) => ({
      key: r.key,
      scenario: r.raw.scenario,
      seed: r.raw.seed,
      summary: r.a?.summary ?? '(no analysis)',
      failing: r.raw.checks.filter((c) => !c.pass).map((c) => stableCheckName(c.name)),
      ...(r.raw.recordingFile ? { recordingFile: r.raw.recordingFile } : {}),
    }));

  return {
    generatedAt: summary.generatedAt,
    ...(summary.balance !== undefined ? { balance: summary.balance } : {}),
    ...(summary.tune && Object.keys(summary.tune).length ? { tune: summary.tune } : {}),
    ...(summary.suiteWallSeconds !== undefined ? { suiteWallSeconds: summary.suiteWallSeconds } : {}),
    ...(summary.jobs !== undefined ? { jobs: summary.jobs } : {}),
    totals: { runs: runs.length, passed: runs.filter((r) => r.raw.pass).length, scenarios: new Set(runs.map((r) => r.raw.scenario)).size },
    families,
    envelope,
    targets,
    histograms,
    assist,
    motion,
    cost,
    spawnSettling,
    duringFall,
    stepQuality: sq,
    random,
    strength,
    worst,
    ...(previous ? { diff: diffSummaries(summary, previous, families) } : {}),
  };
}

/** The (scenario, seed) pairs of the worst cases, worst first (the report script re-runs these to save recordings). */
export function worstKeys(report: Phase2Report): { scenario: string; seed: number }[] {
  return report.worst.map((w) => ({ scenario: w.scenario, seed: w.seed }));
}

function describeRun(r: RunJson): string {
  const a = r.analysis as AnalysisJson | undefined;
  return `${r.pass ? 'PASS' : 'FAIL'}${a ? ` (${a.summary})` : ''}`;
}

function diffSummaries(now: SummaryJson, was: SummaryJson, families: Phase2Report['families']): Diff {
  const key = (r: RunJson): string => `${r.scenario}#${r.seed}`;
  const before = new Map(was.runs.map((r) => [key(r), r]));
  const after = new Map(now.runs.map((r) => [key(r), r]));
  const regressions: Diff['regressions'][number][] = [];
  const fixes: Diff['fixes'][number][] = [];
  const changed: Diff['changedOutcome'][number][] = [];
  for (const [k, r] of after) {
    const b = before.get(k);
    if (!b) continue;
    if (b.pass && !r.pass) regressions.push({ key: k, was: describeRun(b), now: describeRun(r) });
    else if (!b.pass && r.pass) fixes.push({ key: k, was: describeRun(b), now: describeRun(r) });
    else {
      const ca = classOf(b.analysis as AnalysisJson | undefined);
      const cb = classOf(r.analysis as AnalysisJson | undefined);
      if (ca.cls !== cb.cls || ca.steps !== cb.steps) changed.push({ key: k, was: describeRun(b), now: describeRun(r) });
    }
  }
  const famOf = (r: RunJson): string => familyOf(r.meta ?? {});
  const count = (s: SummaryJson): Map<string, [number, number]> => {
    const m = new Map<string, [number, number]>();
    for (const r of s.runs) {
      const e = m.get(famOf(r)) ?? [0, 0];
      e[0]++;
      if (r.pass) e[1]++;
      m.set(famOf(r), e);
    }
    return m;
  };
  const cb = count(was);
  const ca = count(now);
  const familyDelta = families.map(({ family }) => {
    const b = cb.get(family);
    const a = ca.get(family)!;
    return { family, before: b ? `${b[1]}/${b[0]}` : 'new', after: `${a[1]}/${a[0]}`, regression: b ? a[1] / a[0] < b[1] / b[0] : false };
  });
  return {
    previousGeneratedAt: was.generatedAt,
    regressions,
    fixes,
    changedOutcome: changed,
    added: [...after.keys()].filter((k) => !before.has(k)).length,
    removed: [...before.keys()].filter((k) => !after.has(k)).length,
    familyDelta,
  };
}

// ---- HTML -----------------------------------------------------------------------------------------------

const esc = (s: string | number): string => String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[c]!);
const fmt = (x: number, digits = 3): string => (Number.isFinite(x) ? String(Number(x.toPrecision(digits))) : Number.isNaN(x) ? 'n/a' : x > 0 ? 'inf' : '-inf');

// Okabe-Ito
const COLOR: Record<CellClass, string> = { 'no-step': '#56B4E9', steps: '#009E73', 'fell-clean': '#F0E442', failed: '#D55E00' };
const LABEL: Record<CellClass, string> = { 'no-step': 'recovered, no step', steps: 'recovered with n steps', 'fell-clean': 'fell cleanly', failed: 'FAILED (fell uncleanly / never settled)' };
const LEGEND_KEY: Record<CellClass, string> = { 'no-step': '0 = ', steps: 'n = ', 'fell-clean': 'F = ', failed: 'X = ' };

export function polarChart(cells: readonly EnvelopeCell[]): string {
  if (cells.length === 0) return '<p>No push runs.</p>';
  const impulses = [...new Set(cells.map((c) => c.impulse))].sort((a, b) => a - b);
  const R0 = 38;
  const R1 = 255;
  const cx = 330;
  const cy = 300;
  const ring = (R1 - R0) / impulses.length;
  const xy = (r: number, deg: number): [number, number] => {
    const a = (-deg * Math.PI) / 180; // 90 deg (toward the character's left) is drawn on the left
    return [cx + r * Math.sin(a), cy - r * Math.cos(a)];
  };
  const pt = (r: number, deg: number): string => xy(r, deg).map((v) => v.toFixed(1)).join(',');
  const parts: string[] = [];
  for (const c of cells) {
    const i = impulses.indexOf(c.impulse);
    const r0 = R0 + ring * i;
    const r1 = r0 + ring - 1.5;
    const a0 = c.dir - 22;
    const a1 = c.dir + 22;
    const d = `M${pt(r0, a0)} L${pt(r1, a0)} A${r1},${r1} 0 0 0 ${pt(r1, a1)} L${pt(r0, a1)} A${r0},${r0} 0 0 1 ${pt(r0, a0)} Z`;
    const [tx, ty] = xy((r0 + r1) / 2, c.dir);
    const glyph = c.cls === 'no-step' ? '0' : c.cls === 'steps' ? `${c.steps}${c.shuffles ? `+${c.shuffles}s` : ''}` : c.cls === 'fell-clean' ? 'F' : 'X';
    const ok = c.passed === c.runs;
    const title = `${c.dir} deg, ${c.impulse} N·s: ${LABEL[c.cls]}${c.cls === 'steps' ? ` (${c.steps} counted${c.shuffles ? `, ${c.shuffles} shuffle(s)` : ''})` : ''}; targets met by ${c.passed}/${c.runs} runs`;
    parts.push(
      `<g><title>${esc(title)}</title><path d="${d}" fill="${COLOR[c.cls]}" stroke="#222" stroke-width="${ok ? 0.6 : 2.2}"${ok ? '' : ' stroke-dasharray="4 2"'}/>` +
        `<text x="${tx.toFixed(1)}" y="${(ty - 1).toFixed(1)}" text-anchor="middle" font-size="${glyph.length > 2 ? 10 : 12}" font-weight="700" fill="#111">${glyph}</text>` +
        `<text x="${tx.toFixed(1)}" y="${(ty + 11).toFixed(1)}" text-anchor="middle" font-size="10" fill="#111">${ok ? '✓' : '✗'}</text></g>`,
    );
  }
  // impulse scale: labels on the boundary between the 315 and 0 degree sectors, with a white halo so they stay legible
  const halo = 'paint-order="stroke" stroke="#fff" stroke-width="3" stroke-linejoin="round"';
  const ringLabels = impulses
    .map((j, i) => {
      const [x, y] = xy(R0 + ring * i + ring / 2, -22.5);
      return `<text x="${x.toFixed(1)}" y="${(y + 3).toFixed(1)}" text-anchor="middle" font-size="9" font-weight="700" fill="#333" ${halo}>${j}</text>`;
    })
    .join('');
  const spokeName: Record<number, string> = { 0: '0° forward', 90: '90° left', 180: '180° back', 270: '270° right' };
  const spokes = DIRECTIONS.map((deg) => {
    const [x, y] = xy(R1 + 16, deg);
    const anchor = deg === 90 || deg === 135 || deg === 45 ? 'end' : deg === 270 || deg === 225 || deg === 315 ? 'start' : 'middle';
    return `<text x="${x.toFixed(1)}" y="${(y + 4).toFixed(1)}" text-anchor="${anchor}" font-size="11" fill="#222">${spokeName[deg] ?? `${deg}°`}</text>`;
  }).join('');
  const LX = 700;
  const legend = (Object.keys(COLOR) as CellClass[])
    .map((k, i) => `<g transform="translate(${LX},${70 + i * 24})"><rect width="16" height="14" fill="${COLOR[k]}" stroke="#222"/><text x="22" y="12" font-size="11">${esc(LEGEND_KEY[k] + LABEL[k])}</text></g>`)
    .join('');
  return (
    `<svg viewBox="0 0 1000 620" role="img" aria-label="Recovery envelope by push direction and impulse" style="max-width:1000px;width:100%">` +
    parts.join('') +
    ringLabels +
    spokes +
    `<text x="${LX}" y="48" font-size="12" font-weight="700">Outcome (worst of the seeds)</text>${legend}` +
    `<g transform="translate(${LX},190)"><text font-size="11">+ms: m shuffles (foot moved &gt; 3 cm, not a step)</text><text y="20" font-size="11">✓ all runs of the cell meet the targets</text><text y="36" font-size="11">✗ dashed outline: a run misses a target</text><text y="62" font-size="11" fill="#444">Rings: push impulse in N·s (bold numbers on</text><text y="76" font-size="11" fill="#444">the 337° edge), innermost = weakest.</text><text y="98" font-size="11" fill="#444">Angle: push direction in the character's</text><text y="112" font-size="11" fill="#444">frame, 0° = pushed forward.</text></g>` +
    `</svg>`
  );
}

function gridTable(cells: readonly EnvelopeCell[]): string {
  if (cells.length === 0) return '';
  const impulses = [...new Set(cells.map((c) => c.impulse))].sort((a, b) => a - b);
  const head = `<tr><th>dir \\ N·s</th>${impulses.map((j) => `<th>${j}</th>`).join('')}</tr>`;
  const rows = DIRECTIONS.map((d) => {
    const tds = impulses.map((j) => {
      const c = cells.find((x) => x.dir === d && x.impulse === j);
      if (!c) return '<td>-</td>';
      const txt = c.cls === 'no-step' ? 'no step' : c.cls === 'steps' ? `${c.steps} step${c.steps === 1 ? '' : 's'}${c.shuffles ? ` + ${c.shuffles} shuffle${c.shuffles === 1 ? '' : 's'}` : ''}` : c.cls === 'fell-clean' ? 'fell clean' : 'FAILED';
      return `<td style="background:${COLOR[c.cls]}">${txt} ${c.passed === c.runs ? '✓' : '✗'}</td>`;
    });
    return `<tr><th>${d}°</th>${tds.join('')}</tr>`;
  });
  return `<table class="grid">${head}${rows.join('')}</table>`;
}

function barChart(h: Histogram): string {
  const W = 360;
  const H = 150;
  const max = Math.max(1, ...h.counts);
  const bw = (W - 40) / h.counts.length;
  const bars = h.counts
    .map((c, i) => {
      const bh = (c / max) * (H - 40);
      return `<g><title>${esc(`${fmt(h.edges[i]!)}-${fmt(h.edges[i + 1]!)} ${h.unit}: ${c}`)}</title><rect x="${(30 + i * bw).toFixed(1)}" y="${(H - 22 - bh).toFixed(1)}" width="${(bw - 2).toFixed(1)}" height="${bh.toFixed(1)}" fill="#0072B2"/><text x="${(30 + i * bw + bw / 2 - 1).toFixed(1)}" y="${(H - 25 - bh).toFixed(1)}" font-size="9" text-anchor="middle">${c || ''}</text></g>`;
    })
    .join('');
  const ticks = [0, Math.floor(h.counts.length / 2), h.counts.length].map((i) => `<text x="${(30 + i * bw).toFixed(1)}" y="${H - 8}" font-size="9" text-anchor="middle">${fmt(h.edges[i]!)}</text>`).join('');
  return `<figure><svg viewBox="0 0 ${W} ${H}" role="img" aria-label="${esc(h.title)}" width="${W}"><line x1="30" y1="${H - 22}" x2="${W - 10}" y2="${H - 22}" stroke="#444"/>${bars}${ticks}<text x="${W - 10}" y="${H - 8}" font-size="9" text-anchor="end">${esc(h.unit)}</text></svg><figcaption>${esc(h.title)} (n = ${h.n})</figcaption></figure>`;
}

function table(head: readonly string[], rows: readonly (readonly string[])[], cls = ''): string {
  return `<table class="${cls}"><thead><tr>${head.map((h) => `<th>${h}</th>`).join('')}</tr></thead><tbody>${rows.map((r) => `<tr>${r.map((c) => `<td>${c}</td>`).join('')}</tr>`).join('')}</tbody></table>`;
}

/** Render the report as a self-contained HTML document. `sandboxUrl` is the base URL of a running sandbox dev server for replay links. */
export function renderHtml(r: Phase2Report, options: { readonly sandboxUrl?: string; readonly recordingsDir?: string; readonly recordingsUrlPath?: string } = {}): string {
  const sandbox = options.sandboxUrl ?? 'http://localhost:5173';
  const dir = options.recordingsDir ?? 'recordings';
  const urlPath = options.recordingsUrlPath ?? '/reports/phase2/recordings';
  const failRuns = r.totals.runs - r.totals.passed;
  const sections: string[] = [];

  sections.push(
    `<h1>Phase 2 balance acceptance report${r.balance ? ` (implementation ${esc(r.balance)})` : ''}</h1><p class="meta">Generated ${esc(r.generatedAt)} · ${r.totals.scenarios} scenarios, ${r.totals.runs} runs · <b>${r.totals.passed} PASS</b>, <b class="bad">${failRuns} FAIL</b>${r.tune ? ` · <b>tuning overrides: ${esc(JSON.stringify(r.tune))}</b>` : ''}${r.suiteWallSeconds !== undefined ? ` · suite wall time ${fmt(r.suiteWallSeconds)} s on ${r.jobs ?? '?'} worker(s)` : ''}</p>`,
  );

  if (r.diff) {
    const d = r.diff;
    const li = (x: { key: string; was: string; now: string }, cls: string): string => `<li class="${cls}"><code>${esc(x.key)}</code>: ${esc(x.was)} → ${esc(x.now)}</li>`;
    sections.push(
      `<h2>Changes since the previous run (${esc(d.previousGeneratedAt)})</h2>` +
        `<p><b class="${d.regressions.length ? 'bad' : ''}">${d.regressions.length ? '▼ ' : ''}${d.regressions.length} regression(s)</b> · ${d.fixes.length} fixed · ${d.changedOutcome.length} changed outcome (same pass/fail) · ${d.added} new run(s) · ${d.removed} removed</p>` +
        (d.regressions.length ? `<h3 class="bad">▼ Regressions</h3><ul class="regress">${d.regressions.slice(0, 60).map((x) => li(x, 'bad')).join('')}</ul>${d.regressions.length > 60 ? `<p>… and ${d.regressions.length - 60} more</p>` : ''}` : '') +
        (d.fixes.length ? `<h3>▲ Fixed</h3><ul>${d.fixes.slice(0, 40).map((x) => li(x, 'good')).join('')}</ul>` : '') +
        (d.changedOutcome.length ? `<details><summary>Outcome changes without a pass/fail flip (${d.changedOutcome.length})</summary><ul>${d.changedOutcome.slice(0, 80).map((x) => li(x, '')).join('')}</ul></details>` : '') +
        `<h3>Per family</h3>${table(['family', 'before', 'after', ''], d.familyDelta.map((f) => [esc(f.family), f.before, f.after, f.regression ? '<b class="bad">▼ regression</b>' : '']))}`,
    );
  } else sections.push('<h2>Changes since the previous run</h2><p>No previous summary found: this run is the baseline.</p>');

  sections.push(
    `<h2>Recovery envelope (chest pushes)</h2><p>Direction in the character's frame (0° = pushed forward), impulse in N·s. Cell label: <b>0</b> recovered without stepping, <b>n</b> recovered with n counted steps (<b>+ms</b>: m shuffles, foot moved &gt; 3 cm without counting as a step), <b>F</b> fell cleanly, <b>X</b> failed. ✓/✗: the cell's targets.</p>${polarChart(r.envelope)}<details open><summary>Same data as a table</summary>${gridTable(r.envelope)}</details>`,
  );

  sections.push(`<h2>Families</h2>${table(['family', 'runs', 'PASS', 'FAIL'], r.families.map((f) => [esc(f.family), String(f.runs), String(f.passed), f.runs - f.passed ? `<b class="bad">✗ ${f.runs - f.passed}</b>` : '0']))}`);

  const failingTargets = r.targets.filter((t) => t.passed < t.runs);
  const row = (t: TargetRow): string[] => [esc(t.family), esc(t.check), `${t.passed}/${t.runs}`, t.passed === t.runs ? '✓ PASS' : '<b class="bad">✗ FAIL</b>', `${fmt(t.worst)} ${esc(t.unit)}`, `${esc(t.op)} ${fmt(t.limit)} ${esc(t.unit)}`];
  const targetHead = ['family', 'target', 'runs passing', 'result', 'worst measured', 'limit'];
  sections.push(
    `<h2>Targets</h2><p>Each row: one check in one scenario family; <i>worst</i> is the worst measured value over the family's runs.</p>` +
      `<h3>Failing targets (${failingTargets.length})</h3>${failingTargets.length ? table(targetHead, failingTargets.map(row)) : '<p>All targets pass.</p>'}` +
      `<details><summary>All targets (${r.targets.length})</summary>${table(targetHead, r.targets.map(row))}</details>`,
  );

  sections.push(`<h2>Step statistics</h2><div class="figs">${r.histograms.map(barChart).join('')}</div>`);
  sections.push(
    `<h3>Motion quality (stepping runs)</h3>${table(['metric', 'n', 'min', 'median', 'p95', 'max'], r.motion.map((m) => [esc(m.metric), String(m.n), fmt(m.min), fmt(m.median), fmt(m.p95), `${fmt(m.max)} ${esc(m.unit)}`]))}`,
  );

  const netAll = r.assist.length > 0 && r.assist.every((x) => x.net);
  sections.push(
    `<h2>Assist budget</h2><p>${netAll ? 'Judged on the NET external wrench of all assists (force in % of body weight; torque about the COM in N·m).' : 'Net-wrench diagnostics were not available for every run: those rows use the sums of assist magnitudes, which also include internal joint-torque pairs.'} The internal columns are the sums of magnitudes (feed-forward joint torque pairs included): information, not a violation.</p>` +
      table(
        ['family', 'runs', 'basis', 'mean force', 'p95 of peak force', 'max peak force', 'mean torque', 'peak torque', 'internal: mean force', 'internal: max peak force', 'internal: peak torque'],
        r.assist.map((a) => [esc(a.family), String(a.runs), a.net ? 'net' : 'sums', `${fmt(a.meanForce * 100)} %`, `${fmt(a.p95PeakForce * 100)} %`, `${fmt(a.maxPeakForce * 100)} %`, fmt(a.meanTorque), fmt(a.peakTorque), `${fmt(a.internalMeanForce * 100)} %`, `${fmt(a.internalMaxPeakForce * 100)} %`, fmt(a.internalPeakTorque)]),
      ),
  );

  const q = r.stepQuality;
  sections.push(
    `<h2>Step quality</h2><p>A step is COUNTED when the foot is off the ground (raw contact) for at least 0.1 s and its sole rises at least 2 cm. It MEETS THE QUALITY TARGET at 0.25 s and 4 cm. A foot that moves more than 3 cm without counting is a SHUFFLE, reported separately.</p>` +
      table(['counted steps', 'meet the quality target', 'shuffles', 'runs with counted steps', 'runs with shuffles'], [[String(q.counted), `${q.meetsTarget} (${q.counted ? fmt((100 * q.meetsTarget) / q.counted, 3) : '-'} %)`, String(q.shuffles), String(q.runsWithSteps), String(q.runsWithShuffles)]]),
  );

  sections.push(
    `<h2>Cost</h2><p>Behaviour layer time per step per character: mean ${fmt(r.cost.behavioursMsMean)} ms, worst run ${fmt(r.cost.behavioursMsMax)} ms. Warn above ${r.cost.warn} ms: ${r.cost.overWarn} run(s); fail above ${r.cost.fail} ms: ${r.cost.overFail} run(s). Mean world step ${fmt(r.cost.stepMsMean)} ms. Timing is information only here (use <code>--perf</code> for checks): step time median ${fmt(r.cost.stepMsMedian)} / p95 ${fmt(r.cost.stepMsP95)} ms, ${r.cost.stepOverBudget} run(s) over ${STEP_MS} ms.</p>`,
    `<h2>Spawn settling</h2><p>Foot activity before the first settled double support (both feet touching, COM speed &lt; 0.1 m/s; at the latest 0.5 s) is the character landing, not stepping, and is not counted: ${r.spawnSettling.steps} step(s) and ${r.spawnSettling.shuffles} shuffle(s) in ${r.spawnSettling.runs} run(s); median settled at ${fmt(r.spawnSettling.settledMedian)} s.</p>`,
    `<h2>During the fall</h2><p>Events and lift-offs after the pelvis started to fall are not judged (not phantom, unreported or landing): ${r.duringFall.stepEvents} step event(s), ${r.duringFall.footDownEvents} footDown event(s), ${r.duringFall.liftOffs} lift-off(s) in ${r.duringFall.runs} run(s).</p>`,
  );

  if (r.random.some((x) => x.runs > 0)) {
    sections.push(
      `<h2>Random pushes</h2>${table(['impulse bin (largest push)', 'runs', 'recovered', 'fell cleanly', 'FAILED', 'recovery rate'], r.random.map((x) => [esc(x.bin), String(x.runs), String(x.recovered), String(x.fellClean), x.failed ? `<b class="bad">✗ ${x.failed}</b>` : '0', x.runs ? `${fmt((100 * x.recovered) / x.runs, 3)} %` : '-']))}`,
    );
  }

  if (r.strength.length > 0) {
    sections.push(
      `<h2>Weakness envelope</h2><p>Largest impulse (N·s, from the ladder ${STRENGTH.impulses.join(', ')}) recovered, by strength. Reported, not pass/fail.</p>` +
        table(['direction', 'strength', 'recovered runs (ladder)', 'largest recovered', 'recovered impulses'], r.strength.map((s) => [`${s.direction}°`, String(s.strength), `${s.recovered}/${s.runs}`, s.largestRecovered ? `${s.largestRecovered} N·s` : 'none', esc(s.recoveredImpulses.join(', ') || '-')])),
    );
  }

  sections.push(
    `<h2>Worst cases</h2><p>Open a recording in the sandbox replay (needs the sandbox dev server at <code>${esc(sandbox)}</code>) or use the <code>.rec</code> file.</p>` +
      (r.worst.length
        ? table(
            ['run', 'what happened', 'failing targets', 'recording'],
            r.worst.map((w) => [
              `<code>${esc(w.key)}</code>`,
              esc(w.summary),
              esc(w.failing.slice(0, 4).join('; ') + (w.failing.length > 4 ? ` (+${w.failing.length - 4})` : '')),
              w.recordingFile ? `<a href="${esc(sandbox)}/?replay=${esc(urlPath)}/${esc(w.recordingFile)}">replay</a> · <a href="${esc(dir)}/${esc(w.recordingFile)}">.rec</a>` : 'not saved',
            ]),
          )
        : '<p>No failing runs.</p>'),
  );

  const css =
    'body{font:14px/1.45 system-ui,Segoe UI,sans-serif;margin:24px auto;max-width:1000px;padding:0 16px;color:#1b1b1b}h1{margin-bottom:4px}h2{margin-top:36px;border-bottom:2px solid #ddd;padding-bottom:4px}' +
    'table{border-collapse:collapse;margin:8px 0;font-size:13px}th,td{border:1px solid #ccc;padding:3px 8px;text-align:left;vertical-align:top}th{background:#f1f1f1}td code{font-size:12px}' +
    '.bad{color:#b00020}.good{color:#005a32}.meta{color:#444}.grid td{text-align:center;color:#111}.figs{display:flex;flex-wrap:wrap;gap:12px}figure{margin:0}figcaption{font-size:12px;color:#444}li.bad{font-weight:600}details{margin:8px 0}summary{cursor:pointer}';
  return `<!doctype html><html lang="en"><head><meta charset="utf-8"><title>Phase 2 balance report</title><meta name="viewport" content="width=device-width,initial-scale=1"><style>${css}</style></head><body>${sections.join('\n')}</body></html>\n`;
}

// ---- compact per-family summary (console and summary.json `families`) ---------------------------------

export interface FamilyRow {
  readonly family: string;
  readonly runs: number;
  readonly passed: number;
  /** Runs that ended recovered (posture, margin, COM speed, both feet down for 0.5 s), regardless of the quality checks. */
  readonly recovered: number;
  readonly cleanFalls: number;
  readonly medianSteps: number | null;
  readonly medianLoadedSlide: number | null;
  readonly medianLandingError: number | null;
  /** Recovery is required in this family (push <= 75 N·s, hit at 30, shove, double push, slope/box/rough terrain). */
  readonly recoveryRequired: boolean;
}

export interface TimingSummary {
  readonly stepMsMedian: number;
  readonly stepMsP95: number;
  readonly stepOverBudget: number;
  readonly behavioursMsMedian: number;
  readonly behavioursMsP95: number;
  readonly behavioursOverBudget: number;
  readonly runs: number;
}

export interface FamilyTotals {
  readonly passed: number;
  readonly runs: number;
  readonly recovered: number;
  /** Runs of the families where recovery is required, and how many of them recovered. */
  readonly requiredRuns: number;
  readonly requiredRecovered: number;
}

const medianOrNull = (v: readonly number[]): number | null => {
  const m = percentile(v, 50);
  return Number.isFinite(m) ? m : null;
};

function recoveryRequired(meta: Readonly<Record<string, number | string | boolean>>): boolean {
  const kind = String(meta.p2kind ?? '');
  const J = Number(meta.J ?? 0);
  if (kind === 'push') return J <= 75;
  if (kind === 'hit') return J <= 30;
  return kind === 'shove' || kind === 'double' || kind === 'drop' || kind === 'terrain-quiet' || kind === 'terrain-push';
}

export function familyTable(summary: SummaryJson): { rows: FamilyRow[]; totals: FamilyTotals; timing: TimingSummary } {
  const groups = new Map<string, { meta: Readonly<Record<string, number | string | boolean>>; runs: RunJson[] }>();
  for (const r of summary.runs) {
    const meta = r.meta ?? {};
    const key = familyOf(meta);
    const g = groups.get(key) ?? { meta, runs: [] };
    g.runs.push(r);
    groups.set(key, g);
  }
  const rows: FamilyRow[] = [...groups.entries()]
    .sort((a, b) => familyRank(a[0]) - familyRank(b[0]))
    .map(([family, g]) => {
      const an = g.runs.map((r) => r.analysis as AnalysisJson | undefined).filter((a): a is AnalysisJson => !!a);
      return {
        family,
        runs: g.runs.length,
        passed: g.runs.filter((r) => r.pass).length,
        recovered: an.filter((a) => a.outcome === 'recovered').length,
        cleanFalls: an.filter((a) => a.outcome === 'fell-clean').length,
        medianSteps: medianOrNull(an.map((a) => a.stepsContacts)),
        medianLoadedSlide: medianOrNull(an.map((a) => num(a.motion.supportSlideP95)).filter(Number.isFinite)),
        medianLandingError: medianOrNull(an.flatMap((a) => a.landingErrors.map(num)).filter(Number.isFinite)),
        recoveryRequired: recoveryRequired(g.meta),
      };
    });
  const req = rows.filter((r) => r.recoveryRequired);
  const all = summary.runs.map((r) => r.analysis as AnalysisJson | undefined).filter((a): a is AnalysisJson => !!a);
  const sm = all.map((a) => num(a.stepMsMean ?? null)).filter(Number.isFinite);
  const bm = all.map((a) => num(a.behavioursMsMean)).filter(Number.isFinite);
  const timing: TimingSummary = {
    stepMsMedian: percentile(sm, 50),
    stepMsP95: percentile(sm, 95),
    stepOverBudget: sm.filter((v) => v > STEP_MS).length,
    behavioursMsMedian: percentile(bm, 50),
    behavioursMsP95: percentile(bm, 95),
    behavioursOverBudget: bm.filter((v) => v > BEHAVIOUR_COST_MS.fail).length,
    runs: all.length,
  };
  return {
    timing,
    rows,
    totals: {
      passed: rows.reduce((s, r) => s + r.passed, 0),
      runs: rows.reduce((s, r) => s + r.runs, 0),
      recovered: rows.reduce((s, r) => s + r.recovered, 0),
      requiredRuns: req.reduce((s, r) => s + r.runs, 0),
      requiredRecovered: req.reduce((s, r) => s + r.recovered, 0),
    },
  };
}

/** The console table: one row per family plus the two totals. `*` marks families where recovery is required. */
export function formatFamilyTable(t: { rows: readonly FamilyRow[]; totals: FamilyTotals; timing?: TimingSummary }, perf = false): string {
  const f2 = (v: number, d: number): string => (Number.isFinite(v) ? v.toFixed(d) : '-');
  const tm = t.timing;
  const timingLines = tm
    ? [`timing (${perf ? '--perf: these budgets are checks in this run' : 'information only, not a check; --perf makes it one'}): step time median ${f2(tm.stepMsMedian, 3)} / p95 ${f2(tm.stepMsP95, 3)} ms (${tm.stepOverBudget} of ${tm.runs} over ${STEP_MS} ms); behaviours median ${f2(tm.behavioursMsMedian, 3)} / p95 ${f2(tm.behavioursMsP95, 3)} ms (${tm.behavioursOverBudget} of ${tm.runs} over ${BEHAVIOUR_COST_MS.fail} ms)`]
    : [];
  const f = (v: number | null, d: number): string => (v === null ? '-' : v.toFixed(d));
  const w = Math.max(6, ...t.rows.map((r) => r.family.length)) + 2;
  const head = `${'family'.padEnd(w)}${'pass'.padStart(9)}${'recovered'.padStart(11)}${'clean falls'.padStart(13)}${'med steps'.padStart(11)}${'med slide[m]'.padStart(14)}${'med land err[m]'.padStart(17)}`;
  const lines = t.rows.map((r) => `${(r.family + (r.recoveryRequired ? ' *' : '')).padEnd(w)}${`${r.passed}/${r.runs}`.padStart(9)}${`${r.recovered}/${r.runs}`.padStart(11)}${String(r.cleanFalls).padStart(13)}${f(r.medianSteps, 1).padStart(11)}${f(r.medianLoadedSlide, 3).padStart(14)}${f(r.medianLandingError, 3).padStart(17)}`);
  return [head, ...lines, `* = recovery required (push <= 75 N·s, hit 30, shove, double push, slope/box/rough terrain)`, ...timingLines, `PASS ${t.totals.passed}/${t.totals.runs}`, `RECOVERED ${t.totals.requiredRecovered}/${t.totals.requiredRuns}  (families where recovery is required)`].join('\n');
}
