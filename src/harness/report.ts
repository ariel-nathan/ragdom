/** Turn scenario results into console text and a JSON summary. Pure: no file or process access. */
import type { Check, ScenarioResult } from './types.js';

export interface ReportOptions {
  /** Use ANSI colours. Default false (the CLI enables it for TTYs). */
  readonly color?: boolean;
  /** List passing checks too (default: only failing ones). */
  readonly verbose?: boolean;
}

const ANSI = { red: '\x1b[31m', green: '\x1b[32m', dim: '\x1b[2m', bold: '\x1b[1m', reset: '\x1b[0m' };

export function formatNumber(x: number): string {
  if (Number.isNaN(x)) return 'NaN';
  if (!Number.isFinite(x)) return x > 0 ? 'inf' : '-inf';
  if (x === 0) return '0';
  const a = Math.abs(x);
  if (a >= 1e5 || a < 1e-3) return x.toExponential(2);
  return String(Number(x.toPrecision(4)));
}

/** "max joint separation = 0.041 m (limit <= 0.03 m)" */
export function formatCheck(c: Check): string {
  const unit = c.unit ? ` ${c.unit}` : '';
  return `${c.name} = ${formatNumber(c.value)}${unit} (limit ${c.op} ${formatNumber(c.limit)}${unit})`;
}

function pad(s: string, w: number, right = false): string {
  return right ? s.padStart(w) : s.padEnd(w);
}

/** Compact table: one row per result, failing checks listed under their row. */
export function formatResultsTable(results: readonly ScenarioResult[], options: ReportOptions = {}): string {
  const col = (code: string, s: string): string => (options.color ? code + s + ANSI.reset : s);
  const nameW = Math.max(8, ...results.map((r) => r.scenario.length));
  const lines: string[] = [];
  lines.push(col(ANSI.bold, `${pad('scenario', nameW)}  ${pad('seed', 5, true)}  result  ${pad('checks', 7, true)}  ${pad('wall ms', 8, true)}`));
  for (const r of results) {
    const failed = r.checks.filter((c) => !c.pass);
    const status = r.pass ? col(ANSI.green, 'pass  ') : col(ANSI.red, 'FAIL  ');
    lines.push(
      `${pad(r.scenario, nameW)}  ${pad(String(r.seed), 5, true)}  ${status}  ${pad(`${r.checks.length - failed.length}/${r.checks.length}`, 7, true)}  ${pad(r.wallMs.toFixed(0), 8, true)}`,
    );
    const shown = options.verbose ? r.checks : failed;
    for (const c of shown) lines.push(col(c.pass ? ANSI.dim : ANSI.red, `    ${c.pass ? 'ok  ' : 'FAIL'} ${formatCheck(c)}`));
  }
  return lines.join('\n');
}

export interface SuiteCounts {
  readonly total: number;
  readonly passed: number;
  readonly failed: number;
  readonly wallMs: number;
}

export function countResults(results: readonly ScenarioResult[]): SuiteCounts {
  const passed = results.filter((r) => r.pass).length;
  return { total: results.length, passed, failed: results.length - passed, wallMs: results.reduce((s, r) => s + r.wallMs, 0) };
}

export function formatSummaryLine(results: readonly ScenarioResult[], options: ReportOptions = {}): string {
  const c = countResults(results);
  const text = `${c.total} run${c.total === 1 ? '' : 's'}: ${c.passed} passed, ${c.failed} failed, ${(c.wallMs / 1000).toFixed(2)} s wall`;
  if (!options.color) return text;
  return (c.failed > 0 ? ANSI.red : ANSI.green) + text + ANSI.reset;
}

export interface SummaryJson {
  readonly generatedAt: string;
  /** Real wall-clock time of the whole suite run (s), when known (parallel runs: less than the sum of run times). */
  readonly suiteWallSeconds?: number;
  readonly jobs?: number;
  /** Balance implementation the phase 2 suite ran against ('A' | 'B'). */
  readonly balance?: string;
  /** Phase 2: per-family counts (see familyTable in scenarios/phase2/report.ts) and the PASS / RECOVERED totals. */
  readonly families?: readonly object[];
  /** Tuning overrides applied to the balance implementation for this run (`--tune`), if any. */
  readonly tune?: Readonly<Record<string, number | boolean | string>>;
  readonly phase2Totals?: object;
  readonly counts: SuiteCounts;
  readonly runs: readonly {
    readonly scenario: string;
    readonly seed: number;
    readonly pass: boolean;
    readonly wallMs: number;
    readonly steps: number;
    readonly recordingFile?: string;
    /** Scenario parameters (Recording.meta) and, for phase 2 runs, the judge analysis (NaN becomes null). */
    readonly meta?: Readonly<Record<string, number | string | boolean>>;
    readonly analysis?: unknown;
    readonly checks: readonly { name: string; pass: boolean; value: number | string; limit: number | string; unit: string; op: string }[];
  }[];
}

const jsonNumber = (x: number): number | string => (Number.isFinite(x) ? x : String(x));

/** Build the JSON summary. `files` maps `${scenario}#${seed}` to a saved recording file name. */
export function buildSummary(
  results: readonly ScenarioResult[],
  files: ReadonlyMap<string, string> = new Map(),
  generatedAt = new Date().toISOString(),
  details: ReadonlyMap<string, { readonly meta?: Readonly<Record<string, number | string | boolean>>; readonly analysis?: unknown }> = new Map(),
  suite: { readonly suiteWallSeconds?: number; readonly jobs?: number; readonly balance?: string } = {},
): SummaryJson {
  return {
    generatedAt,
    ...suite,
    counts: countResults(results),
    runs: results.map((r) => {
      const file = files.get(`${r.scenario}#${r.seed}`);
      const d = details.get(`${r.scenario}#${r.seed}`);
      return {
        scenario: r.scenario,
        seed: r.seed,
        pass: r.pass,
        wallMs: Math.round(r.wallMs * 10) / 10,
        steps: r.recording.steps,
        ...(file ? { recordingFile: file } : {}),
        ...(d?.meta ? { meta: d.meta } : {}),
        ...(d?.analysis !== undefined ? { analysis: d.analysis } : {}),
        checks: r.checks.map((c) => ({ name: c.name, pass: c.pass, value: jsonNumber(c.value), limit: jsonNumber(c.limit), unit: c.unit, op: c.op })),
      };
    }),
  };
}

export function summaryToJson(summary: SummaryJson): string {
  return JSON.stringify(summary, null, 2) + '\n';
}
