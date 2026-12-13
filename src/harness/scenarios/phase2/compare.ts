/**
 * Side-by-side comparison of two phase 2 reports (balance implementation A vs B), as one self-contained HTML file:
 * envelopes, per-family pass counts, per-scenario winner, motion-quality medians, and the scenarios where they differ.
 * The judge is identical for both, so the numbers are directly comparable.
 */
import type { SummaryJson } from '../../report.js';
import { polarChart, type Phase2Report } from './report.js';

const esc = (s: string | number): string => String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[c]!);
const fmt = (x: number, digits = 3): string => (Number.isFinite(x) ? String(Number(x.toPrecision(digits))) : 'n/a');

type RunJson = SummaryJson['runs'][number];
type Analysis = { outcome?: string; summary?: string; stepsContacts?: number; shuffles?: number };

const SEVERITY: Record<string, number> = { recovered: 0, 'fell-clean': 1, unsettled: 2, 'fell-unclean': 3 };

interface ScenarioRow {
  readonly name: string;
  readonly a?: Side;
  readonly b?: Side;
}
interface Side {
  readonly runs: number;
  readonly passed: number;
  /** Worst outcome over the seeds and its one-line summary. */
  readonly outcome: string;
  readonly summary: string;
  readonly steps: number;
}

function sideOf(runs: readonly RunJson[]): Side | undefined {
  if (runs.length === 0) return undefined;
  let worst: RunJson = runs[0]!;
  let ws = -1;
  for (const r of runs) {
    const a = r.analysis as Analysis | undefined;
    const sev = a?.outcome !== undefined ? (SEVERITY[a.outcome] ?? 3) : r.pass ? 0 : 3;
    if (sev > ws) {
      ws = sev;
      worst = r;
    }
  }
  const wa = worst.analysis as Analysis | undefined;
  return {
    runs: runs.length,
    passed: runs.filter((r) => r.pass).length,
    outcome: wa?.outcome ?? (worst.pass ? 'recovered' : 'fell-unclean'),
    summary: wa?.summary ?? '(no analysis)',
    steps: Math.max(0, ...runs.map((r) => (r.analysis as Analysis | undefined)?.stepsContacts ?? 0)),
  };
}

function groupByScenario(s: SummaryJson): Map<string, RunJson[]> {
  const m = new Map<string, RunJson[]>();
  for (const r of s.runs) {
    const l = m.get(r.scenario) ?? [];
    l.push(r);
    m.set(r.scenario, l);
  }
  return m;
}

/** 'A', 'B' or 'tie' for one scenario. More passing runs wins; equal passes: the milder worst outcome; else tie. */
export function winnerOf(a: Side | undefined, b: Side | undefined): 'A' | 'B' | 'tie' {
  if (!a || !b) return 'tie';
  const pa = a.passed / a.runs;
  const pb = b.passed / b.runs;
  if (pa !== pb) return pa > pb ? 'A' : 'B';
  const sa = SEVERITY[a.outcome] ?? 3;
  const sb = SEVERITY[b.outcome] ?? 3;
  if (sa !== sb) return sa < sb ? 'A' : 'B';
  return 'tie';
}

export interface Comparison {
  readonly rows: readonly ScenarioRow[];
  readonly winsA: number;
  readonly winsB: number;
  readonly ties: number;
  readonly differing: readonly ScenarioRow[];
}

export function compareSummaries(sa: SummaryJson, sb: SummaryJson): Comparison {
  const ga = groupByScenario(sa);
  const gb = groupByScenario(sb);
  const names = [...new Set([...ga.keys(), ...gb.keys()])].sort();
  const rows: ScenarioRow[] = names.map((name) => ({ name, a: sideOf(ga.get(name) ?? []), b: sideOf(gb.get(name) ?? []) }));
  let winsA = 0;
  let winsB = 0;
  let ties = 0;
  for (const r of rows) {
    const w = winnerOf(r.a, r.b);
    if (w === 'A') winsA++;
    else if (w === 'B') winsB++;
    else ties++;
  }
  const differing = rows.filter((r) => r.a && r.b && (r.a.passed !== r.b.passed || r.a.outcome !== r.b.outcome || r.a.steps !== r.b.steps));
  return { rows, winsA, winsB, ties, differing };
}

function table(head: readonly string[], rows: readonly (readonly string[])[]): string {
  return `<table><thead><tr>${head.map((h) => `<th>${h}</th>`).join('')}</tr></thead><tbody>${rows.map((r) => `<tr>${r.map((c) => `<td>${c}</td>`).join('')}</tr>`).join('')}</tbody></table>`;
}

export function renderCompareHtml(ra: Phase2Report, rb: Phase2Report, sa: SummaryJson, sb: SummaryJson, options: { readonly maxDiffRows?: number; readonly linkA?: string; readonly linkB?: string } = {}): string {
  const cmp = compareSummaries(sa, sb);
  const parts: string[] = [];
  const pct = (r: Phase2Report): string => `${r.totals.passed}/${r.totals.runs} (${fmt((100 * r.totals.passed) / Math.max(1, r.totals.runs), 3)} %)`;
  parts.push(
    `<h1>Balance implementations A vs B</h1><p class="meta">A = bodyBalance, generated ${esc(ra.generatedAt)}${options.linkA ? ` · <a href="${esc(options.linkA)}">full report A</a>` : ''}<br>B = bodyBalanceB, generated ${esc(rb.generatedAt)}${options.linkB ? ` · <a href="${esc(options.linkB)}">full report B</a>` : ''}</p>` +
      `<p><b>Runs passing all targets:</b> A ${pct(ra)} · B ${pct(rb)}. <b>Per-scenario winner</b> (more passing seeds; ties broken by the milder worst outcome): A ${cmp.winsA}, B ${cmp.winsB}, tie ${cmp.ties} of ${cmp.rows.length} scenarios.</p>`,
  );

  parts.push(`<h2>Recovery envelope (chest pushes)</h2><p>Worst outcome over the seeds per direction and impulse. Same judge for both.</p><div class="two"><div><h3>A</h3>${polarChart(ra.envelope)}</div><div><h3>B</h3>${polarChart(rb.envelope)}</div></div>`);

  // per family
  const famNames = [...new Set([...ra.families.map((f) => f.family), ...rb.families.map((f) => f.family)])];
  const famRows = famNames.map((name) => {
    const a = ra.families.find((f) => f.family === name);
    const b = rb.families.find((f) => f.family === name);
    const ra_ = a ? a.passed / a.runs : Number.NaN;
    const rb_ = b ? b.passed / b.runs : Number.NaN;
    const win = !a || !b || ra_ === rb_ ? 'tie' : ra_ > rb_ ? 'A' : 'B';
    return [esc(name), a ? `${a.passed}/${a.runs}` : '-', b ? `${b.passed}/${b.runs}` : '-', win === 'tie' ? 'tie' : `<b>${win}</b> ${win === 'A' ? '◀' : '▶'}`];
  });
  parts.push(`<h2>Pass counts per family</h2>${table(['family', 'A', 'B', 'better'], famRows)}`);

  // motion medians
  const mot = ra.motion.map((m) => {
    const o = rb.motion.find((x) => x.metric === m.metric);
    return [esc(m.metric), esc(m.unit), `${fmt(m.median)} (n=${m.n})`, o ? `${fmt(o.median)} (n=${o.n})` : '-', `${fmt(m.p95)}`, o ? `${fmt(o.p95)}` : '-'];
  });
  parts.push(`<h2>Motion quality over stepping runs</h2>${table(['metric', 'unit', 'A median', 'B median', 'A p95', 'B p95'], mot)}`);
  const qa = ra.stepQuality;
  const qb = rb.stepQuality;
  parts.push(
    `<h2>Step quality</h2>${table(['', 'counted steps', 'meet quality target', 'shuffles', 'runs with shuffles'], [
      ['A', String(qa.counted), String(qa.meetsTarget), String(qa.shuffles), String(qa.runsWithShuffles)],
      ['B', String(qb.counted), String(qb.meetsTarget), String(qb.shuffles), String(qb.runsWithShuffles)],
    ])}`,
  );
  parts.push(
    `<h2>Assist budget (net wrench where available)</h2>${table(['family', 'A mean force', 'B mean force', 'A max peak force', 'B max peak force'], ra.assist.map((a) => {
      const b = rb.assist.find((x) => x.family === a.family);
      return [esc(a.family), `${fmt(a.meanForce * 100)} %`, b ? `${fmt(b.meanForce * 100)} %` : '-', `${fmt(a.maxPeakForce * 100)} %`, b ? `${fmt(b.maxPeakForce * 100)} %` : '-'];
    }))}`,
  );

  const max = options.maxDiffRows ?? 400;
  const diff = cmp.differing.slice(0, max).map((r) => {
    const w = winnerOf(r.a, r.b);
    return [`<code>${esc(r.name)}</code>`, `${r.a!.passed}/${r.a!.runs}`, esc(r.a!.summary), `${r.b!.passed}/${r.b!.runs}`, esc(r.b!.summary), w === 'tie' ? 'tie' : `<b>${w}</b>`];
  });
  parts.push(
    `<h2>Scenarios where they differ (${cmp.differing.length})</h2>${cmp.differing.length ? table(['scenario', 'A pass', 'A worst seed', 'B pass', 'B worst seed', 'winner'], diff) : '<p>No differences.</p>'}${cmp.differing.length > max ? `<p>… and ${cmp.differing.length - max} more</p>` : ''}`,
  );

  const css =
    'body{font:14px/1.45 system-ui,Segoe UI,sans-serif;margin:24px auto;max-width:1500px;padding:0 16px;color:#1b1b1b}h2{margin-top:32px;border-bottom:2px solid #ddd;padding-bottom:4px}' +
    'table{border-collapse:collapse;margin:8px 0;font-size:13px}th,td{border:1px solid #ccc;padding:3px 8px;text-align:left;vertical-align:top}th{background:#f1f1f1}.meta{color:#444}.two{display:grid;grid-template-columns:1fr 1fr;gap:16px}.two svg{width:100%;height:auto}';
  return `<!doctype html><html lang="en"><head><meta charset="utf-8"><title>Balance A vs B</title><meta name="viewport" content="width=device-width,initial-scale=1"><style>${css}</style></head><body>${parts.join('\n')}</body></html>\n`;
}
