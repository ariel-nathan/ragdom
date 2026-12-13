import { describe, expect, it } from 'vitest';
import { buildSummary, countResults, expectAtLeast, expectAtMost, formatCheck, formatNumber, formatResultsTable, formatSummaryLine, summaryToJson } from '../../src/harness/index.js';
import type { ScenarioResult } from '../../src/harness/index.js';
import { makeRecording } from './helpers.js';

const rec = makeRecording({ steps: 30 });
const results: ScenarioResult[] = [
  { scenario: 'stand-still', seed: 1, pass: true, checks: [expectAtMost('drift', 0.01, 0.03, 'm'), expectAtLeast('upright time', 5, 4.9, 's')], recording: rec, wallMs: 12.4 },
  {
    scenario: 'push-chest-60Ns',
    seed: 2,
    pass: false,
    checks: [expectAtMost('max joint separation', 0.0412, 0.03, 'm'), expectAtLeast('time upright', 3, 4.9, 's'), expectAtMost('error', Number.NaN, 0)],
    recording: rec,
    wallMs: 250.7,
  },
];

describe('report', () => {
  it('formats numbers compactly', () => {
    expect(formatNumber(0)).toBe('0');
    expect(formatNumber(0.041234567)).toBe('0.04123');
    expect(formatNumber(123456)).toBe('1.23e+5');
    expect(formatNumber(0.00001234)).toBe('1.23e-5');
    expect(formatNumber(Number.NaN)).toBe('NaN');
    expect(formatNumber(-Infinity)).toBe('-inf');
  });

  it('formats one check as value vs. limit', () => {
    expect(formatCheck(results[1]!.checks[0]!)).toBe('max joint separation = 0.0412 m (limit <= 0.03 m)');
  });

  it('prints the results table (snapshot)', () => {
    expect(formatResultsTable(results)).toBe(
      [
        'scenario          seed  result   checks   wall ms',
        'stand-still          1  pass        2/2        12',
        'push-chest-60Ns      2  FAIL        0/3       251',
        '    FAIL max joint separation = 0.0412 m (limit <= 0.03 m)',
        '    FAIL time upright = 3 s (limit >= 4.9 s)',
        '    FAIL error = NaN (limit <= 0)',
      ].join('\n'),
    );
  });

  it('verbose lists passing checks, colour mode adds ANSI codes only when asked', () => {
    expect(formatResultsTable(results, { verbose: true })).toContain('    ok   drift = 0.01 m (limit <= 0.03 m)');
    expect(formatResultsTable(results)).not.toContain('\x1b');
    expect(formatResultsTable(results, { color: true })).toContain('\x1b[31m');
  });

  it('summary line and counts', () => {
    expect(countResults(results)).toMatchObject({ total: 2, passed: 1, failed: 1 });
    expect(formatSummaryLine(results)).toBe('2 runs: 1 passed, 1 failed, 0.26 s wall');
    expect(formatSummaryLine(results.slice(0, 1))).toBe('1 run: 1 passed, 0 failed, 0.01 s wall');
  });

  it('JSON summary is stable, finite-safe and links saved files', () => {
    const files = new Map([['push-chest-60Ns#2', 'push-chest-60Ns__seed2__FAIL.rec']]);
    const s = buildSummary(results, files, '2026-01-01T00:00:00.000Z');
    const parsed = JSON.parse(summaryToJson(s)) as typeof s;
    expect(parsed.counts).toMatchObject({ total: 2, failed: 1 });
    expect(parsed.generatedAt).toBe('2026-01-01T00:00:00.000Z');
    expect(parsed.runs[0]).not.toHaveProperty('recordingFile');
    expect(parsed.runs[1]!.recordingFile).toBe('push-chest-60Ns__seed2__FAIL.rec');
    expect(parsed.runs[1]!.checks[2]!.value).toBe('NaN');
    expect(parsed.runs[1]!.steps).toBe(30);
    expect(parsed.runs[0]!.wallMs).toBe(12.4);
  });
});
