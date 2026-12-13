import { describe, expect, it } from 'vitest';
import { expectAtLeast, expectAtMost, expectEqual, expectGreaterThan, expectLessThan, expectPosture, expectTrue, sanityChecks } from '../../src/harness/index.js';
import { body, makeRecording } from './helpers.js';

describe('check builders', () => {
  it('expectAtMost / expectAtLeast', () => {
    expect(expectAtMost('x', 1, 2, 'm')).toEqual({ name: 'x', pass: true, value: 1, limit: 2, unit: 'm', op: '<=' });
    expect(expectAtMost('x', 2, 2).pass).toBe(true);
    expect(expectAtMost('x', 2.1, 2).pass).toBe(false);
    expect(expectAtLeast('x', 2, 2).pass).toBe(true);
    expect(expectAtLeast('x', 1.9, 2, 's')).toMatchObject({ pass: false, op: '>=', unit: 's' });
  });
  it('NaN always fails', () => {
    expect(expectAtMost('x', Number.NaN, 1).pass).toBe(false);
    expect(expectAtLeast('x', Number.NaN, 1).pass).toBe(false);
    expect(expectEqual('x', Number.NaN, 1).pass).toBe(false);
  });
  it('strict comparisons and truth', () => {
    expect(expectLessThan('x', 1, 1).pass).toBe(false);
    expect(expectGreaterThan('x', 1.1, 1).op).toBe('>');
    expect(expectTrue('t', true)).toMatchObject({ pass: true, value: 1 });
    expect(expectTrue('t', false)).toMatchObject({ pass: false, value: 0 });
  });
  it('expectEqual with tolerance', () => {
    expect(expectEqual('n', 3, 3).pass).toBe(true);
    expect(expectEqual('n', 3.01, 3).pass).toBe(false);
    const c = expectEqual('n', 3.01, 3, 'm', 0.02);
    expect(c.pass).toBe(true);
    expect(c.name).toContain('±0.02');
    expect(c.limit).toBe(3);
  });
  it('expectPosture single and list', () => {
    expect(expectPosture('final', 'prone', 'prone').pass).toBe(true);
    const bad = expectPosture('final', 'upright', 'prone');
    expect(bad.pass).toBe(false);
    expect(bad.name).toBe('final: upright (expected prone)');
    expect(bad.value).not.toBe(bad.limit);
    const ok = expectPosture('final', 'supine', ['prone', 'supine']);
    expect(ok).toMatchObject({ pass: true, value: 6, limit: 6 });
    expect(expectPosture('f', 'upright', ['prone', 'supine']).pass).toBe(false);
  });
});

describe('sanityChecks', () => {
  const names = (cs: ReturnType<typeof sanityChecks>): string[] => cs.filter((c) => !c.pass).map((c) => c.name);
  it('passes on a benign recording', () => {
    const cs = sanityChecks(makeRecording({ steps: 5 }));
    expect(cs.length).toBe(6);
    expect(names(cs)).toEqual([]);
  });
  it('flags each failure mode', () => {
    expect(names(sanityChecks(makeRecording({ steps: 5, tracks: { maxJointSeparation: () => 0.031 } })))).toEqual(['sanity: max joint separation']);
    expect(names(sanityChecks(makeRecording({ steps: 5, tracks: { maxLimitViolationDeg: (i) => (i === 3 ? 5.1 : 0) } })))).toEqual(['sanity: max joint limit violation']);
    expect(names(sanityChecks(makeRecording({ steps: 5, tracks: { maxPartSpeed: (i) => (i === 3 ? 51 : 0) } })))).toEqual(['sanity: max part speed']);
    expect(names(sanityChecks(makeRecording({ steps: 5, tracks: { stepMs: () => 2.1 } })))).toEqual(['sanity: mean step time']);
    expect(names(sanityChecks(makeRecording({ steps: 5, pos: () => [0, -0.2, 0] })))).toEqual(['sanity: lowest body origin above floor']);
    const nan = makeRecording({ steps: 5 });
    nan.poses[10] = Number.NaN;
    expect(names(sanityChecks(nan))).toEqual(['sanity: non-finite values in poses/tracks']);
  });
  it('limits are overridable, static bodies ignored for the floor', () => {
    const r = makeRecording({ steps: 5, bodies: [body('pelvis'), body('ground', -1, 'static')], pos: (b) => (b === 1 ? [0, -5, 0] : [0, 1, 0]), tracks: { stepMs: () => 9 } });
    expect(names(sanityChecks(r, { meanStepMs: 10 }))).toEqual([]);
    expect(names(sanityChecks(r, { meanStepMs: Infinity }))).toEqual([]);
  });
  it('an empty (failed) recording fails sanity rather than passing silently', () => {
    expect(names(sanityChecks(makeRecording({ steps: 0 }))).length).toBeGreaterThan(0);
  });
});
