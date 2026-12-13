import { describe, expect, it } from 'vitest';
import {
  bodyTrack, countEvents, displacement, eventTimes, fellAt, fellStep, finalPosture, finalValue, firstTimeAbove, firstTimeBelow,
  maxOf, maxSpeedOfBody, meanOf, minOf, pathLength, postureAt, postureSequence, rmsOf, settleTime, timeAbove, timeBelow, timeUpright,
  trackOf, windowRange, lowestBodyHeight, countNonFinitePoses, firstEvent, bodyIndex,
} from '../../src/harness/index.js';
import { body, makeRecording } from './helpers.js';

// dt = 0.1 s, track values 0..9
const ramp = makeRecording({ steps: 10, tracks: { comHeight: (i) => i } });

describe('windows and basic track metrics', () => {
  it('windowRange selects t0 <= t < t1', () => {
    expect(windowRange(ramp, { t0: 0.2, t1: 0.5 })).toEqual([2, 5]);
    expect(windowRange(ramp)).toEqual([0, 10]);
    expect(windowRange(ramp, { t0: 5 })).toEqual([10, 10]);
  });
  it('timeAbove / timeBelow are strict and in seconds', () => {
    expect(timeAbove(ramp, 'comHeight', 6)).toBeCloseTo(0.3); // 7,8,9
    expect(timeBelow(ramp, 'comHeight', 3)).toBeCloseTo(0.3); // 0,1,2
    expect(timeAbove(ramp, 'comHeight', 6, { t0: 0.8 })).toBeCloseTo(0.2);
  });
  it('firstTimeAbove / firstTimeBelow, Infinity when never', () => {
    expect(firstTimeAbove(ramp, 'comHeight', 4)).toBeCloseTo(0.5);
    expect(firstTimeBelow(ramp, 'comHeight', 0.5)).toBe(0);
    expect(firstTimeAbove(ramp, 'comHeight', 100)).toBe(Infinity);
    expect(firstTimeBelow(ramp, 'comHeight', -1)).toBe(Infinity);
    expect(firstTimeBelow(ramp, 'comHeight', 3, { t0: 0.5 })).toBe(Infinity);
  });
  it('max/min/mean/rms over windows', () => {
    expect(maxOf(ramp, 'comHeight')).toBe(9);
    expect(minOf(ramp, 'comHeight')).toBe(0);
    expect(meanOf(ramp, 'comHeight')).toBeCloseTo(4.5);
    expect(maxOf(ramp, 'comHeight', { t0: 0.2, t1: 0.5 })).toBe(4);
    expect(meanOf(ramp, 'comHeight', { t0: 0.2, t1: 0.5 })).toBeCloseTo(3);
    expect(rmsOf(makeRecording({ steps: 2 }), [3, 4])).toBeCloseTo(Math.sqrt(12.5));
  });
  it('statistics skip NaN and return NaN on empty selection', () => {
    const r = makeRecording({ steps: 4, extra: { e: (i) => (i === 1 ? Number.NaN : i) } });
    expect(maxOf(r, 'e')).toBe(3);
    expect(minOf(r, 'e')).toBe(0);
    expect(meanOf(r, 'e')).toBeCloseTo(5 / 3);
    expect(maxOf(r, 'e', { t0: 100 })).toBeNaN();
    expect(meanOf(r, 'e', { t0: 100 })).toBeNaN();
  });
  it('finalValue', () => {
    expect(finalValue(ramp, 'comHeight')).toBe(9);
    expect(finalValue(makeRecording({ steps: 0 }), 'comHeight')).toBeNaN();
  });
  it('trackOf resolves extras and rejects unknown names helpfully', () => {
    const r = makeRecording({ steps: 3, extra: { mine: (i) => i * 2 } });
    expect(Array.from(trackOf(r, 'mine'))).toEqual([0, 2, 4]);
    expect(() => trackOf(r, 'nope')).toThrow(/Available:.*comHeight.*mine/);
  });
});

describe('settleTime', () => {
  const r = makeRecording({ steps: 10, tracks: { maxPartSpeed: (i) => [5, 4, 3, 0.02, 0.5, 0.01, 0.02, 0.01, 0, 0.03][i]! } });
  it('is the time after the last out-of-band sample', () => {
    expect(settleTime(r, 'maxPartSpeed', 0, 0.1)).toBeCloseTo(0.5); // last out at index 4 -> settles at index 5
  });
  it('is 0 when always inside and Infinity when it ends outside', () => {
    expect(settleTime(r, 'maxPartSpeed', -1, 10)).toBe(0);
    const bad = makeRecording({ steps: 5, tracks: { maxPartSpeed: (i) => (i === 4 ? 1 : 0) } });
    expect(settleTime(bad, 'maxPartSpeed', 0, 0.1)).toBe(Infinity);
  });
  it('treats NaN as outside the band', () => {
    const n = makeRecording({ steps: 4, tracks: { maxPartSpeed: (i) => (i === 2 ? Number.NaN : 0) } });
    expect(settleTime(n, 'maxPartSpeed', 0, 1)).toBeCloseTo(0.3);
  });
});

describe('posture metrics', () => {
  const seq = ['upright', 'upright', 'crouched', 'other', 'prone', 'prone', 'prone', 'prone'] as const;
  const r = makeRecording({ steps: 8, posture: (i) => seq[i]!, tracks: { comHeight: (i) => [1, 1, 0.9, 0.8, 0.2, 0.2, 0.2, 0.2][i]! } });
  it('timeUpright counts upright and crouched', () => {
    expect(timeUpright(r)).toBeCloseTo(0.3);
    expect(timeUpright(r, { t0: 0.2 })).toBeCloseTo(0.1);
  });
  it('postureAt clamps and finalPosture', () => {
    expect(postureAt(r, 0)).toBe('upright');
    expect(postureAt(r, 0.2)).toBe('crouched');
    expect(postureAt(r, 99)).toBe('prone');
    expect(postureAt(r, -1)).toBe('upright');
    expect(finalPosture(r)).toBe('prone');
    expect(postureAt(makeRecording({ steps: 0 }), 1)).toBe('other');
  });
  it('postureSequence run-length encodes', () => {
    const s = postureSequence(r);
    expect(s.map((x) => [x.posture, x.steps])).toEqual([['upright', 2], ['crouched', 1], ['other', 1], ['prone', 4]]);
    expect(s[3]!.start).toBeCloseTo(0.4);
    expect(s[3]!.duration).toBeCloseTo(0.4);
    expect(postureSequence(makeRecording({ steps: 0 }))).toEqual([]);
  });
  it('fellStep/fellAt use lying postures and the COM height fraction', () => {
    expect(fellStep(r)).toBe(4); // prone at 4; height rule (0.5*1) also reaches it at 4
    expect(fellAt(r)).toBeCloseTo(0.4);
    expect(fellStep(r, { fraction: 0 })).toBe(4);
    const heightOnly = makeRecording({ steps: 6, tracks: { comHeight: (i) => [1, 0.9, 0.6, 0.4, 0.3, 0.3][i]! } });
    expect(fellStep(heightOnly)).toBe(3);
    expect(fellStep(heightOnly, { standingHeight: 2 })).toBe(1);
    expect(fellStep(makeRecording({ steps: 5 }))).toBe(-1);
    expect(fellAt(makeRecording({ steps: 5 }))).toBe(Infinity);
    expect(fellStep(makeRecording({ steps: 4, posture: (i) => (i === 2 ? 'seated' : 'upright') }))).toBe(2);
  });
});

describe('body metrics', () => {
  // foot_l moves along +x by 0.1 m per step, and up 1 m at step 5; pelvis stays
  const bodies = [body('pelvis'), body('foot_l', 0, 'character', 1), body('foot_l', 1, 'character', 1), body('ground', -1, 'static')];
  const r = makeRecording({
    steps: 10,
    bodies,
    pos: (b, i) => (b === 1 ? [0.1 * i, i >= 5 ? 1 : 0, 0] : b === 3 ? [0, -0.5, 0] : [0, 1, 0]),
  });
  it('bodyTrack extracts one component', () => {
    expect(bodyTrack(r, 'foot_l', 'x')[4]).toBeCloseTo(0.4);
    expect(bodyTrack(r, 'foot_l', 'x', { character: 1 })[4]).toBe(0);
    expect(bodyTrack(r, 'pelvis', 'qw')[0]).toBe(1);
    expect(() => bodyTrack(r, 'nope', 'x')).toThrow(/No body named "nope"/);
    expect(bodyIndex(r, 'foot_l', 1)).toBe(2);
  });
  it('displacement 3D and horizontal', () => {
    expect(displacement(r, 'foot_l', 0, 0.4)).toBeCloseTo(0.4);
    expect(displacement(r, 'foot_l', 0.4, 0.5)).toBeCloseTo(Math.hypot(0.1, 1));
    expect(displacement(r, 'foot_l', 0.4, 0.5, { horizontal: true })).toBeCloseTo(0.1);
    expect(displacement(r, 'pelvis', 0, 0.9)).toBe(0);
  });
  it('pathLength and maxSpeedOfBody', () => {
    expect(pathLength(r, 'foot_l', { t0: 0, t1: 0.5 })).toBeCloseTo(0.4);
    expect(pathLength(r, 'foot_l')).toBeCloseTo(0.4 + Math.hypot(0.1, 1) + 0.4);
    expect(pathLength(r, 'foot_l', undefined, { horizontal: true })).toBeCloseTo(0.9);
    expect(maxSpeedOfBody(r, 'foot_l')).toBeCloseTo(Math.hypot(0.1, 1) / 0.1);
    expect(maxSpeedOfBody(r, 'pelvis')).toBe(0);
  });
  it('lowestBodyHeight ignores static bodies; countNonFinitePoses', () => {
    expect(lowestBodyHeight(r)).toBe(0);
    expect(countNonFinitePoses(r)).toBe(0);
    const bad = makeRecording({ steps: 2 });
    bad.poses[3] = Number.NaN;
    expect(countNonFinitePoses(bad)).toBe(1);
  });
});

describe('events', () => {
  const r = makeRecording({
    steps: 20,
    events: [
      { step: 2, type: 'push', source: 'scenario' },
      { step: 5, type: 'step', source: 'char0:walk' },
      { step: 9, type: 'step', source: 'char0:walk', data: { foot: 'l' } },
      { step: 12, type: 'step', source: 'char1:walk' },
    ],
  });
  it('counts and times', () => {
    expect(countEvents(r, 'step')).toBe(3);
    expect(countEvents(r, 'step', 'char0:walk')).toBe(2);
    expect(countEvents(r, 'step', 'walk')).toBe(3);
    expect(countEvents(r, 'nothing')).toBe(0);
    expect(eventTimes(r, 'step').map((t) => +t.toFixed(2))).toEqual([0.5, 0.9, 1.2]);
    expect(firstEvent(r, 'step', 'char0:walk')?.step).toBe(5);
    expect(firstEvent(r, 'nothing')).toBeUndefined();
  });
});
