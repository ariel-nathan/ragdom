import { describe, expect, it } from 'vitest';
import {
  Recorder, bodyIndex, bodyTrack, countNonFinitePoses, decodeRecording, displacement, encodeRecording, lowestBodyHeight, flatGround, spawnStanding, runScenario, standStill,
} from '../../src/harness/index.js';
import { body, makeRecording } from './helpers.js';
import { createFakeWorld } from './fakeWorld.js';

describe('body lookup is independent of the world naming prefix', () => {
  const bodies = [
    { ...body('c0.pelvis', 0, 'character', 0), body: 0 },
    { ...body('c0.foot_l', 0, 'character', 1), body: 1 },
    { ...body('c1.foot_l', 1, 'character', 1), body: 2 },
    { ...body('ground', -1, 'static'), body: 3 },
    { ...body('c0.crate', -1, 'prop'), body: 4 },
  ];
  const r = makeRecording({ steps: 4, bodies, pos: (b, i) => [b === 1 ? i * 0.1 : b === 2 ? 5 : 0, 1, 0] });
  it('resolves bare part names among character bodies (lowest character by default)', () => {
    expect(bodyIndex(r, 'foot_l')).toBe(1);
    expect(bodyIndex(r, 'foot_l', 1)).toBe(2);
    expect(bodyIndex(r, 'pelvis')).toBe(0);
  });
  it('keeps exact names for statics/props and prefixed names; supports part indices', () => {
    expect(bodyIndex(r, 'ground')).toBe(3);
    expect(bodyIndex(r, 'c0.crate')).toBe(4);
    expect(bodyIndex(r, 'c1.foot_l')).toBe(2);
    expect(bodyIndex(r, 1)).toBe(1);
    expect(bodyIndex(r, 1, 1)).toBe(2);
    expect(() => bodyIndex(r, 'crate')).toThrow(/No body named/);
    expect(() => bodyIndex(r, 99)).toThrow(/part index/);
  });
  it('metrics accept bare names', () => {
    expect(displacement(r, 'foot_l', 0, 0.3)).toBeCloseTo(0.3);
    expect(bodyTrack(r, 'foot_l', 'x')[3]).toBeCloseTo(0.3);
    expect(bodyTrack(r, 'foot_l', 'x', { character: 1 })[3]).toBe(5);
  });
});

describe('meta, and checks that survive keepPoses=false', () => {
  it('Recorder.setMeta and the reserved meta mark round-trip through serialisation', async () => {
    const w = await createFakeWorld();
    flatGround(w);
    spawnStanding(w);
    const rec = new Recorder(w, { scenario: 's', seed: 1 });
    rec.setMeta({ a: 1 });
    rec.mark('meta', { b: 'two', c: true });
    rec.capture();
    const r = rec.finish();
    expect(r.meta).toEqual({ a: 1, b: 'two', c: true });
    expect(r.events).toEqual([]);
    expect(decodeRecording(encodeRecording(r)).meta).toEqual(r.meta);
    const none = makeRecording({ steps: 2 });
    expect(decodeRecording(encodeRecording(none)).meta).toBeUndefined();
  });
  it('pose-derived sanity values come from tracks when poses are not kept', async () => {
    const [r] = await runScenario(standStill, (s) => createFakeWorld({ seed: s }), { keepPoses: false });
    expect(r!.recording.poses.length).toBe(0);
    expect(lowestBodyHeight(r!.recording)).toBeGreaterThan(0);
    expect(countNonFinitePoses(r!.recording)).toBe(0);
    expect(r!.checks.find((c) => c.name.includes('lowest body'))?.pass).toBe(true);
    // feet-slide checks need poses and therefore fail loudly rather than pass silently
    expect(r!.checks.find((c) => c.name.includes('left foot slide'))?.pass).toBe(false);
  });
});
