import { describe, expect, it } from 'vitest';
import { POSE_STRIDE } from '../../src/core/types.js';
import { decodeRecording, decodeRecordingDetailed, encodeRecording, runScenario } from '../../src/harness/index.js';
import type { Recording } from '../../src/harness/index.js';
import type { BodyView } from '../../src/world/types.js';
import { standStill } from '../../src/harness/scenarios/standStill.js';
import { body, makeRecording } from './helpers.js';
import { createFakeWorld } from './fakeWorld.js';

const same = (a: ArrayBufferView, b: ArrayBufferView): boolean => Buffer.from(a.buffer, a.byteOffset, a.byteLength).equals(Buffer.from(b.buffer, b.byteOffset, b.byteLength));

function expectRoundTrip(a: Recording, b: Recording): void {
  expect(b.scenario).toBe(a.scenario);
  expect(b.seed).toBe(a.seed);
  expect(b.dt).toBe(a.dt);
  expect(b.steps).toBe(a.steps);
  expect(same(a.poses, b.poses)).toBe(true);
  expect(b.posture).toEqual(a.posture);
  expect(b.events).toEqual(a.events);
  for (const k of ['comHeight', 'comSpeed', 'uprightness', 'stabilityMargin', 'maxPartSpeed', 'maxJointSeparation', 'maxLimitViolationDeg', 'assistForce', 'stepMs'] as const) {
    expect(same(a.tracks[k], b.tracks[k])).toBe(true);
  }
  expect(Object.keys(b.tracks.extra)).toEqual(Object.keys(a.tracks.extra));
  for (const k of Object.keys(a.tracks.extra)) expect(same(a.tracks.extra[k]!, b.tracks.extra[k]!)).toBe(true);
  expect(b.bodies.length).toBe(a.bodies.length);
}

describe('serialisation', () => {
  it('round-trips a real fake-world recording bitwise', async () => {
    const [r] = await runScenario(standStill, (seed) => createFakeWorld({ seed }), { seeds: [2] });
    const bytes = encodeRecording(r!.recording);
    const back = decodeRecording(bytes);
    expectRoundTrip(r!.recording, back);
    expect(back.bodies).toEqual(r!.recording.bodies);
  });

  it('round-trips every shape kind with typed arrays, special floats and event data', () => {
    const shapes: BodyView['shape'][] = [
      { kind: 'capsule', halfHeight: 0.3, radius: 0.1 },
      { kind: 'box', halfExtents: [1, 2, 3] },
      { kind: 'sphere', radius: 0.5 },
      { kind: 'convexHull', points: Float32Array.from([0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1]) },
      { kind: 'mesh', vertices: Float32Array.from([0, 0, 0, 1, 0, 0, 0, 0, 1]), indices: Uint32Array.from([0, 1, 2, 4000000000]) },
      { kind: 'heightField', samples: 3, size: 6, heights: Float32Array.from([0, 1, 2, 3, 4, 5, 6, 7, 8.5]) },
    ];
    const bodies = shapes.map((shape, i) => ({ ...body(`b${i}`, i < 2 ? 0 : -1, i < 2 ? 'character' : 'static'), body: 10 + i, shape }));
    const r = makeRecording({
      steps: 12,
      bodies,
      pos: (b, i) => [b + i * 0.1234567, Math.fround(i / 3), -i],
      posture: (i) => (i < 4 ? 'upright' : i < 9 ? 'other' : 'side_r'),
      tracks: { stabilityMargin: (i) => (i === 3 ? -Infinity : i === 4 ? Number.NaN : i) },
      extra: { custom: (i) => i * 1.5 },
      events: [
        { step: 1, type: 'a', source: 'scenario' },
        { step: 5, type: 'b', source: 'char0:x', data: { n: 1, s: 'str', b: true, inf: Infinity, nan: Number.NaN } },
      ],
    });
    const decoded = decodeRecordingDetailed(encodeRecording(r));
    expectRoundTrip(r, decoded.recording);
    expect(decoded.approximatedBodies).toEqual([]);
    expect(decoded.recording.tracks.stabilityMargin[3]).toBe(-Infinity);
    expect(decoded.recording.tracks.stabilityMargin[4]).toBeNaN();
    const e = decoded.recording.events[1]!.data!;
    expect(e.inf).toBe(Infinity);
    expect(e.nan).toBeNaN();
    expect(e.s).toBe('str');
    for (let i = 0; i < shapes.length; i++) {
      const a = r.bodies[i]!;
      const b = decoded.recording.bodies[i]!;
      expect(b.body).toBe(a.body);
      expect(b.name).toBe(a.name);
      expect(b.role).toBe(a.role);
      expect(b.shape.kind).toBe(a.shape.kind);
    }
    const mesh = decoded.recording.bodies[4]!.shape;
    if (mesh.kind !== 'mesh') throw new Error('mesh expected');
    expect(mesh.indices).toBeInstanceOf(Uint32Array);
    expect(Array.from(mesh.indices)).toEqual([0, 1, 2, 4000000000]);
    const hf = decoded.recording.bodies[5]!.shape;
    if (hf.kind !== 'heightField') throw new Error('heightField expected');
    expect([hf.samples, hf.size, hf.heights[8]]).toEqual([3, 6, 8.5]);
    const hull = decoded.recording.bodies[3]!.shape;
    if (hull.kind !== 'convexHull') throw new Error('hull expected');
    expect(Array.from(hull.points)).toEqual([0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1]);
  });

  it('replaces oversized shapes by a bounding box and reports it', () => {
    const verts = Float32Array.from([-1, -2, -3, 4, 5, 6, 0, 0, 0]);
    const big = { ...body('terrain', -1, 'static'), shape: { kind: 'mesh', vertices: verts, indices: Uint32Array.from([0, 1, 2]) } as BodyView['shape'] };
    const hf = { ...body('hf', -1, 'static'), shape: { kind: 'heightField', samples: 2, size: 10, heights: Float32Array.from([1, -3, 2, 0]) } as BodyView['shape'] };
    const r = makeRecording({ steps: 2, bodies: [body('pelvis'), big, hf] });
    const d = decodeRecordingDetailed(encodeRecording(r, { maxShapeBytes: 8 }));
    expect(d.approximatedBodies).toEqual([1, 2]);
    expect(d.recording.bodies[1]!.shape).toEqual({ kind: 'box', halfExtents: [4, 5, 6] });
    expect(d.recording.bodies[2]!.shape).toEqual({ kind: 'box', halfExtents: [5, 3, 5] });
    expect(same(r.poses, d.recording.poses)).toBe(true);
  });

  it('round-trips a 10 000-step recording quickly', () => {
    const bodies = Array.from({ length: 17 }, (_v, i) => body(`p${i}`, 0, 'character', i));
    const r = makeRecording({
      steps: 10000,
      bodies,
      pos: (b, i) => [Math.sin(i * 0.01 + b), 1 + Math.cos(i * 0.02 * (b + 1)), i * 1e-3],
      posture: (i) => (i % 2500 < 1250 ? 'upright' : 'prone'),
      extra: { x: (i) => i },
    });
    const t0 = performance.now();
    const bytes = encodeRecording(r);
    const back = decodeRecording(bytes);
    expect(performance.now() - t0).toBeLessThan(3000);
    expectRoundTrip(r, back);
    expect(back.steps).toBe(10000);
    // size: 28 B per body per step + 4 B per track per step (+ small header)
    expect(bytes.length).toBeGreaterThan(10000 * 17 * POSE_STRIDE * 4);
    expect(bytes.length).toBeLessThan(10000 * (17 * 28 + 10 * 4) + 20000);
  });

  it('decodes from a Uint8Array view with a non-zero byte offset and from an ArrayBuffer', () => {
    const r = makeRecording({ steps: 5 });
    const bytes = encodeRecording(r);
    const padded = new Uint8Array(bytes.length + 7);
    padded.set(bytes, 7);
    expectRoundTrip(r, decodeRecording(padded.subarray(7)));
    expectRoundTrip(r, decodeRecording(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer));
  });

  it('handles an empty recording', () => {
    const r = makeRecording({ steps: 0 });
    expectRoundTrip(r, decodeRecording(encodeRecording(r)));
  });

  it('rejects garbage, wrong versions and truncated files with clear errors', () => {
    expect(() => decodeRecording(new Uint8Array(3))).toThrow(/too short/);
    expect(() => decodeRecording(new TextEncoder().encode('<!doctype html><html></html>'))).toThrow(/bad magic/);
    const good = encodeRecording(makeRecording({ steps: 5 }));
    const wrongVersion = good.slice();
    new DataView(wrongVersion.buffer).setUint32(4, 99, true);
    expect(() => decodeRecording(wrongVersion)).toThrow(/Unsupported recording version 99/);
    expect(() => decodeRecording(good.subarray(0, good.length - 10))).toThrow(/Corrupt recording/);
    expect(() => decodeRecording(good.subarray(0, 20))).toThrow(/Corrupt recording/);
  });
});
