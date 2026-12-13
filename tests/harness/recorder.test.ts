import { describe, expect, it } from 'vitest';
import { POSE_STRIDE } from '../../src/core/types.js';
import { HUMANOID } from '../../src/rig/index.js';
const NB = HUMANOID.parts.length + 1;
import { Recorder, flatGround, goLimp, spawnStanding } from '../../src/harness/index.js';
import { FakeWorld, createFakeWorld } from './fakeWorld.js';

async function world(opts = {}): Promise<FakeWorld> {
  const w = await createFakeWorld(opts);
  flatGround(w);
  spawnStanding(w);
  return w;
}

describe('Recorder', () => {
  it('produces correctly shaped arrays', async () => {
    const w = await world();
    const rec = new Recorder(w, { scenario: 's', seed: 3, expectedSteps: 10 });
    for (let i = 0; i < 25; i++) {
      w.step();
      rec.capture();
    }
    const r = rec.finish();
    expect(r.steps).toBe(25);
    expect(r.seed).toBe(3);
    expect(r.scenario).toBe('s');
    expect(r.bodies.length).toBe(NB); // humanoid parts + ground
    expect(r.bodies[0]!.role).toBe('character');
    expect(r.bodies[NB - 1]!.role).toBe('static');
    expect(r.poses.length).toBe(25 * NB * POSE_STRIDE);
    expect(r.posture.length).toBe(25);
    expect(r.tracks.comHeight.length).toBe(25);
    for (const k of ['comSpeed', 'uprightness', 'stabilityMargin', 'maxPartSpeed', 'maxJointSeparation', 'maxLimitViolationDeg', 'assistForce', 'stepMs'] as const) {
      expect(r.tracks[k].length).toBe(25);
    }
    expect(Object.keys(r.tracks.extra)).toEqual(expect.arrayContaining(['maxPenetration', 'rmsPoseErrorDeg', 'assistTorque', 'footSlip']));
    expect(r.tracks.comHeight[0]).toBeGreaterThan(0.8);
    expect(r.tracks.stepMs[3]).toBeCloseTo(0.05);
    // pose of the ground body (index 7) is constant and correct
    const o = 24 * NB * POSE_STRIDE + (NB - 1) * POSE_STRIDE;
    expect(r.poses[o + 1]).toBeCloseTo(-0.5);
    expect(r.posture[0]).toBe('upright');
  });

  it('grows beyond expectedSteps without losing data', async () => {
    const w = await world();
    const rec = new Recorder(w, { scenario: 's', seed: 1, expectedSteps: 4 });
    for (let i = 0; i < 100; i++) {
      rec.track('t', i);
      w.step();
      rec.capture();
    }
    const r = rec.finish();
    expect(r.steps).toBe(100);
    expect(Array.from(r.tracks.extra.t!.slice(0, 5))).toEqual([0, 1, 2, 3, 4]);
    expect(r.tracks.extra.t![99]).toBe(99);
    expect(r.poses.length).toBe(100 * NB * POSE_STRIDE);
  });

  it('samples diagnostics every N steps and holds the last value in between', async () => {
    const w = await world();
    const c = w.fakeCharacters[0]!;
    const rec = new Recorder(w, { scenario: 's', seed: 1, diagnosticsEvery: 5 });
    for (let i = 0; i < 20; i++) {
      c.omega = i * 0.001; // diagnostics depend on omega -> changes every step
      rec.capture();
    }
    const r = rec.finish();
    expect(c.diagnosticsCalls).toBe(4);
    const j = r.tracks.maxJointSeparation;
    expect(j[1]).toBe(j[0]);
    expect(j[4]).toBe(j[0]);
    expect(j[5]).not.toBe(j[4]);
    expect(j[9]).toBe(j[5]);
  });

  it('calls diagnostics every step by default', async () => {
    const w = await world();
    const rec = new Recorder(w, { scenario: 's', seed: 1 });
    for (let i = 0; i < 7; i++) rec.capture();
    expect(w.fakeCharacters[0]!.diagnosticsCalls).toBe(7);
  });

  it('throws a clear error when the body list changes mid-recording', async () => {
    const w = await world();
    const rec = new Recorder(w, { scenario: 's', seed: 1 });
    rec.capture();
    w.addProp({ shape: { kind: 'sphere', radius: 0.1 }, mass: 1 });
    expect(() => rec.capture()).toThrow(/bodies changed while recording/);
  });

  it('requires a character and cannot be used after finish', async () => {
    const empty = await createFakeWorld();
    expect(() => new Recorder(empty, { scenario: 's', seed: 1 })).toThrow(/no character/);
    const w = await world();
    const rec = new Recorder(w, { scenario: 's', seed: 1 });
    rec.capture();
    rec.finish();
    expect(() => rec.capture()).toThrow(/already finished/);
  });

  it('records behaviour events tagged with the character id, and scenario marks', async () => {
    const w = await world();
    const c = w.fakeCharacters[0]!;
    c.behaviours.start({
      id: 'emitter',
      doc: '',
      params: {},
      create: () => ({
        update(ctx) {
          if (ctx.time > 0.03) ctx.emit('ping', { n: 1 });
          return 'running';
        },
      }),
    });
    const rec = new Recorder(w, { scenario: 's', seed: 1 });
    for (let i = 0; i < 6; i++) {
      if (i === 1) rec.mark('hit', { part: 'chest' });
      w.step();
      rec.capture();
    }
    const r = rec.finish();
    expect(r.events.find((e) => e.type === 'hit')).toEqual({ step: 1, type: 'hit', source: 'scenario', data: { part: 'chest' } });
    const pings = r.events.filter((e) => e.type === 'ping');
    expect(pings.length).toBeGreaterThan(0);
    expect(pings[0]!.source).toBe('char0:emitter');
    expect(pings[0]!.data).toEqual({ n: 1 });
  });

  it('unset steps of an extra track read NaN; keepPoses=false drops poses only', async () => {
    const w = await world();
    const rec = new Recorder(w, { scenario: 's', seed: 1, keepPoses: false });
    for (let i = 0; i < 4; i++) {
      if (i === 2) rec.track('late', 5);
      rec.capture();
    }
    const r = rec.finish();
    expect(Array.from(r.tracks.extra.late!)).toEqual([Number.NaN, Number.NaN, 5, Number.NaN]);
    expect(r.poses.length).toBe(0);
    expect(r.tracks.comHeight.length).toBe(4);
  });

  it('the fake world behaves: a limp character falls, a prop bounces and settles', async () => {
    const w = await world();
    goLimp(w.characters[0]!);
    const prop = w.addProp({ shape: { kind: 'sphere', radius: 0.1 }, mass: 1, position: [2, 2, 0] });
    const rec = new Recorder(w, { scenario: 's', seed: 1 });
    for (let i = 0; i < 360; i++) {
      w.step();
      rec.capture();
    }
    const r = rec.finish();
    expect(r.posture[359]).toMatch(/prone|supine/);
    const pi = r.bodies.findIndex((b) => b.body === prop);
    const y = (i: number): number => r.poses[(i * r.bodies.length + pi) * POSE_STRIDE + 1]!;
    expect(y(0)).toBeLessThan(2);
    expect(y(359)).toBeCloseTo(0.1, 3);
    expect(Math.max(...Array.from({ length: 200 }, (_v, i) => y(i + 60)))).toBeGreaterThan(0.15); // it bounced
  });
});
