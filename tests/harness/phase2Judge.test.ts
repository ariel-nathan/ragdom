/**
 * Mechanical self-test of the phase 2 judge: synthetic recordings with known behaviour must be
 * classified exactly as constructed (the judge never sees a balance controller).
 */
import { describe, expect, it } from 'vitest';
import type { Posture } from '../../src/sensors/types.js';
import type { RecordedEvent } from '../../src/harness/index.js';
import { ALL_SCENARIOS } from '../../src/harness/index.js';
import { analyseRun, detectContactSteps, percentile, segmentDistance } from '../../src/harness/scenarios/phase2/judge.js';
import { directionVector, motionChecks, pushScenario, randomPushParams, recoveryChecks } from '../../src/harness/scenarios/phase2/scenarios.js';
import { PHASE2_SCENARIOS, SEEDS } from '../../src/harness/scenarios/phase2/index.js';
import { aggregate, renderHtml, stableCheckName } from '../../src/harness/scenarios/phase2/report.js';
import { buildSummary } from '../../src/harness/report.js';
import { body, makeRecording } from './helpers.js';

const DT = 1 / 60;
const frames = (t: number): number => Math.round(t / DT);

interface Move {
  readonly foot: 'l' | 'r';
  readonly t0: number;
  readonly t1: number;
  readonly dz: number;
  /** The foot slides along the ground (stays in contact) instead of lifting. */
  readonly slide?: boolean;
  /** Peak sole clearance (m) of the lift. Default 0.065. */
  readonly lift?: number;
}

interface Synth {
  readonly moves?: readonly Move[];
  /** Foot lateral positions at the start (x). Default +-0.09 (left foot on +x). */
  readonly xL?: number;
  readonly xR?: number;
  readonly events?: readonly { t: number; type: string; data?: Record<string, number | string | boolean> }[];
  /** Time (s) from which the COM is still. Default 2.5. */
  readonly stillAt?: number;
  /** Pelvis falls from this time on (s). */
  readonly fallAt?: number;
  readonly duration?: number;
  readonly J?: number;
  /** Shin offset making the legs overlap. */
  readonly shinOverlap?: boolean;
  readonly probeBehavioursMs?: number;
}

function synth(o: Synth = {}) {
  const steps = frames(o.duration ?? 6);
  const bodies = [
    body('c0.pelvis', 0, 'character', 0, { kind: 'box', halfExtents: [0.16, 0.085, 0.1] }),
    body('c0.foot_l', 0, 'character', 1, { kind: 'box', halfExtents: [0.045, 0.035, 0.13] }),
    body('c0.foot_r', 0, 'character', 2, { kind: 'box', halfExtents: [0.045, 0.035, 0.13] }),
    body('c0.shin_l', 0, 'character', 3, { kind: 'capsule', halfHeight: 0.17, radius: 0.05 }),
    body('c0.shin_r', 0, 'character', 4, { kind: 'capsule', halfHeight: 0.17, radius: 0.05 }),
    body('ground', -1, 'static', -1, { kind: 'box', halfExtents: [50, 0.5, 50] }),
  ];
  const moves = o.moves ?? [];
  const xL = o.xL ?? 0.09;
  const xR = o.xR ?? -0.09;
  const footZ = (foot: 'l' | 'r', t: number): number => {
    let z = 0;
    for (const m of moves) if (m.foot === foot) z += m.dz * Math.min(1, Math.max(0, (t - m.t0) / (m.t1 - m.t0)));
    return z;
  };
  const airborne = (foot: 'l' | 'r', t: number): boolean => moves.some((m) => m.foot === foot && !m.slide && t >= m.t0 && t < m.t1);
  const clearance = (foot: 'l' | 'r', t: number): number => {
    const m = moves.find((k) => k.foot === foot && !k.slide && t >= k.t0 && t < k.t1);
    return m ? (m.lift ?? 0.065) : 0;
  };
  const fellAt = o.fallAt ?? Number.POSITIVE_INFINITY;
  const pelvisY = (t: number): number => (t < fellAt ? 0.985 : Math.max(0.15, 0.985 - (t - fellAt) * 2));
  const posOf = (b: number, i: number): [number, number, number] => {
    const t = i * DT;
    switch (b) {
      case 0:
        return [0, pelvisY(t), footZ('l', t) / 2 + footZ('r', t) / 2];
      case 1:
        return [xL, 0.035 + clearance('l', t), footZ('l', t)];
      case 2:
        return [xR, 0.035 + clearance('r', t), footZ('r', t)];
      case 3:
        return [o.shinOverlap ? 0 : xL, 0.3, footZ('l', t)];
      case 4:
        return [o.shinOverlap ? 0.02 : xR, 0.3, footZ('r', t)];
      default:
        return [0, -0.5, 0];
    }
  };
  const still = o.stillAt ?? 2.5;
  const events: RecordedEvent[] = (o.events ?? []).map((e) => ({ step: frames(e.t), type: e.type, source: 'char0:bodyBalance', ...(e.data ? { data: e.data } : {}) }));
  return makeRecording({
    steps,
    dt: DT,
    bodies,
    pos: posOf,
    posture: (i): Posture => (i * DT >= fellAt + 0.3 ? 'supine' : 'upright'),
    tracks: { comSpeed: (i) => (i * DT < still ? 0.3 : 0.01), stabilityMargin: () => 0.05, maxPartSpeed: (i) => (i * DT < still ? 0.5 : 0.02), assistForce: () => 5 },
    extra: {
      footContactL: (i) => (airborne('l', i * DT) ? 0 : 1),
      footContactR: (i) => (airborne('r', i * DT) ? 0 : 1),
      footTouchL: (i) => (airborne('l', i * DT) ? 0 : 1),
      footTouchR: (i) => (airborne('r', i * DT) ? 0 : 1),
      footClearL: (i) => clearance('l', i * DT),
      footClearR: (i) => clearance('r', i * DT),
      facingX: () => 0,
      facingZ: () => 1,
      behavioursMs: () => o.probeBehavioursMs ?? 0.002,
    },
    events,
  }) as ReturnType<typeof makeRecording> & { meta?: Record<string, number | string | boolean> };
}

function withMeta<T extends object>(rec: T, meta: Record<string, number | string | boolean>): T {
  return { ...rec, meta };
}

const META = { tFirst: 1, tLast: 1, J: 45, part: 'spine_upper', p2kind: 'push', dir: 0 };

const twoStepRecovery: Synth = {
  moves: [
    { foot: 'l', t0: 1.25, t1: 1.55, dz: 0.3 },
    { foot: 'r', t0: 1.65, t1: 1.95, dz: 0.3 },
  ],
  events: [
    { t: 1.25, type: 'step', data: { foot: 'l', x: 0.09, z: 0.3, length: 0.3 } },
    { t: 1.55, type: 'footDown', data: { foot: 'l', x: 0.09, z: 0.3 } },
    { t: 1.65, type: 'step', data: { foot: 'r', x: -0.09, z: 0.3, length: 0.3 } },
    { t: 1.95, type: 'footDown', data: { foot: 'r', x: -0.09, z: 0.3 } },
  ],
  stillAt: 2.2,
};

describe('judge: classification of synthetic runs', () => {
  it('a run that recovers in two steps is classified as recovered with 2 steps, events agreeing with contacts', () => {
    const rec = withMeta(synth(twoStepRecovery), META);
    const a = analyseRun(rec);
    expect(a.outcome).toBe('recovered');
    expect(a.stepsEvents).toBe(2);
    expect(a.stepsContacts).toBe(2);
    expect(a.phantomSteps).toBe(0);
    expect(a.unreportedSteps).toBe(0);
    expect(a.recoveryTime).toBeGreaterThan(1.0);
    expect(a.recoveryTime).toBeLessThan(1.5);
    expect(a.stance.crossed).toBe(false);
    expect(a.stance.width).toBeCloseTo(0.18, 2);
    expect(a.motion.stepLengthMin).toBeCloseTo(0.3, 1);
    expect(a.motion.swingMin).toBeCloseTo(0.3, 1);
    expect(a.landingErrors.every((e) => e < 0.02)).toBe(true);
    // and the full push-045 scenario judgement passes (1-3 steps within 3 s)
    const sc = pushScenario(0, 45);
    const checks = sc.evaluate(rec);
    expect(checks.filter((c) => !c.pass).map((c) => c.name)).toEqual([]);
  });

  it('counts by band: the same run fails the 0-step band of a 15 N·s push', () => {
    const a = analyseRun(withMeta(synth(twoStepRecovery), { ...META, J: 15 }));
    const checks = recoveryChecks(a, { within: 2, steps: [0, 0], fallAllowed: false });
    expect(checks.filter((c) => !c.pass).map((c) => c.name)).toEqual(['steps taken (max)']);
  });

  it('catches crossed feet', () => {
    const rec = withMeta(synth({ ...twoStepRecovery, xL: -0.09, xR: 0.09 }), META);
    const a = analyseRun(rec);
    expect(a.outcome).toBe('recovered');
    expect(a.stance.crossed).toBe(true);
    const failed = pushScenario(0, 45).evaluate(rec).filter((c) => !c.pass).map((c) => c.name);
    expect(failed).toContain('final stance: feet not crossed (left foot on the left)');
  });

  it('flags a fake that emits step events without moving the feet', () => {
    const rec = withMeta(
      synth({
        events: twoStepRecovery.events,
        stillAt: 2.2,
      }),
      META,
    );
    const a = analyseRun(rec);
    expect(a.stepsEvents).toBe(2);
    expect(a.stepsContacts).toBe(0);
    expect(a.phantomSteps).toBe(2);
    const failed = motionChecks(a).filter((c) => !c.pass).map((c) => c.name);
    expect(failed).toContain('step events without foot motion');
  });

  it('step classification: counted vs quality target; a low 0.18 s step counts but misses the quality target', () => {
    const low = analyseRun(
      withMeta(
        synth({ moves: [{ foot: 'l', t0: 1.25, t1: 1.43, dz: 0.3, lift: 0.03 }], events: [{ t: 1.25, type: 'step', data: { foot: 'l', x: 0.09, z: 0.3, length: 0.3 } }], stillAt: 2 }),
        META,
      ),
    );
    expect(low.stepsContacts).toBe(1);
    expect(low.stepsQuality).toBe(0);
    expect(low.shuffles).toBe(0);
    expect(low.steps[0]!.peakClearance).toBeCloseTo(0.03, 3);
    expect(low.steps[0]!.airTime).toBeCloseTo(0.18, 2);
    const good = analyseRun(withMeta(synth(twoStepRecovery), META));
    expect(good.stepsQuality).toBe(2);
  });

  it('a shuffle (foot slides 12 cm without leaving the ground, or hops 1 cm) is a shuffle, reported separately and not a phantom step', () => {
    const slide = analyseRun(
      withMeta(
        synth({ moves: [{ foot: 'l', t0: 1.25, t1: 1.5, dz: 0.12, slide: true }], events: [{ t: 1.25, type: 'step', data: { foot: 'l', x: 0.09, z: 0.12, length: 0.12 } }], stillAt: 2 }),
        META,
      ),
    );
    expect(slide.stepsContacts).toBe(0);
    expect(slide.shuffles).toBe(1);
    expect(slide.phantomSteps).toBe(0);
    expect(slide.unreportedSteps).toBe(0);
    expect(slide.stepsEvents).toBe(1);
    const hop = analyseRun(withMeta(synth({ moves: [{ foot: 'l', t0: 1.25, t1: 1.45, dz: 0.2, lift: 0.01 }], stillAt: 2 }), META));
    expect(hop.stepsContacts).toBe(0);
    expect(hop.shuffles).toBe(1);
    // a 10 N·s style run (0 steps allowed) fails on the shuffle; the 30 N·s band's minimum is not met by a shuffle
    const checks = recoveryChecks(slide, { within: 3, steps: [1, 3], fallAllowed: false });
    expect(checks.filter((c) => !c.pass).map((c) => c.name)).toContain('steps taken (min)');
    expect(recoveryChecks(slide, { within: 2, steps: [0, 0], fallAllowed: false }).filter((c) => !c.pass).map((c) => c.name)).toContain('steps taken (max)');
    // a foot that only twitches by 1 cm is neither
    const twitch = analyseRun(withMeta(synth({ moves: [{ foot: 'l', t0: 1.25, t1: 1.5, dz: 0.01, slide: true }], stillAt: 2 }), META));
    expect(twitch.shuffles).toBe(0);
    expect(twitch.stepsContacts).toBe(0);
  });

  it('uses the net assist wrench when the recording has it, and reports the sums as information', () => {
    const rec = synth(twoStepRecovery);
    const n = rec.steps;
    const withNet = {
      ...rec,
      meta: META,
      tracks: { ...rec.tracks, extra: { ...rec.tracks.extra, assistNetForce: new Float32Array(n).fill(1), assistNetTorque: new Float32Array(n).fill(2) } },
    };
    const a = analyseRun(withNet);
    expect(a.assistNet).toBe(true);
    expect(a.assist.forcePeakFraction).toBeCloseTo(1 / a.bodyWeightN, 6);
    expect(a.assist.torqueMean).toBeCloseTo(2, 5);
    expect(a.assistInternal.forcePeakFraction).toBeCloseTo(5 / a.bodyWeightN, 6);
    const plain = analyseRun(withMeta(rec, META));
    expect(plain.assistNet).toBe(false);
    expect(plain.assist.forcePeakFraction).toBeCloseTo(5 / plain.bodyWeightN, 6);
  });

  it('flags foot lift-offs that have no step event', () => {
    const a = analyseRun(withMeta(synth({ moves: twoStepRecovery.moves, stillAt: 2.2 }), META));
    expect(a.stepsEvents).toBe(0);
    expect(a.stepsContacts).toBe(2);
    expect(a.unreportedSteps).toBe(2);
    expect(motionChecks(a).filter((c) => !c.pass).map((c) => c.name)).toContain('foot lift-offs without step event');
  });

  it('classifies falls: no balanceLost is unclean, a step attempt plus balanceLost before the fall is clean', () => {
    const unclean = analyseRun(withMeta(synth({ fallAt: 1.5, stillAt: 9 }), { ...META, J: 150 }));
    expect(unclean.outcome).toBe('fell-unclean');
    expect(unclean.summary).toBe('fell, 0 steps, 0 steps attempted, no balanceLost');
    const clean = analyseRun(
      withMeta(
        synth({
          moves: [{ foot: 'l', t0: 1.2, t1: 1.45, dz: 0.4 }],
          events: [
            { t: 1.2, type: 'step', data: { foot: 'l', x: 0.09, z: 0.4, length: 0.4 } },
            { t: 1.4, type: 'balanceLost', data: { reason: 'capture point outside reach' } },
          ],
          fallAt: 1.6,
          stillAt: 9,
        }),
        { ...META, J: 150 },
      ),
    );
    expect(clean.outcome).toBe('fell-clean');
    expect(clean.balanceLostReason).toBe('capture point outside reach');
    const late = analyseRun(
      withMeta(
        synth({
          moves: [{ foot: 'l', t0: 1.2, t1: 1.45, dz: 0.4 }],
          events: [
            { t: 1.2, type: 'step', data: { foot: 'l', x: 0.09, z: 0.4, length: 0.4 } },
            { t: 2.5, type: 'balanceLost', data: { reason: 'too late' } },
          ],
          fallAt: 1.6,
          stillAt: 9,
        }),
        { ...META, J: 150 },
      ),
    );
    expect(late.outcome).toBe('fell-unclean');
    expect(late.summary).toContain('balanceLost after the fall began');
    // the band that allows falling accepts the clean fall only
    expect(recoveryChecks(clean, { within: 4.5, steps: [0, 99], fallAllowed: true }).every((c) => c.pass)).toBe(true);
    expect(recoveryChecks(unclean, { within: 4.5, steps: [0, 99], fallAllowed: true }).some((c) => !c.pass)).toBe(true);
    expect(recoveryChecks(clean, { within: 3, steps: [1, 3], fallAllowed: false }).some((c) => !c.pass)).toBe(true);
  });

  it('classifies a run that never settles', () => {
    const a = analyseRun(withMeta(synth({ stillAt: 99 }), META));
    expect(a.outcome).toBe('unsettled');
    expect(a.summary).toMatch(/not recovered by the end/);
  });

  it('measures leg interpenetration and rejects overlapping shins', () => {
    const ok = analyseRun(withMeta(synth(twoStepRecovery), META));
    expect(ok.motion.legGapMin).toBeGreaterThan(0.03);
    const bad = analyseRun(withMeta(synth({ ...twoStepRecovery, shinOverlap: true }), META));
    expect(bad.motion.legGapMin).toBeLessThan(-0.05);
    expect(motionChecks(bad).filter((c) => !c.pass).map((c) => c.name)).toContain('leg-leg clearance (min surface gap)');
  });

  it('flags a step that is too short or too fast', () => {
    const rec = withMeta(synth({ moves: [{ foot: 'l', t0: 1.25, t1: 1.35, dz: 0.05 }], events: [{ t: 1.25, type: 'step', data: { foot: 'l', x: 0.09, z: 0.05, length: 0.05 } }, { t: 1.35, type: 'footDown', data: { foot: 'l', x: 0.09, z: 0.05 } }], stillAt: 2 }), META);
    const failed = motionChecks(analyseRun(rec)).filter((c) => !c.pass).map((c) => c.name);
    expect(failed).toContain('shortest step length');
    expect(failed).toContain('shortest swing duration');
  });

  it('requires the probe tracks', () => {
    const rec = makeRecording({ steps: 10, dt: DT, bodies: [body('c0.pelvis'), body('c0.foot_l', 0, 'character', 1), body('c0.foot_r', 0, 'character', 2)] });
    expect(() => analyseRun(rec)).toThrow(/phase2Probe/);
  });

  it('reports the behaviour cost from the probe track', () => {
    const a = analyseRun(withMeta(synth({ ...twoStepRecovery, probeBehavioursMs: 0.2 }), META));
    expect(a.behavioursMsMean).toBeCloseTo(0.2, 3);
    const checks = pushScenario(0, 45).evaluate(withMeta(synth({ ...twoStepRecovery, probeBehavioursMs: 0.2 }), META));
    expect(checks.find((c) => c.name === 'behaviours cost per step (mean)')?.pass).toBe(false);
  });
});

describe('judge: helpers', () => {
  it('segmentDistance handles crossing, parallel and end-point cases', () => {
    expect(segmentDistance([0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0])).toBeCloseTo(1);
    expect(segmentDistance([0, 0, 0], [1, 0, 0], [0.5, -1, 0], [0.5, 1, 0])).toBeCloseTo(0);
    expect(segmentDistance([0, 0, 0], [1, 0, 0], [3, 0, 0], [4, 0, 0])).toBeCloseTo(2);
    expect(segmentDistance([0, 0, 0], [0, 0, 0], [3, 4, 0], [3, 4, 0])).toBeCloseTo(5);
  });
  it('percentile', () => {
    expect(percentile([1, 2, 3, 4, 5, 6, 7, 8, 9, 10], 95)).toBe(10);
    expect(percentile([], 50)).toBeNaN();
  });
  it('detectContactSteps ignores one-frame blips', () => {
    const rec = synth({ moves: [{ foot: 'l', t0: 1.0, t1: 1.0 + DT, dz: 0.01 }] });
    expect(detectContactSteps(rec, 0, { l: 1, r: 2 })).toHaveLength(0);
  });
  it('directionVector uses the character frame (0 forward, 90 toward the left)', () => {
    expect(directionVector(0)[2]).toBeCloseTo(1);
    expect(directionVector(90)[0]).toBeCloseTo(1);
    expect(directionVector(180)[2]).toBeCloseTo(-1);
    expect(directionVector(0, Math.PI / 2)[0]).toBeCloseTo(1);
  });
});

describe('phase 2 suite structure', () => {
  it('has the families and sizes the spec asks for', () => {
    const names = PHASE2_SCENARIOS.map((s) => s.name);
    expect(new Set(names).size).toBe(names.length);
    expect(names).toContain('stand-quiet-30s');
    expect(names.filter((n) => n.startsWith('push-'))).toHaveLength(64);
    expect(names.filter((n) => n.startsWith('hit-'))).toHaveLength(40);
    expect(names.filter((n) => n.startsWith('shove-'))).toHaveLength(4);
    expect(names.filter((n) => n.startsWith('double-push-'))).toHaveLength(8);
    expect(names.filter((n) => n.startsWith('random-'))).toHaveLength(200);
    expect(names).toContain('ledge');
    expect(PHASE2_SCENARIOS.every((s) => s.tags.includes('phase2'))).toBe(true);
    expect(ALL_SCENARIOS.length).toBeGreaterThanOrEqual(PHASE2_SCENARIOS.length + 21);
    expect(SEEDS).toEqual([1, 2, 3]);
  });
  it('random pushes are a pure function of the index', () => {
    expect(randomPushParams(17)).toEqual(randomPushParams(17));
    const p = randomPushParams(3).pushes[0]!;
    expect(p.J).toBeGreaterThanOrEqual(10);
    expect(p.J).toBeLessThanOrEqual(90);
    expect(p.t).toBeGreaterThanOrEqual(1);
    expect(p.t).toBeLessThanOrEqual(3);
  });
});

describe('phase 2 report', () => {
  const run = (name: string, seed: number, pass: boolean, rec: ReturnType<typeof synth>, meta: Record<string, number | string | boolean>) => {
    const r = withMeta(rec, meta);
    return { scenario: name, seed, pass, checks: [{ name: 'outcome [x] (need recovered)', pass, value: pass ? 1 : 0, limit: 1, unit: '', op: '==' as const }], wallMs: 1, recording: { steps: 10 } as never, analysis: analyseRun(r), meta };
  };
  it('aggregates an envelope, diffs against a previous summary and renders self-contained HTML', () => {
    const good = run('push-000-45', 1, true, synth(twoStepRecovery), { ...META, dir: 0, J: 45, p2kind: 'push' });
    const bad = run('push-000-100', 1, false, synth({ fallAt: 1.5, stillAt: 9 }), { ...META, dir: 0, J: 100, p2kind: 'push' });
    const mk = (rs: typeof good[]) => buildSummary(rs, new Map(), '2026-01-01T00:00:00Z', new Map(rs.map((r) => [`${r.scenario}#${r.seed}`, { meta: r.meta, analysis: JSON.parse(JSON.stringify(r.analysis)) }])));
    const prev = mk([good, { ...bad, pass: true }]);
    const now = mk([good, bad]);
    const rep = aggregate(JSON.parse(JSON.stringify(now)), JSON.parse(JSON.stringify(prev)));
    const cell45 = rep.envelope.find((c) => c.impulse === 45)!;
    expect(cell45.cls).toBe('steps');
    expect(cell45.steps).toBe(2);
    expect(rep.envelope.find((c) => c.impulse === 100)!.cls).toBe('failed');
    expect(rep.diff?.regressions.map((r) => r.key)).toEqual(['push-000-100#1']);
    const html = renderHtml(rep);
    expect(html).toContain('Regressions');
    expect(html).toContain('<svg');
    expect(html).not.toMatch(/(?:src|href)="https?:\/\/(?!localhost)/);
    expect(html).not.toMatch(/<script|<link/);
    expect(stableCheckName('outcome [fell, 0 steps] (need recovered)')).toBe('outcome (need recovered)');
  });
});
