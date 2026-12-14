/**
 * Mechanical self-test of the phase 2 judge: synthetic recordings with known behaviour must be
 * classified exactly as constructed (the judge never sees a balance controller).
 */
import { describe, expect, it } from 'vitest';
import type { Posture } from '../../src/sensors/types.js';
import type { RecordedEvent } from '../../src/harness/index.js';
import { ALL_SCENARIOS } from '../../src/harness/index.js';
import { POSE_STRIDE } from '../../src/core/types.js';
import { feetOverlap, alignSensor, sensorLag, sensorPosture, sensorTrack, analyseRun, detectContactSteps, lowestAboveSurface, peakPartSpeed, percentile, segmentDistance } from '../../src/harness/scenarios/phase2/judge.js';
import { directionVector, feetChecks, motionChecks, phase2Sanity, pushScenario, randomPushParams, recoveryChecks } from '../../src/harness/scenarios/phase2/scenarios.js';
import { PHASE2_SCENARIOS, SEEDS, compareSummaries, formatComparison, twoProportionZ, dirOfName, familyIdOf, filterSubset, impulseOfName } from '../../src/harness/scenarios/phase2/index.js';
import { aggregate, familyTable, formatFamilyTable, renderHtml, stableCheckName } from '../../src/harness/scenarios/phase2/report.js';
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
  /** Load share per foot (default: 0.5 each, 0 for a foot that is in the air). With `drag`, a lifted foot trails on the ground at low load. */
  readonly loads?: boolean;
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
      ...(o.loads ? { footLoadL: (i: number) => (airborne('l', i * DT) ? 0 : 0.5), footLoadR: (i: number) => (airborne('r', i * DT) ? 0 : 0.5) } : {}),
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
  });

  it('timing budgets are information only: no failing check in the normal run, real checks in perf mode', () => {
    const base = withMeta(synth({ ...twoStepRecovery, probeBehavioursMs: 0.2 }), META);
    const rec = { ...base, tracks: { ...base.tracks, stepMs: Float32Array.from({ length: base.steps }, () => 3) } };
    const a = analyseRun(rec);
    expect(a.stepMsMean).toBeCloseTo(3, 3);
    const normal = pushScenario(0, 45).evaluate(rec);
    expect(normal.some((c) => /step time|behaviours cost/.test(c.name))).toBe(false);
    process.env.PHASE2_PERF = '1';
    try {
      const perf = pushScenario(0, 45).evaluate(rec);
      expect(perf.find((c) => c.name === 'timing: behaviours cost per step (mean)')?.pass).toBe(false);
      expect(perf.find((c) => c.name === 'timing: mean step time')?.pass).toBe(false);
    } finally {
      delete process.env.PHASE2_PERF;
    }
  });

  it('part speed bound is impulse-aware for the struck part and only inside the push window', () => {
    const J = 60; // foot_l has mass 1 in the synthetic rig: bound = max(50, 1.15 * 60) = 69 m/s
    const make = (body: number, t0: number, t1: number, v: number) => {
      const rec = withMeta(synth({ stillAt: 9 }), { ...META, tFirst: 1, tLast: 1, J, part: 'foot_l' });
      const nb = rec.bodies.length;
      const maxPart = Float32Array.from(rec.tracks.maxPartSpeed);
      for (let i = frames(t0); i <= frames(t1); i++) {
        maxPart[i] = v;
        const o = (i * nb + body) * POSE_STRIDE;
        rec.poses[o + 2] = rec.poses[o + 2]! + (i - frames(t0) + 1) * v * DT;
      }
      return { ...rec, tracks: { ...rec.tracks, maxPartSpeed: maxPart } };
    };
    const struckInWindow = make(1, 1.0, 1.1, 65);
    expect(peakPartSpeed(struckInWindow, 50)).toBeLessThanOrEqual(50);
    expect(phase2Sanity(struckInWindow, () => 0).filter((c) => !c.pass)).toEqual([]);
    expect(peakPartSpeed(make(0, 1.0, 1.1, 65), 50)).toBeGreaterThan(60); // another part (pelvis) at 65 m/s fails
    expect(peakPartSpeed(make(1, 1.6, 1.7, 65), 50)).toBeGreaterThan(60); // the struck part after the window fails
    expect(peakPartSpeed(make(1, 1.0, 1.1, 75), 50)).toBeGreaterThan(50); // beyond 1.15 J / m fails
  });

  it('the impulse bound also covers the bodies jointed to the struck one, shortly after the push, and nothing else', () => {
    const masses: Record<string, number> = { pelvis: 10, spine_upper: 12, clavicle_r: 0.5, clavicle_l: 0.5, upperarm_r: 2, forearm_r: 1.2, hand_r: 0.45, upperarm_l: 2, forearm_l: 1.2, hand_l: 0.45 };
    const names = Object.keys(masses);
    const J = 79; // hand_r bound with a struck forearm_r: 15 + 1.15 * 79 / (1.2 + 0.45) = 70 m/s; hand_l (path 19.85 kg): 15 + 4.6
    const make = (part: string, fast: string, t0: number, t1: number, v: number) => {
      const rec = makeRecording({ steps: 300, dt: DT, bodies: names.map((n) => ({ ...body('c0.' + n, 0, 'character', names.indexOf(n)), mass: masses[n]! })) });
      const withMeta0 = { ...rec, meta: { tFirst: 1, tLast: 1, J, part } };
      const nb = rec.bodies.length;
      const maxPart = new Float32Array(rec.steps);
      const fi = names.indexOf(fast);
      for (let i = frames(t0); i <= frames(t1); i++) {
        maxPart[i] = v;
        const o = (i * nb + fi) * POSE_STRIDE;
        withMeta0.poses[o + 2] = withMeta0.poses[o + 2]! + (i - frames(t0) + 1) * v * DT;
      }
      return { ...withMeta0, tracks: { ...withMeta0.tracks, maxPartSpeed: maxPart } };
    };
    // struck forearm, a fast hand at the impulse frame: inside the whip bound
    expect(peakPartSpeed(make('forearm_r', 'hand_r', 1.0, 1.0, 60), 15)).toBeLessThanOrEqual(15);
    // the same speed after the whip window (still inside the 0.25 s push window) and long after it: raw limit
    expect(peakPartSpeed(make('forearm_r', 'hand_r', 1.15, 1.2, 60), 15)).toBeGreaterThan(50);
    expect(peakPartSpeed(make('forearm_r', 'hand_r', 2.0, 2.05, 30), 15)).toBeGreaterThan(25);
    // beyond what the impulse can give that chain
    expect(peakPartSpeed(make('forearm_r', 'hand_r', 1.0, 1.0, 85), 15)).toBeGreaterThan(15);
    // the same speed on the other arm
    expect(peakPartSpeed(make('forearm_r', 'hand_l', 1.0, 1.0, 60), 15)).toBeGreaterThan(40);
    // a hit on the pelvis does not excuse a fast hand (or anything else): the raw maximum is judged
    expect(peakPartSpeed(make('pelvis', 'hand_r', 1.0, 1.0, 25), 15)).toBeGreaterThan(24);
    // the other direction: a struck hand with a fast forearm (jointed to it, proximal)
    expect(peakPartSpeed(make('hand_r', 'forearm_r', 1.0, 1.0, 60), 15)).toBeLessThanOrEqual(15);
  });

  it('two pushes: each excuses its own struck body in its own window (the weaker push may be the light one)', () => {
    const masses: Record<string, number> = { pelvis: 10, hand_r: 0.46, forearm_r: 1.2 };
    const names = Object.keys(masses);
    const mk = (meta: Record<string, number | string>, t0: number, v: number, who = 'hand_r') => {
      const rec = makeRecording({ steps: 300, dt: DT, bodies: names.map((n) => ({ ...body('c0.' + n, 0, 'character', names.indexOf(n)), mass: masses[n]! })) });
      const nb = rec.bodies.length;
      const maxPart = new Float32Array(rec.steps);
      const fi = names.indexOf(who);
      const i0 = frames(t0);
      maxPart[i0] = v;
      rec.poses[(i0 * nb + fi) * POSE_STRIDE + 2] = v * DT;
      for (let i = i0 + 1; i < rec.steps; i++) rec.poses[(i * nb + fi) * POSE_STRIDE + 2] = v * DT;
      return { ...rec, meta, tracks: { ...rec.tracks, maxPartSpeed: maxPart } };
    };
    // strongest push (90 N·s) on the pelvis at 1.0 s, weaker (55 N·s) on the hand at 1.5 s: 15 clean-fall limit, hand bound 1.15 * 55 / 0.46 = 137 m/s
    const pushes = JSON.stringify([{ t: 1.0, end: 1.0, part: 'pelvis', J: 90 }, { t: 1.5, end: 1.5, part: 'hand_r', J: 55 }]);
    const meta = { tFirst: 1.0, tLast: 1.5, J: 90, part: 'pelvis', pushes };
    expect(peakPartSpeed(mk(meta, 1.5, 120), 15)).toBeLessThanOrEqual(15); // the weaker push's hand at its own impulse frame
    expect(peakPartSpeed(mk(meta, 1.0, 120), 15)).toBeGreaterThan(100); // the same speed at the pelvis push: heavy struck body, nothing excused
    expect(peakPartSpeed(mk(meta, 2.5, 120), 15)).toBeGreaterThan(100); // outside both windows
    expect(peakPartSpeed(mk(meta, 1.5, 150), 15)).toBeGreaterThan(15); // beyond 1.15 J / m
    // old-format meta (strongest push only, no list): judged as before
    expect(peakPartSpeed(mk({ tFirst: 1.0, tLast: 1.0, J: 55, part: 'hand_r' }, 1.0, 120), 15)).toBeLessThanOrEqual(15);
    expect(peakPartSpeed(mk({ tFirst: 1.0, tLast: 1.5, J: 90, part: 'pelvis' }, 1.5, 120), 15)).toBeGreaterThan(100); // the old reading missed the weaker push
  });

  it('clean-fall sanity uses the impulse-aware speed (a struck light part does not make the fall unclean)', () => {
    const rec = withMeta(synth({ fallAt: 1.5, stillAt: 9, events: [{ t: 1.1, type: 'step', data: { foot: 'l', x: 0.09, z: 0.3, length: 0.3 } }, { t: 1.2, type: 'balanceLost', data: { reason: 'x' } }] }), { ...META, tFirst: 1, tLast: 1, J: 60, part: 'foot_l' });
    const maxPart = Float32Array.from(rec.tracks.maxPartSpeed);
    for (let i = frames(1.0); i <= frames(1.1); i++) maxPart[i] = 40;
    const hot = { ...rec, tracks: { ...rec.tracks, maxPartSpeed: maxPart } };
    // the track says 40 m/s (> 15) but the pose differences of every part are small: only the struck part may be fast
    expect(analyseRun(hot).summary).not.toMatch(/sanity limits/);
    const cold = { ...rec, meta: { ...rec.meta, J: 0 } };
    expect(analyseRun({ ...cold, tracks: { ...cold.tracks, maxPartSpeed: maxPart } }).summary).toMatch(/sanity limits/);
  });

  it('the floor check is penetration below the local terrain surface', () => {
    const rec = withMeta(synth({ stillAt: 9 }), META);
    const nb = rec.bodies.length;
    for (let i = 0; i < rec.steps; i++) {
      const o = (i * nb + 1) * POSE_STRIDE;
      rec.poses[o + 1] = -0.45;
      rec.poses[o + 2] = -3;
    }
    const slope = (_x: number, z: number): number => z * Math.tan((10 * Math.PI) / 180); // -0.53 at z = -3
    expect(phase2Sanity(rec, slope).find((c) => c.name === 'sanity: lowest body origin above local surface')?.pass).toBe(true);
    expect(phase2Sanity(rec, () => 0).find((c) => c.name === 'sanity: lowest body origin above local surface')?.pass).toBe(false);
    expect(lowestAboveSurface(rec, slope)).toBeCloseTo(0.08, 1);
  });

  it('step events and lift-offs during the fall are reported separately and not judged', () => {
    const rec = withMeta(
      synth({ fallAt: 1.5, stillAt: 9, moves: [{ foot: 'l', t0: 2.3, t1: 2.6, dz: 0.3 }], events: [{ t: 2.0, type: 'step', data: { foot: 'r', x: -0.09, z: 0.3, length: 0.3 } }, { t: 2.1, type: 'footDown', data: { foot: 'r', x: -0.09, z: 0.3 } }] }),
      { ...META, J: 150 },
    );
    const a = analyseRun(rec);
    expect(a.phantomSteps).toBe(0);
    expect(a.unreportedSteps).toBe(0);
    expect(a.stepsEvents).toBe(0);
    expect(a.footDownUnmatched).toBe(0);
    expect(a.duringFall).toMatchObject({ stepEvents: 1, footDownEvents: 1, liftOffs: 1, knockedOff: 0 });
  });

  describe('fall window from balanceLost', () => {
    const lost = (t: number) => ({ t, type: 'balanceLost', data: { reason: 'x' } });
    const rock = (t0: number): Move => ({ foot: 'l', t0, t1: t0 + 0.15, dz: 0.3 });

    it('a lift-off after balanceLost of a real fall is the fall: excluded from the step checks', () => {
      const rec = withMeta(synth({ fallAt: 2.0, stillAt: 9, moves: [{ foot: 'l', t0: 1.1, t1: 1.3, dz: 0.3 }, { foot: 'l', t0: 1.6, t1: 1.75, dz: 0.3 }], events: [{ t: 1.1, type: 'step', data: { foot: 'l', x: 0.09, z: 0.3, length: 0.3 } }, lost(1.5)] }), { ...META, J: 150 });
      const a = analyseRun(rec);
      expect(a.balanceLostWithoutFall).toBe(false);
      expect(a.unreportedSteps).toBe(0);
      expect(a.duringFall.liftOffs).toBe(1);
      expect(recoveryChecks(a, { within: 4.5, steps: [0, 99], fallAllowed: true }).filter((c) => !c.pass)).toEqual([]);
    });

    it('balanceLost without a fall hides nothing and fails its own check', () => {
      const rec = withMeta(synth({ stillAt: 9, moves: [rock(1.6)], events: [lost(1.5)] }), { ...META, J: 150 });
      const a = analyseRun(rec);
      expect(a.balanceLostWithoutFall).toBe(true);
      expect(a.unreportedSteps).toBe(1);
      expect(a.duringFall.liftOffs).toBe(0);
      expect(recoveryChecks(a, { within: 4.5, steps: [0, 99], fallAllowed: true }).filter((c) => !c.pass).map((c) => c.name)).toContain('balanceLost followed by a fall (not a pretext for lift-offs)');
    });

    it('a fall later than the window does not count as following balanceLost', () => {
      const rec = withMeta(synth({ fallAt: 3.5, stillAt: 9, moves: [rock(1.6)], events: [lost(1.5)] }), { ...META, J: 150 });
      const a = analyseRun(rec);
      expect(a.balanceLostWithoutFall).toBe(true);
      expect(a.unreportedSteps).toBe(1);
    });

    it('a lift-off 0.05 s before balanceLost is still a step', () => {
      const rec = withMeta(synth({ fallAt: 2.0, stillAt: 9, moves: [rock(1.45)], events: [lost(1.5)] }), { ...META, J: 150 });
      const a = analyseRun(rec);
      expect(a.balanceLostWithoutFall).toBe(false);
      expect(a.unreportedSteps).toBe(1);
      expect(a.duringFall.liftOffs).toBe(0);
    });

    it('step events after balanceLost stay counted (phantom when the foot does not move)', () => {
      const rec = withMeta(synth({ fallAt: 2.0, stillAt: 9, events: [lost(1.5), { t: 1.6, type: 'step', data: { foot: 'r', x: -0.09, z: 0.3, length: 0.3 } }] }), { ...META, J: 150 });
      expect(analyseRun(rec).phantomSteps).toBe(1);
    });
  });

  describe('knocked off by the push', () => {
    const lost = (t: number) => ({ t, type: 'balanceLost', data: { reason: 'x' } });
    const stepEv = (t: number) => ({ t, type: 'step', data: { foot: 'l', x: 0.09, z: 0.3, length: 0.3 } });
    const lift = (t0: number): Move => ({ foot: 'l', t0, t1: t0 + 0.2, dz: 0.3 });
    const J100 = { ...META, J: 100 }; // tFirst = tLast = 1.0

    it('an unannounced lift within the window of the impulse, in a truthful fall, is knocked off and not judged', () => {
      const a = analyseRun(withMeta(synth({ fallAt: 1.6, stillAt: 9, moves: [lift(1.0)], events: [lost(1.3)] }), J100));
      expect(a.balanceLostWithoutFall).toBe(false);
      expect(a.duringFall.knockedOff).toBe(1);
      expect(a.unreportedSteps).toBe(0);
      expect(a.attemptedVoluntary).toBe(0); // the clean-fall count (attempted) still includes the thrown foot
    });

    it('a step announced before the lift began is always judged', () => {
      const a = analyseRun(withMeta(synth({ fallAt: 1.6, stillAt: 9, moves: [lift(1.03)], events: [stepEv(0.98), lost(1.4)] }), J100));
      expect(a.duringFall.knockedOff).toBe(0);
      expect(a.stepsContacts).toBe(1);
    });

    it('an event that arrives after the foot was already thrown off is adopted: not phantom, not a landing error', () => {
      const a = analyseRun(withMeta(synth({ fallAt: 1.6, stillAt: 9, moves: [lift(1.0)], events: [stepEv(1.067), lost(1.4)] }), J100));
      expect(a.duringFall.knockedOff).toBe(1);
      expect(a.duringFall.knockedEvents).toBe(1);
      expect(a.phantomSteps).toBe(0);
      expect(a.landingErrors).toEqual([]);
    });

    it('a lift after the window is judged', () => {
      const a = analyseRun(withMeta(synth({ fallAt: 1.6, stillAt: 9, moves: [lift(1.15)], events: [lost(1.4)] }), J100));
      expect(a.duringFall.knockedOff).toBe(0);
      expect(a.unreportedSteps).toBe(1);
    });

    it('in a run that recovers, or when balanceLost is no fall, nothing is knocked off', () => {
      const rec = analyseRun(withMeta(synth({ stillAt: 2.5, moves: [lift(1.0)] }), J100));
      expect(rec.duringFall.knockedOff).toBe(0);
      expect(rec.unreportedSteps).toBe(1);
      const noFall = analyseRun(withMeta(synth({ stillAt: 9, moves: [lift(1.0)], events: [lost(1.3)] }), J100));
      expect(noFall.balanceLostWithoutFall).toBe(true);
      expect(noFall.duringFall.knockedOff).toBe(0);
      expect(noFall.unreportedSteps).toBe(1);
    });
  });

  it('loaded slide is measured at the sole: a foot rolling onto its edge does not slide, a sliding foot does', () => {
    const lift: Move = { foot: 'l', t0: 1.0, t1: 1.1, dz: 0 };
    const roll = withMeta(synth({ moves: [lift], stillAt: 2.5, loads: true }), META);
    const nb = roll.bodies.length;
    const hx = 0.045;
    const hy = 0.035;
    for (let i = frames(1.3); i < roll.steps; i++) {
      const th = -0.6 * Math.min(1, (i - frames(1.3)) / frames(0.5)); // negative: lifts the -x side, the +x edge stays planted
      const ox = -hx;
      const oy = hy;
      const o = (i * nb + 1) * POSE_STRIDE;
      roll.poses[o] = 0.09 + hx + (ox * Math.cos(th) - oy * Math.sin(th));
      roll.poses[o + 1] = ox * Math.sin(th) + oy * Math.cos(th);
      roll.poses[o + 5] = Math.sin(th / 2);
      roll.poses[o + 6] = Math.cos(th / 2);
    }
    const a = analyseRun(roll);
    expect(a.motion.supportSlideOriginP95).toBeGreaterThan(0.02); // the old number: origin moved 2.8 cm
    expect(a.motion.supportSlideP95).toBeLessThan(0.005);
    const slide = analyseRun(withMeta(synth({ moves: [lift, { foot: 'l', t0: 1.2, t1: 1.6, dz: 0.12, slide: true }], stillAt: 2.5, loads: true }), META));
    expect(slide.motion.supportSlideP95).toBeGreaterThan(0.1);
  });
});

describe('judge: loaded slide needs ground contact', () => {
  /** A planted loaded left foot (re-planted at 1.1 s), then `edit` rewrites its poses and loads from frame F = 1.5 s. */
  function planted(edit: (set: (k: number, dy: number, dz: number) => void, load: Float32Array, F: number) => void) {
    const rec = withMeta(synth({ moves: [{ foot: 'l', t0: 1.0, t1: 1.1, dz: 0 }], stillAt: 2.5, loads: true }), META);
    const nb = rec.bodies.length;
    const set = (k: number, dy: number, dz: number): void => {
      const o = (k * nb + 1) * POSE_STRIDE;
      rec.poses[o + 1] = rec.poses[o + 1]! + dy;
      rec.poses[o + 2] = rec.poses[o + 2]! + dz;
    };
    edit(set, rec.tracks.extra.footLoadL!, frames(1.5));
    return analyseRun(rec);
  }

  it('foot on the ground, loaded, moving along it is a slide (also when it is the last stance frame, still 93 % loaded)', () => {
    const a = planted((set, load, F) => {
      for (let k = F; k < F + 6; k++) { set(k, 0, 0.024 * (k - F + 1)); load[k] = 0.93; }
      for (let k = F + 6; k < load.length; k++) set(k, 0, 0.144);
    });
    expect(a.motion.supportSlideP95).toBeGreaterThan(0.1);
    // one fast frame before the foot clears: 2.4 cm in 1/60 s = 1.4 m/s, sole on the ground, load 0.93
    const b = planted((set, load, F) => {
      for (let k = F; k < load.length; k++) { set(k, 0, k === F ? 0.024 : 0.024); load[k] = k <= F + 1 ? 0.93 : 0; }
    });
    expect(b.motion.supportSlideP95).toBeGreaterThan(0.02);
  });

  it('foot already in the air with a stale load is not a slide', () => {
    const a = planted((set, load, F) => {
      // lifts 3 cm and moves 6 cm and stays there while the recorded load still reads 0.5
      for (let k = F; k < load.length; k++) set(k, 0.03, 0.06);
    });
    expect(a.motion.supportSlideP95).toBeLessThan(0.01);
  });

  it('the sensors lag the poses by one frame: the frame the foot leaves still reads its old load, the next one reads 0', () => {
    const a = planted((set, load, F) => {
      set(F, 0.02, 0.04); // pose F: already 2 cm up and 4 cm along; load[F] is the old value, load[F + 1] already 0
      for (let k = F + 1; k < load.length; k++) { set(k, 0.02, 0.04); load[k] = 0; }
    });
    expect(a.motion.supportSlideP95).toBeLessThan(0.01);
  });

  it('on a slope the ground under a sliding foot rises: the contact test uses the local ground, not the starting height', () => {
    // 10 degrees up in +z: a foot that slides 0.2 m while staying on the surface rises 3.5 cm and is still sliding
    const slope = (_x: number, z: number): number => z * Math.tan((10 * Math.PI) / 180);
    const rec = withMeta(synth({ moves: [{ foot: 'l', t0: 1.0, t1: 1.1, dz: 0 }], stillAt: 2.5, loads: true }), META);
    const nb = rec.bodies.length;
    const F = frames(1.5);
    for (let k = F; k < rec.steps; k++) {
      const dz = Math.min(0.2, 0.025 * (k - F + 1));
      const o = (k * nb + 1) * POSE_STRIDE;
      rec.poses[o + 2] = rec.poses[o + 2]! + dz;
      rec.poses[o + 1] = rec.poses[o + 1]! + dz * Math.tan((10 * Math.PI) / 180);
    }
    expect(analyseRun(rec, slope).motion.supportSlideP95).toBeGreaterThan(0.1);
    expect(analyseRun(rec).motion.supportSlideP95).toBeLessThan(0.1); // flat ground assumed: the rising foot looks airborne
  });
});

describe('judge: feet overlap', () => {
  const lift = { foot: 'l', t0: 1.4, t1: 1.8, dz: 0, lift: 0.065 } as const; // the left foot is held 6.5 cm up over the spot it started on
  const lost = (t: number) => ({ t, type: 'balanceLost', data: { reason: 'test' } });
  const run = (o: Partial<Parameters<typeof synth>[0]>, unloadedRight = false) => {
    const rec = synth({ stillAt: 9, loads: true, ...o });
    // with the right foot unloaded the level frames do not count: only the frames with the left foot above the right one do
    const r = unloadedRight ? { ...rec, tracks: { ...rec.tracks, extra: { ...rec.tracks.extra, footLoadR: new Float32Array(rec.steps) } } } : rec;
    return analyseRun(withMeta(r, META));
  };
  const failing = (a: ReturnType<typeof analyseRun>) => feetChecks(a).filter((c) => !c.pass && /feet overlap/.test(c.name));

  it('side by side at the same height under the limit passes; deeper overlap while both carry load fails', () => {
    // sole width 0.09: centres 0.085 apart overlap by 5 mm, 0.05 apart by 4 cm
    const ok = run({ xL: 0.0425, xR: -0.0425 });
    expect(ok.motion.feetOverlap).toBeCloseTo(0.005, 3);
    expect(failing(ok)).toEqual([]);
    const bad = run({ xL: 0.025, xR: -0.025 });
    expect(bad.motion.feetOverlap).toBeCloseTo(0.04, 3);
    expect(failing(bad).length).toBe(1);
    // overlap with only one foot loaded and level is a touching foot, not counted
    const rec = synth({ stillAt: 9, loads: true, xL: 0.025, xR: -0.025 });
    const unloaded = { ...rec, tracks: { ...rec.tracks, extra: { ...rec.tracks.extra, footLoadR: new Float32Array(rec.steps) } } };
    expect(feetOverlap(unloaded, 0, -1).before).toBe(0);
  });
  it('a foot above the other counts, before balanceLost it is the check and after it only information', () => {
    const before = run({ xL: 0.02, xR: -0.02, moves: [lift], events: [lost(1.7)] }, true);
    expect(before.motion.feetOverlap).toBeCloseTo(0.05, 2);
    expect(before.motion.feetOverlapFrame).toBeGreaterThanOrEqual(frames(1.4));
    expect(failing(before).length).toBe(1);
    const after = run({ xL: 0.02, xR: -0.02, moves: [lift], events: [lost(1.3)] }, true);
    expect(after.motion.feetOverlapFall).toBeGreaterThan(0.01);
    expect(after.motion.feetOverlap).toBeLessThan(0.01);
    expect(failing(after)).toEqual([]);
    // the whole run is judged when balance is never lost
    expect(failing(run({ xL: 0.02, xR: -0.02, moves: [lift] }, true)).length).toBe(1);
  });
  it('a recording without feet has no overlap value and no check', () => {
    const rec = makeRecording({ steps: 20, dt: DT, bodies: [body('c0.pelvis')] });
    expect(Number.isNaN(feetOverlap(rec, 0, -1).before)).toBe(true);
  });
});

describe('judge: stepRetarget', () => {
  // one real step of the left foot 1.25..1.55 s landing at z = 0.3; the announced target is 0.2 m too far (z = 0.5)
  const stepEv = { t: 1.25, type: 'step', data: { foot: 'l', x: 0.09, z: 0.5, length: 0.5 } };
  const down = { t: 1.55, type: 'footDown', data: { foot: 'l', x: 0.09, z: 0.3 } };
  const retarget = (t: number, z: number, foot = 'l'): { t: number; type: string; data: Record<string, number | string> } => ({ t, type: 'stepRetarget', data: { foot, x: 0.09, z } });
  const run = (...extra: ReturnType<typeof retarget>[]) =>
    analyseRun(withMeta(synth({ moves: [{ foot: 'l', t0: 1.25, t1: 1.55, dz: 0.3 }], stillAt: 2.5, events: [stepEv, down, ...extra] }), META));

  it('without retargets the run is judged as before and the check does not exist', () => {
    const a = run();
    expect(a.retargets).toEqual({ events: 0, valid: 0, tooLate: 0, second: 0, noOpenStep: 0, revision: [] });
    expect(a.landingErrors[0]).toBeGreaterThan(0.19); // against the announced target
    expect(motionChecks(a).map((c) => c.name).some((n) => /retargets valid/.test(n))).toBe(false);
  });
  it('a valid retarget (in the air, at least 0.10 s before touchdown) replaces the target; the landing error is against the last valid one', () => {
    const a = run(retarget(1.35, 0.3));
    expect(a.retargets).toMatchObject({ events: 1, valid: 1, tooLate: 0, second: 0, noOpenStep: 0 });
    expect(a.landingErrors[0]).toBeLessThan(0.02);
    expect(a.retargets.revision[0]).toBeCloseTo(0.2, 6); // first to final target
    expect(motionChecks(a).filter((c) => !c.pass)).toEqual([]);
    expect(a.phantomSteps).toBe(0);
    expect(a.unreportedSteps).toBe(0);
    expect(a.stepsEvents).toBe(1); // a retarget is never counted as a step event
  });
  it('the lead is exactly RETARGET.minLead: 0.10 s before touchdown is valid, 0.05 s is too late and does not replace the target', () => {
    const touch = analyseRun(withMeta(synth({ moves: [{ foot: 'l', t0: 1.25, t1: 1.55, dz: 0.3 }], stillAt: 2.5 }), META)).steps[0]!.downStep;
    const at = (lead: number): number => (touch - Math.round(lead / DT)) * DT;
    expect(run(retarget(at(0.1), 0.3)).retargets.valid).toBe(1);
    const late = run(retarget(at(0.05), 0.3));
    expect(late.retargets).toMatchObject({ valid: 0, tooLate: 1 });
    expect(late.landingErrors[0]).toBeGreaterThan(0.19);
    expect(motionChecks(late).filter((c) => !c.pass).map((c) => c.name.replace(/\(.*$/, '').trim())).toContain('step retargets valid');
  });
  it('a second retarget for the same step fails the check and does not replace the target', () => {
    const a = run(retarget(1.3, 0.3), retarget(1.36, 0.45));
    expect(a.retargets).toMatchObject({ events: 2, valid: 1, second: 1 });
    expect(a.landingErrors[0]).toBeLessThan(0.02); // still the first valid retarget
    expect(motionChecks(a).filter((c) => !c.pass).map((c) => c.name)).toEqual([expect.stringContaining('step retargets valid')]);
    // a first retarget that was too late still uses up the one allowed
    const b = run(retarget(1.5, 0.3), retarget(1.51, 0.3));
    expect(b.retargets).toMatchObject({ tooLate: 1, second: 1, valid: 0 });
  });
  it('a retarget with no open step fails: before the lift, after the touchdown, or for the other foot', () => {
    expect(run(retarget(1.1, 0.3)).retargets.noOpenStep).toBe(1);
    expect(run(retarget(1.7, 0.3)).retargets.noOpenStep).toBe(1);
    const other = run(retarget(1.35, 0.3, 'r'));
    expect(other.retargets).toMatchObject({ noOpenStep: 1, valid: 0 });
    expect(other.landingErrors[0]).toBeGreaterThan(0.19);
    expect(motionChecks(other).some((c) => !c.pass && /retargets valid/.test(c.name))).toBe(true);
    // a lift with no step event at all has no announced step to revise
    const unannounced = analyseRun(withMeta(synth({ moves: [{ foot: 'l', t0: 1.25, t1: 1.55, dz: 0.3 }], stillAt: 2.5, events: [retarget(1.35, 0.3)] }), META));
    expect(unannounced.retargets.noOpenStep).toBe(1);
    expect(unannounced.unreportedSteps).toBe(1);
  });
  it('step events are judged exactly as today whatever retargets accompany them (phantoms and lifts without event)', () => {
    const phantom = analyseRun(withMeta(synth({ moves: [], stillAt: 2.5, events: [stepEv, retarget(1.35, 0.3)] }), META));
    expect(phantom.phantomSteps).toBe(1);
    expect(phantom.retargets.noOpenStep).toBe(1);
    const base = run();
    const withR = run(retarget(1.35, 0.3));
    for (const k of ['phantomSteps', 'unreportedSteps', 'stepsEvents', 'stepsContacts', 'outcome'] as const) expect(withR[k]).toEqual(base[k]);
  });
});

describe.each([1, 2])('judge: sensor / pose pairing (meta: probe lag %i)', (probeLag) => {
  /** Probe lag as declared in the meta: 1 for recordings made with the probe after the step, 2 for the older ones (probe before the step). */
  const extraLag = probeLag;
  const LAGS = (): { sensorLagStd: number; sensorLagExtra: number } => ({ sensorLagStd: 1, sensorLagExtra: extraLag });
  const later = (a: ArrayLike<number>, lag: number): Float32Array => Float32Array.from({ length: a.length }, (_v, i) => a[Math.max(0, i - lag)]!);
  /** What a real recording looks like: the same run, but standard sensor tracks lag the poses by 1 frame and probe tracks by 2 (declared in the meta). */
  function lagged<T extends ReturnType<typeof synth>>(rec: T, meta: Record<string, number | string | boolean> = META): T {
    const std = ['comHeight', 'comSpeed', 'uprightness', 'stabilityMargin', 'maxPartSpeed'] as const;
    const tracks: Record<string, unknown> = { ...rec.tracks, extra: Object.fromEntries(Object.entries(rec.tracks.extra).map(([k, v]) => [k, later(v, extraLag)])) };
    for (const k of std) tracks[k] = later((rec.tracks as unknown as Record<string, Float32Array>)[k]!, 1);
    const posture = rec.posture;
    return { ...rec, tracks, posture: Array.from({ length: rec.steps }, (_v, i) => posture[Math.max(0, i - 1)]), meta: { ...meta, ...LAGS() } } as unknown as T;
  }

  it('the helper: out[k] = track[k + lag] (clamped), per track kind, 0 when the recording declares nothing', () => {
    expect(Array.from(alignSensor([0, 1, 2, 3, 4], 2))).toEqual([2, 3, 4, 4, 4]);
    const rec = lagged(synth({ stillAt: 1.5 }));
    expect(sensorLag(rec)).toEqual({ std: 1, extra: probeLag });
    expect(sensorLag(withMeta(synth(), META))).toEqual({ std: 0, extra: 0 });
    const raw = synth({ moves: [{ foot: 'l', t0: 1.0, t1: 1.3, dz: 0.2 }] });
    const lr = lagged(raw);
    const i0 = frames(1.0);
    expect(raw.tracks.extra.footTouchL![i0]).toBe(0);
    expect(lr.tracks.extra.footTouchL![i0]).toBe(1); // the recorded probe value still reads the old state at the pose's index
    expect(sensorTrack(lr, 'footTouchL')![i0]).toBe(0); // the helper returns the one that belongs to the pose
    expect(sensorTrack(lr, 'comSpeed')![5]).toBe(raw.tracks.comSpeed[5]);
    expect(sensorPosture(lr, 7)).toBe(raw.posture[7]);
  });

  it('step detection: lift-off, touchdown, swing and clearance equal the unlagged run once the lags are declared, and are off without them', () => {
    const raw = withMeta(synth(twoStepRecovery), META);
    const a = analyseRun(raw);
    const b = analyseRun(lagged(synth(twoStepRecovery)));
    expect(b.steps.map((s) => [s.foot, s.liftStep, s.downStep])).toEqual(a.steps.map((s) => [s.foot, s.liftStep, s.downStep]));
    expect(b.motion.swingMin).toBeCloseTo(a.motion.swingMin, 6);
    const undeclared = analyseRun({ ...lagged(synth(twoStepRecovery)), meta: META });
    if (probeLag === 2) expect(undeclared.steps.map((s) => s.downStep)).not.toEqual(a.steps.map((s) => s.downStep)); // a one-frame offset is within the detection tolerance of this synthetic run
  });

  it('recovery: the stable window (contact, margin, COM speed, posture) pairs with the poses', () => {
    const a = analyseRun(withMeta(synth(twoStepRecovery), META));
    const b = analyseRun(lagged(synth(twoStepRecovery)));
    expect(b.outcome).toBe('recovered');
    expect(b.recoveryTime).toBeCloseTo(a.recoveryTime, 6);
  });

  it('slide and drag: a lagged recording judges like the unlagged one', () => {
    const slide: Synth = { moves: [{ foot: 'l', t0: 1.0, t1: 1.1, dz: 0 }, { foot: 'l', t0: 1.2, t1: 1.6, dz: 0.12, slide: true }], stillAt: 2.2, loads: true };
    const a = analyseRun(withMeta(synth(slide), META));
    const b = analyseRun(lagged(synth(slide)));
    expect(b.motion.supportSlideP95).toBeCloseTo(a.motion.supportSlideP95, 6);
    expect(b.motion.supportSlideP95).toBeGreaterThan(0.02);
    // drag: a towed foot at low load on the ground
    const mk = (): ReturnType<typeof synth> => {
      const rec = synth({ moves: [{ foot: 'l', t0: 1.0, t1: 1.4, dz: 0.2 }], stillAt: 2.2, loads: true });
      const n = rec.steps;
      const load = Float32Array.from({ length: n }, (_v, i) => (i * DT >= 1.0 && i * DT < 1.4 ? 0.05 : 0.5));
      return { ...rec, tracks: { ...rec.tracks, extra: { ...rec.tracks.extra, footTouchL: Float32Array.from({ length: n }, () => 1), footLoadL: load, footClearL: new Float32Array(n) } } } as ReturnType<typeof synth>;
    };
    const d0 = analyseRun({ ...mk(), meta: META } as never);
    const d1 = analyseRun(lagged(mk()));
    expect(d1.motion.dragP95).toBeCloseTo(d0.motion.dragP95, 6);
    expect(d0.motion.dragP95).toBeGreaterThan(0.05);
  });

  it('the impulse spike of maxPartSpeed is NOT shifted: it sits at the impulse index', () => {
    const rec = lagged(synth({ stillAt: 2 }));
    expect(rec.tracks.maxPartSpeed.length).toBe(rec.steps);
    expect(Array.from(alignSensor(rec.tracks.maxPartSpeed, 1)).length).toBe(rec.steps);
  });
});

describe('judge: event matching window, slide split', () => {
  const mv = (t0: number): Synth => ({ moves: [{ foot: 'l', t0, t1: t0 + 0.33, dz: 0.26 }], stillAt: 2.2 });
  it('a step event 0.08 s before the lift-off (the decision) matches; one 0.4 s before does not', () => {
    const early = { t: 1.02, type: 'step', data: { foot: 'l', x: 0.09, z: 0.26, length: 0.26 } };
    const ok = analyseRun(withMeta(synth({ ...mv(1.1), events: [early] }), META));
    expect(ok.phantomSteps).toBe(0);
    expect(ok.unreportedSteps).toBe(0);
    const late = analyseRun(withMeta(synth({ ...mv(1.45), events: [{ ...early, t: 1.02 }] }), META));
    expect(late.phantomSteps).toBe(1);
    expect(late.unreportedSteps).toBe(1);
    // an event up to 0.10 s AFTER the lift-off still matches, 0.15 s after does not
    expect(analyseRun(withMeta(synth({ ...mv(1.1), events: [{ ...early, t: 1.25 }] }), META)).phantomSteps).toBe(1);
    expect(analyseRun(withMeta(synth({ ...mv(1.1), events: [{ ...early, t: 1.18 }] }), META)).phantomSteps).toBe(0);
  });
  it('footDown events are matched to a touchdown within 0.1 s', () => {
    const base = { moves: mv(1.1).moves, stillAt: 2.2 };
    const a = analyseRun(withMeta(synth({ ...base, events: [{ t: 1.43, type: 'footDown', data: { foot: 'l', x: 0.09, z: 0.26 } }] }), META));
    expect(a.footDownUnmatched).toBe(0);
    const b = analyseRun(withMeta(synth({ ...base, events: [{ t: 1.9, type: 'footDown', data: { foot: 'l', x: 0.09, z: 0.26 } }] }), META));
    expect(b.footDownUnmatched).toBe(1);
  });
  it('loaded-support slide only counts loaded frames; a lightly loaded dragging foot is judged as drag', () => {
    // foot slides 12 cm while touching: with load 0.5 that is loaded slide (fail), with load 0 it is drag (fail at 0.05 m) and not slide
    const slide: Synth = { moves: [{ foot: 'l', t0: 1.0, t1: 1.1, dz: 0 }, { foot: 'l', t0: 1.2, t1: 1.6, dz: 0.12, slide: true }], stillAt: 2.2, loads: false };
    const loaded = analyseRun(withMeta(synth({ ...slide, loads: true }), META));
    expect(loaded.motion.supportSlideP95).toBeGreaterThan(0.02);
    expect(Number.isFinite(loaded.motion.dragP95)).toBe(true);
    expect(loaded.motion.dragP95).toBe(0);
    // a real step with a toe drag: the foot is airborne (load 0) except we mark it touching at low load via a recording tweak
    const rec = synth({ moves: [{ foot: 'l', t0: 1.0, t1: 1.4, dz: 0.2 }], stillAt: 2.2, loads: true });
    const n = rec.steps;
    const touch = Float32Array.from({ length: n }, () => 1);
    const load = Float32Array.from({ length: n }, (_v, i) => (i * DT >= 1.0 && i * DT < 1.4 ? 0.05 : 0.5));
    const clear = new Float32Array(n); // sole on the ground (clearance 0) while towed at low load
    const dragRec = { ...rec, meta: META, tracks: { ...rec.tracks, extra: { ...rec.tracks.extra, footTouchL: touch, footLoadL: load, footClearL: clear } } };
    const d = analyseRun(dragRec);
    expect(d.motion.dragP95).toBeGreaterThan(0.05);
    expect(motionChecks(d).filter((c) => !c.pass).map((c) => c.name)).toContain('foot drag while lightly loaded (p95 per step)');
    // without load tracks the drag metric does not exist
    expect(Number.isNaN(analyseRun(withMeta(synth(mv(1.1)), META)).motion.dragP95)).toBe(true);
  });
});

describe('foot drag at the sole contact point', () => {
  const hx = 0.045;
  const hy = 0.035;
  const hz = 0.13;
  const T0 = 1.1;
  /** Left foot (body 1) pose for t >= T0 from `pose(progress 0..1)` over `dur` s; lightly loaded (0) with the given clearance throughout. */
  function dragRun(dur: number, pose: (u: number) => { p: [number, number, number]; pitch: number }, clearance = 0) {
    const rec = withMeta(synth({ stillAt: 2.5, loads: true }), META);
    const nb = rec.bodies.length;
    for (let i = frames(T0 - 0.05); i < rec.steps; i++) {
      const u = Math.min(1, Math.max(0, (i * DT - T0) / dur));
      const { p, pitch } = pose(u);
      const o = (i * nb + 1) * POSE_STRIDE;
      rec.poses[o] = p[0];
      rec.poses[o + 1] = p[1];
      rec.poses[o + 2] = p[2];
      rec.poses[o + 3] = Math.sin(pitch / 2);
      rec.poses[o + 6] = Math.cos(pitch / 2);
      if (i * DT >= T0 - 0.05 && i * DT < T0 + dur + 0.3) {
        rec.tracks.extra.footLoadL![i] = 0;
        rec.tracks.extra.footClearL![i] = clearance;
      }
    }
    return analyseRun(rec).motion;
  }
  /** Foot origin for a foot pitched by `th` (heel up) whose TOE-end bottom edge is at world (x, 0, zt). */
  const aboutToe = (th: number, zt: number): [number, number, number] => [0.09, hy * Math.cos(th) + hz * Math.sin(th), zt + (hy * Math.sin(th) - hz * Math.cos(th))];

  it('a toe-off roll about a fixed toe moves the origin 6 cm but the contact point not at all: no drag', () => {
    const m = dragRun(0.15, (u) => ({ p: aboutToe(0.8 * u, hz), pitch: 0.8 * u }));
    expect(m.dragOriginP95).toBeGreaterThan(0.05);
    expect(m.dragP95).toBeLessThan(0.005);
  });

  it('a flat foot towed 8 cm with no load drags 8 cm', () => {
    const m = dragRun(0.2, (u) => ({ p: [0.09, hy, 0.08 * u], pitch: 0 }));
    expect(m.dragP95).toBeGreaterThan(0.07);
    expect(m.dragP95).toBeLessThan(0.085);
  });

  it('a toe scraped along the ground for 10 cm while pitched down drags 10 cm', () => {
    const m = dragRun(0.25, (u) => ({ p: aboutToe(0.3, hz + 0.1 * u), pitch: 0.3 }));
    expect(m.dragP95).toBeGreaterThan(0.09);
    expect(m.dragP95).toBeLessThan(0.11);
  });

  it('a swinging foot flagged touching but 4 cm above the ground is not dragging', () => {
    const m = dragRun(0.2, (u) => ({ p: [0.09, hy + 0.04, 0.2 * u], pitch: 0 }), 0.04);
    expect(m.dragP95).toBe(0);
    expect(m.dragOriginP95).toBeGreaterThan(0.05);
  });
});

describe('spawn settling and decision comparison', () => {
  const QUIET_META = { tFirst: 0, tLast: 0, J: 0, part: '', p2kind: 'quiet', dir: 0 };
  it('foot activity before the first settled double support is reported separately, later activity counts', () => {
    const early = analyseRun(withMeta(synth({ moves: [{ foot: 'l', t0: 0.1, t1: 0.3, dz: 0.0 }], stillAt: 0.3 }), QUIET_META));
    expect(early.stepsContacts + early.shuffles).toBe(0);
    expect(early.spawnSettling.steps + early.spawnSettling.shuffles).toBe(1);
    const late = analyseRun(withMeta(synth({ moves: [{ foot: 'l', t0: 0.8, t1: 1.05, dz: 0.0 }], stillAt: 0.3 }), QUIET_META));
    expect(late.stepsContacts).toBe(1);
    expect(late.spawnSettling.steps).toBe(0);
    // disturbed runs (tFirst = 1 s) are unaffected
    const pushed = analyseRun(withMeta(synth({ ...twoStepRecovery }), META));
    expect(pushed.stepsContacts).toBe(2);
    expect(pushed.spawnSettling.steps + pushed.spawnSettling.shuffles).toBe(0);
  });

  it('two-proportion comparison marks significant changes only and lists the worse families', () => {
    expect(twoProportionZ(10, 100, 10, 100)).toBe(0);
    expect(twoProportionZ(50, 100, 70, 100)).toBeGreaterThan(2);
    expect(twoProportionZ(5, 10, 6, 10)).toBeLessThan(2);
    const rec = (name: string, pass: boolean, meta: Record<string, number | string | boolean>) => ({ scenario: name, seed: 1, pass, checks: [], wallMs: 1, recording: { steps: 1 } as never, analysis: {}, meta });
    const mk = (passes: number) => {
      const runs = Array.from({ length: 40 }, (_v, i) => rec('push-000-30', i < passes, { p2kind: 'push', J: 30 }));
      const details = new Map(runs.map((r, i) => [`push-000-30#${i}`, { meta: { p2kind: 'push', J: 30 }, analysis: { outcome: i < passes ? 'recovered' : 'fell-clean', stepsContacts: 1, landingErrors: [], motion: {} } }]));
      return JSON.parse(JSON.stringify(buildSummary(runs.map((r, i) => ({ ...r, seed: i })), new Map(), '2026', details as never)));
    };
    const c = compareSummaries(mk(35), mk(15));
    expect(c.worse).toEqual(['push 30 N·s']);
    expect(formatComparison(c)).toContain('SIGNIFICANTLY WORSE: push 30 N·s');
    expect(compareSummaries(mk(20), mk(21)).worse).toEqual([]);
  });
});

describe('families and subset filters', () => {
  it('familyIdOf, dir / impulse parsing and filterSubset', () => {
    expect(familyIdOf('push-045-30')).toBe('push-30');
    expect(familyIdOf('hit-upperarm_l-090-60')).toBe('hit-60');
    expect(familyIdOf('slope-push-up-180')).toBe('slope-push');
    expect(familyIdOf('random-017')).toBe('random');
    expect(dirOfName('hit-shin_l-270-30')).toBe(270);
    expect(dirOfName('random-017')).toBeUndefined();
    expect(impulseOfName('strength05-000-15')).toBe(15);
    const names = PHASE2_SCENARIOS;
    expect(filterSubset(names, { families: ['push-30', 'push-45'] })).toHaveLength(16);
    expect(filterSubset(names, { families: ['push'], dirs: [0, 180], impulses: [30] }).map((s) => s.name)).toEqual(['push-000-30', 'push-180-30']);
    expect(filterSubset(names, { families: ['terrain'] }).length).toBeGreaterThan(10);
  });
  it('familyTable counts recovered regardless of quality checks and the required-recovery total', () => {
    const good = analyseRun(withMeta(synth(twoStepRecovery), META));
    const mk = (name: string, pass: boolean, meta: Record<string, number | string | boolean>) => ({ scenario: name, seed: 1, pass, checks: [], wallMs: 1, recording: { steps: 1 } as never, analysis: good, meta });
    const sum = buildSummary([mk('push-000-45', false, { ...META, p2kind: 'push', J: 45 }), mk('push-000-100', false, { ...META, p2kind: 'push', J: 100 })], new Map(), '2026', new Map([['push-000-45#1', { meta: { ...META, p2kind: 'push', J: 45 }, analysis: JSON.parse(JSON.stringify(good)) }], ['push-000-100#1', { meta: { ...META, p2kind: 'push', J: 100 }, analysis: JSON.parse(JSON.stringify(good)) }]]));
    const t = familyTable(JSON.parse(JSON.stringify(sum)));
    expect(t.totals).toMatchObject({ passed: 0, runs: 2, recovered: 2, requiredRuns: 1, requiredRecovered: 1 });
    expect(t.rows[0]!.medianSteps).toBe(2);
    expect(formatFamilyTable(t)).toContain('RECOVERED 1/1');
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
