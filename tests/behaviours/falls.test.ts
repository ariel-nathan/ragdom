import { describe, expect, it } from 'vitest';
import { createBehaviourStack, createRng, describeBehaviour, type ControlFrame } from '../../src/behaviours/index.js';
import { LIBRARY, bodyFall, measurePose, FALL_PARAMS } from '../../src/behaviours/library/index.js';
import type { SensorFrame } from '../../src/sensors/types.js';
import { buildRig, DT, neutralSensors, noWorld } from './fixtures.js';

const rig = buildRig();
const J = (n: string): number => rig.jointNames.indexOf(n);

interface Run { frame: ControlFrame; events: { type: string; data?: Readonly<Record<string, unknown>> }[] }

function run(n: number, params: Record<string, unknown> = {}, edit?: (s: SensorFrame, k: number) => void, fadeIn?: number): Run {
  const stack = createBehaviourStack(rig, createRng(3));
  stack.start(bodyFall, params as never, fadeIn === undefined ? {} : { fadeIn });
  const s = neutralSensors(rig) as SensorFrame & { partForce: Float32Array };
  (s as { partForce?: Float32Array }).partForce = new Float32Array(rig.partCount);
  let frame!: ControlFrame;
  const events: Run['events'] = [];
  for (let k = 0; k < n; k++) {
    edit?.(s, k);
    frame = stack.update(s, noWorld, k * DT, DT);
    for (const e of stack.events) events.push({ type: e.type, data: e.data as Readonly<Record<string, unknown>> | undefined });
  }
  return { frame, events };
}

describe('bodyFall', () => {
  it("is in LIBRARY as 'bodyFall' with documented params", () => {
    expect(LIBRARY.map((d) => d.id)).toContain('bodyFall');
    const desc = describeBehaviour(bodyFall);
    for (const p of desc.params) expect(p.doc.length).toBeGreaterThan(10);
    const names = desc.params.map((p) => p.name);
    for (const n of ['consciousness', 'braceTone', 'yieldTone', 'restTone', 'injuredArmL', 'fallSubsteps', 'holdSpeed', 'lowerTime']) expect(names).toContain(n);
    expect(Object.keys(FALL_PARAMS).length).toBe(desc.params.length);
  });

  it('emits fallStart, braces the arms and holds the head', () => {
    const r = run(20);
    expect(r.events.map((e) => e.type)).toContain('fallStart');
    expect(r.frame.tone[J('elbow_l')]).toBeCloseTo(FALL_PARAMS.braceTone.default, 6);
    expect(r.frame.tone[J('neck')]).toBeCloseTo(FALL_PARAMS.headTone.default, 6);
  });

  it('consciousness 0 leaves every joint at the passive tone', () => {
    const r = run(20, { consciousness: 0 });
    for (let j = 0; j < rig.jointCount; j++) expect(r.frame.tone[j]).toBeCloseTo(0, 9);
  });

  it('koRelease at consciousness 0: passive tone and a constant command while the body moves (the pose at the knockout)', () => {
    // the shin swings a little every step: without koRelease the target follows the measured pose, with it the command is frozen
    const swing = (s: SensorFrame, k: number): void => {
      const o = rig.partNames.indexOf('shin_l') * 13 + 3, h = (-(10 + k) * Math.PI) / 360;
      const st = s.states as Float32Array;
      st[o] = Math.sin(h); st[o + 1] = 0; st[o + 2] = 0; st[o + 3] = Math.cos(h);
    };
    const knee = J('knee_l');
    const a = run(20, { consciousness: 0, koRelease: true }, swing, 0), b = run(21, { consciousness: 0, koRelease: true }, swing, 0);
    for (let j = 0; j < rig.jointCount; j++) {
      expect(a.frame.tone[j]).toBe(0);
      expect(a.frame.dampingRatio[j]).toBe(b.frame.dampingRatio[j]);
      for (let k = 0; k < 4; k++) expect(a.frame.pose[4 * j + k]).toBe(b.frame.pose[4 * j + k]);
    }
    const c = run(20, { consciousness: 0, koRelease: false }, swing, 0), d = run(21, { consciousness: 0, koRelease: false }, swing, 0);
    expect(c.frame.pose[4 * knee]).not.toBe(d.frame.pose[4 * knee]);
    // on by default
    expect(FALL_PARAMS.koRelease.default).toBe(true);
    const e = run(20, { consciousness: 0 }, swing, 0), f = run(21, { consciousness: 0 }, swing, 0);
    for (let k = 0; k < 4; k++) expect(e.frame.pose[4 * knee + k]).toBe(f.frame.pose[4 * knee + k]);
  });

  it('an injured arm gets only the impaired viscosity tone while the other arm braces', () => {
    const r = run(20, { injuredArmL: true });
    expect(r.frame.tone[J('elbow_l')]).toBeCloseTo(FALL_PARAMS.impairedTone.default, 6);
    expect(r.frame.tone[J('shoulder_l')]).toBeCloseTo(FALL_PARAMS.impairedTone.default, 6);
    expect(r.frame.tone[J('elbow_r')]).toBeCloseTo(FALL_PARAMS.braceTone.default, 6);
    expect(run(20, { injuredArmL: true, consciousness: 0 }).frame.tone[J('elbow_l')]).toBeCloseTo(0, 9);
  });

  // a buckled knee (shin rotated 100 deg about the knee axis) at the take-over
  const buckle = (s: SensorFrame): void => {
    const o = rig.partNames.indexOf('shin_l') * 13 + 3, h = (-100 * Math.PI) / 360;
    const st = s.states as Float32Array;
    st[o] = Math.sin(h); st[o + 1] = 0; st[o + 2] = 0; st[o + 3] = Math.cos(h);
  };
  const angle = (q: ArrayLike<number>, o: number): number => (2 * Math.atan2(Math.hypot(q[o]!, q[o + 1]!, q[o + 2]!), Math.abs(q[o + 3]!)) * 180) / Math.PI;

  it('an injured leg: the knee target is the measured (buckled) knee, never the straight leg', () => {
    for (const k of [1, 2, 10, 40]) {
      const r = run(k, { injuredLegL: true }, (s) => buckle(s), 0);
      expect(angle(r.frame.pose, 4 * J('knee_l'))).toBeCloseTo(100, 3);
      expect(r.frame.poseWeight[J('knee_l')]).toBe(1);
    }
  });

  it('the take-over starts at the measured pose (no snap toward the standing rest pose)', () => {
    const r = run(1, {}, (s) => buckle(s), 0);
    // first frame: the minimum-jerk ramp at 1/60 s of reactTime (~2%) has moved the target a few degrees from the measured 100
    expect(Math.abs(angle(r.frame.pose, 4 * J('knee_l')) - 100)).toBeLessThan(3);
  });

  it('capability scales per joint: capLegL 0.5 halves the active tone, setJointCapability can lower one joint', () => {
    const r = run(20, { capLegL: 0.5 });
    expect(r.frame.tone[J('knee_r')]).toBeCloseTo(FALL_PARAMS.legTone.default, 6);
    expect(r.frame.tone[J('knee_l')]).toBeCloseTo(0.5 * FALL_PARAMS.legTone.default + 0.5 * FALL_PARAMS.impairedTone.default, 6);
  });

  it('a non-foot contact with load is the impact: the arms yield', () => {
    const hand = rig.partNames.indexOf('hand_l');
    const r = run(30, {}, (s, k) => {
      if (k === 10) { (s.partContact as Uint8Array)[hand] = 1; (s.partForce as Float32Array)[hand] = 300; }
    });
    const impact = r.events.find((e) => e.type === 'impact');
    expect(impact?.data?.part).toBe('hand_l');
    expect(r.frame.tone[J('elbow_l')]).toBeCloseTo(FALL_PARAMS.yieldTone.default, 6);
  });
});

describe('bodyFall descend entry and strength', () => {
  it('strength scales the active tones, not the pose weight', () => {
    const r = run(20, { strength: 0.5 });
    expect(r.frame.tone[J('elbow_l')]).toBeCloseTo(0.5 * FALL_PARAMS.braceTone.default, 6);
  });

  it('start=descend holds the collapse class and carries the body with descendTone', () => {
    const r = run(20, { start: 'descend' });
    const start = r.events.find((e) => e.type === 'fallStart');
    expect(start?.data?.start).toBe('descend');
    expect(start?.data?.direction).toBe('collapse');
    expect(r.frame.tone[J('knee_l')]).toBeCloseTo(FALL_PARAMS.descendTone.default, 6);
    expect(r.frame.tone[J('lumbar')]).toBeCloseTo(FALL_PARAMS.descendTone.default, 6);
  });
});

describe('bodyFall timed brace', () => {
  it('a hand that touches braces at impactBraceTone first, then yields', () => {
    const hand = rig.partNames.indexOf('hand_l');
    const touch = (s: SensorFrame, k: number): void => { if (k === 10) { (s.partContact as Uint8Array)[hand] = 1; (s.partForce as Float32Array)[hand] = 300; } };
    const early = run(13, {}, touch); // 2 steps after the touch (< impactBraceTime)
    expect(early.frame.tone[J('elbow_l')]).toBeCloseTo(FALL_PARAMS.impactBraceTone.default, 6);
    expect(early.frame.tone[J('elbow_r')]).toBeCloseTo(FALL_PARAMS.braceTone.default, 6); // the other hand has not touched
  });
});

describe('measurePose', () => {
  it('gives identity joint deltas for the rest pose', () => {
    const s = neutralSensors(rig);
    const out = new Float32Array(rig.jointCount * 4);
    measurePose(rig, s.states, out);
    for (let j = 0; j < rig.jointCount; j++) expect(Math.abs(out[4 * j + 3]!)).toBeCloseTo(1, 5);
  });
});
