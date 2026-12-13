import { describe, expect, it } from 'vitest';
import {
  createBehaviourStack, createHoldPose, createPose, createRng, definePose, holdPose, namedPose, poseDistance, relax,
} from '../../src/behaviours/index.js';
import { buildRig, DT, neutralSensors, noWorld } from './fixtures.js';

const rig = buildRig();
const J = rig.jointCount;
const sensors = neutralSensors(rig);
const UPPER = new Set(['spine', 'neck', 'head', 'arm_l', 'arm_r']);

describe('holdPose', () => {
  it('writes exactly the library pose and tone with weight 1', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    stack.start(holdPose, { pose: 'crouch', tone: 2.5 }, { fadeIn: 0 });
    const f = stack.update(sensors, noWorld, 0, DT);
    expect(Array.from(f.pose)).toEqual(Array.from(namedPose(rig, 'crouch')));
    expect(Array.from(f.tone)).toEqual(new Array(J).fill(2.5));
    expect(Array.from(f.poseWeight)).toEqual(new Array(J).fill(1));
  });

  it('createHoldPose accepts a PoseArray, a spec or a function; validates length', () => {
    const p = definePose(rig, { elbow: 100 });
    for (const pose of [p, { elbow: 100 }, (r: typeof rig) => definePose(r, { elbow: 100 })]) {
      const def = createHoldPose({ id: 'guard', pose });
      const stack = createBehaviourStack(rig, createRng(1));
      stack.start(def, { tone: 3 }, { fadeIn: 0 });
      const f = stack.update(sensors, noWorld, 0, DT);
      expect(poseDistance(f.pose, p).max).toBe(0);
      expect(f.tone[0]).toBe(3);
    }
    const stack = createBehaviourStack(rig, createRng(1));
    expect(() => stack.start(createHoldPose({ pose: new Float32Array(8) }))).toThrow(/length 8/);
    // the supplied array is copied: later edits do not leak into a running layer
    const live = createPose(rig);
    const def = createHoldPose({ pose: live });
    stack.start(def, {}, { fadeIn: 0 });
    live[3] = 0; live[0] = 1;
    expect(stack.update(sensors, noWorld, 0, DT).pose[3]).toBe(1);
  });
});

describe('relax', () => {
  it('reaches the target tone exactly at the upper/lower periods, then succeeds and fades out', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const h = stack.start(relax, { relaxation: 0.8, upperPeriod: 1, lowerPeriod: 1.5 }, { fadeIn: 0, fadeOut: 0.25 });
    const upperJ = rig.jointIndex('elbow_l'), lowerJ = rig.jointIndex('knee_r');
    expect(UPPER.has(rig.jointRegion[upperJ]!)).toBe(true);
    expect(UPPER.has(rig.jointRegion[lowerJ]!)).toBe(false);
    let f = stack.update(sensors, noWorld, 0, DT); // k = 1, elapsed = dt
    expect(f.tone[upperJ]).toBeCloseTo(1 - 0.8 * DT, 6);
    expect(f.tone[lowerJ]).toBeCloseTo(1 - 0.8 * DT / 1.5, 6);
    for (let k = 2; k <= 60; k++) f = stack.update(sensors, noWorld, k * DT, DT);
    expect(f.tone[upperJ]).toBeCloseTo(0.2, 6); // exactly at 1 s
    expect(f.tone[lowerJ]).toBeCloseTo(1 - 0.8 * (60 / 90), 5);
    for (let k = 61; k <= 89; k++) f = stack.update(sensors, noWorld, k * DT, DT);
    expect(h.status).toBe('running');
    expect(f.tone[lowerJ]).toBeGreaterThan(0.2 + 1e-4);
    f = stack.update(sensors, noWorld, 90 * DT, DT); // 1.5 s
    expect(f.tone[lowerJ]).toBeCloseTo(0.2, 6);
    expect(h.status).toBe('succeeded');
    expect(stack.events.find((e) => e.type === 'finished')?.data).toMatchObject({ status: 'succeeded' });
    for (let k = 91; k <= 106; k++) f = stack.update(sensors, noWorld, k * DT, DT);
    expect(stack.layers.length).toBe(0);
    expect(f.tone[lowerJ]).toBe(1);
  });

  it('relaxes relative to the tone below; smooth curve; persist emits "relaxed" once and keeps running', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    stack.start(holdPose, { pose: 'tPose', tone: 2 }, { fadeIn: 0 });
    stack.update(sensors, noWorld, 0, DT);
    const h = stack.start(relax, { relaxation: 0.5, upperPeriod: 0.5, lowerPeriod: 0.5, curve: 'smooth', persist: true, holdPose: true }, { fadeIn: 0, priority: 1 });
    const seen: string[] = [];
    let f = stack.update(sensors, noWorld, DT, DT);
    for (let k = 2; k <= 15; k++) f = stack.update(sensors, noWorld, k * DT, DT);
    expect(f.tone[0]).toBeCloseTo(2 * (1 - 0.5 * 0.5), 5); // smoothstep(0.5) = 0.5
    for (let k = 16; k <= 120; k++) {
      f = stack.update(sensors, noWorld, k * DT, DT);
      for (const e of stack.events) seen.push(e.type);
    }
    expect(seen.filter((t) => t === 'relaxed')).toHaveLength(1);
    expect(h.status).toBe('running');
    expect(f.tone[0]).toBeCloseTo(1, 6);
    expect(poseDistance(f.pose, namedPose(rig, 'tPose')).max).toBeLessThan(1e-6);
  });
});
