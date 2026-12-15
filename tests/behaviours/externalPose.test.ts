/**
 * External pose source (src/behaviours/library/locomotion/animated/externalPose.ts): identity round trip through the
 * source and the pose solver's follow mode, derived parts, rest-orientation mapping, prediction at 30 / 60 / 144 Hz host
 * rates, pause / teleport / rebase, no allocation; 19- and 21-part bodies.
 */
import v8 from 'node:v8';
import { describe, expect, it } from 'vitest';
import { createHumanoid, createRigInfo } from '../../src/rig/index.js';
import type { RigInfo } from '../../src/rig/types.js';
import { FIXED_DT } from '../../src/core/types.js';
import { spineSplitOf } from '../../src/rig/variants.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';
import { angleBetween, conjInto, mulInto, slerpInto } from '../../src/behaviours/quat.js';
import { createGaitSample, createProceduralGait } from '../../src/behaviours/library/locomotion/index.js';
import { AnimPoseSolver, ANIM_PARAMS, createExternalPoseSource } from '../../src/behaviours/library/locomotion/animated/index.js';
import type { GaitSample } from '../../src/behaviours/library/locomotion/gaitSource.js';

const RIGS = [{ name: '19 parts', rig: createRigInfo(createHumanoid()) }, { name: '21 parts', rig: createRigInfo(createHumanoid({ spineSegments: 4 })) }];
const noGround = { raycast: (): boolean => false };

/** Angle (rad) between two quaternions (atan2 of the relative rotation: accurate near 0, unlike acos of a dot product). */
const qAngle = (a: ArrayLike<number>, ao: number, b: ArrayLike<number>, bo: number): number => angleBetween(a, ao, b, bo);
const yawQ = (h: number): number[] => [0, Math.sin(h / 2), 0, Math.cos(h / 2)];
const axisQ = (ax: number, ay: number, az: number, a: number): number[] => { const s = Math.sin(a / 2); return [ax * s, ay * s, az * s, Math.cos(a / 2)]; };
function mul(a: ArrayLike<number>, b: ArrayLike<number>): number[] { const o = [0, 0, 0, 1]; mulInto(o, 0, a, 0, b, 0); return o; }

/** A gait pose (spine4 pairs made equal: the solver splits them as the muscles do) placed in the world: FK states. */
function hostPose(rig: RigInfo, t: number, speed: number): { pose: Float32Array; states: Float64Array } {
  const g = createProceduralGait(rig), s = createGaitSample(rig);
  g.reset(0.1, speed); g.setCommand(speed, 0.3);
  g.sample(t, s);
  const split = spineSplitOf(rig.def);
  if (split) for (const pr of split.pairs) { const l = rig.jointIndex(pr.leader), f = rig.jointIndex(pr.follower); for (let k = 0; k < 4; k++) s.pose[4 * f + k] = s.pose[4 * l + k]!; }
  const states = new Float64Array(7 * rig.partCount);
  const rot = mul(yawQ(0.7), s.pelvisRotation);
  forwardKinematics(rig, s.pose, [1.3, 0.93, -2], rot, states, 7);
  return { pose: s.pose, states };
}

/** Rest-relative world rotations W (4 per part) rebuilt from a sample (anchor heading, pelvisRotation, joint deltas). */
function wFromSample(rig: RigInfo, s: GaitSample): Float64Array {
  const P = rig.partCount, W = new Float64Array(4 * P), t = [0, 0, 0, 1];
  const r = mul(yawQ(s.anchor![3]!), s.pelvisRotation);
  conjInto(t, 0, rig.partRestRotation, 4 * rig.pelvis);
  mulInto(W, 4 * rig.pelvis, r, 0, t, 0);
  for (let i = 0; i < P; i++) {
    const p = rig.partParent[i]!;
    if (p < 0) continue;
    mulInto(W, 4 * i, W, 4 * p, s.pose, 4 * rig.partJoint[i]!);
  }
  return W;
}

for (const { name, rig } of RIGS) {
  describe(`external pose source (${name})`, () => {
    it('identity round trip: the rig\'s own FK pose comes back as the same pose and the same shadow', () => {
      const clock = { time: 0 };
      const src = createExternalPoseSource(rig, { clock, boneRest: 'rig', pelvisAnchor: 'com' });
      const smp = createGaitSample(rig);
      const solver = new AnimPoseSolver(rig, noGround, { ...ANIM_PARAMS });
      solver.follow = true;
      const tg = new Float64Array(7 * rig.partCount);
      for (const [t, v] of [[0.3, 1.4], [0.8, 3.0], [1.1, 0]] as const) {
        const { pose, states } = hostPose(rig, t, v);
        for (let i = 0; i < rig.partCount; i++) src.setRotation(rig.partNames[i]!, states, 7 * i + 3);
        src.setPelvisPosition(states[7 * rig.pelvis]!, states[7 * rig.pelvis + 1]!, states[7 * rig.pelvis + 2]!);
        src.teleport(); // no history: the frame is held as given
        src.commit(t);
        clock.time = t - FIXED_DT;
        src.sample(0, smp);
        let maxA = 0;
        for (let j = 0; j < rig.jointCount; j++) maxA = Math.max(maxA, qAngle(smp.pose, 4 * j, pose, 4 * j));
        expect(maxA).toBeLessThan(1e-5);
        solver.step(smp, FIXED_DT);
        tg.set(solver.targets.subarray(0, 7 * rig.partCount));
        let maxP = 0, maxR = 0;
        for (let i = 0; i < rig.partCount; i++) {
          maxP = Math.max(maxP, Math.hypot(tg[7 * i]! - states[7 * i]!, tg[7 * i + 1]! - states[7 * i + 1]!, tg[7 * i + 2]! - states[7 * i + 2]!));
          maxR = Math.max(maxR, qAngle(tg, 7 * i + 3, states, 7 * i + 3));
        }
        expect(maxP).toBeLessThan(1e-5);
        expect(maxR).toBeLessThan(1e-5);
      }
    });

    it('derives the parts the host lacks: trunk chain by slerp, clavicles / hands with their parent; custom rules', () => {
      const clock = { time: 0 };
      const given = ['pelvis', 'spine_upper', 'head', 'upperarm_l', 'upperarm_r', 'forearm_l', 'forearm_r', 'thigh_l', 'thigh_r', 'shin_l', 'shin_r', 'foot_l', 'foot_r'];
      const Wg: Record<string, number[]> = {};
      given.forEach((n, k) => { Wg[n] = mul(yawQ(0.2 + 0.1 * k), axisQ(1, 0, 0, 0.05 * k - 0.3)); });
      const run = (derive?: Record<string, never>): Float64Array => {
        const src = createExternalPoseSource(rig, derive ? { clock, derive } : { clock });
        const smp = createGaitSample(rig);
        for (const n of given) src.setRotation(n, Wg[n]!);
        src.setPelvisPosition(0, 0.95, 0);
        src.commit(0.5);
        clock.time = 0.5 - FIXED_DT;
        src.sample(0, smp);
        return wFromSample(rig, smp);
      };
      const W = run(), at = (n: string): number => 4 * rig.partIndex(n);
      const exp = [0, 0, 0, 1];
      for (const n of given) expect(qAngle(W, at(n), Wg[n]!, 0)).toBeLessThan(1e-5);
      const chain = rig.partIndex('spine_lumbar') >= 0 ? ['spine_lumbar', 'spine_lower', 'spine_thoracic'] : ['spine_lower'];
      chain.forEach((n, k) => {
        slerpInto(exp, 0, Wg.pelvis!, 0, Wg.spine_upper!, 0, (k + 1) / (chain.length + 1));
        expect(qAngle(W, at(n), exp, 0)).toBeLessThan(1e-5);
      });
      slerpInto(exp, 0, Wg.spine_upper!, 0, Wg.head!, 0, 0.5);
      expect(qAngle(W, at('neck'), exp, 0)).toBeLessThan(1e-5);
      for (const n of ['clavicle_l', 'clavicle_r']) expect(qAngle(W, at(n), Wg.spine_upper!, 0)).toBeLessThan(1e-5);
      expect(qAngle(W, at('hand_l'), Wg.forearm_l!, 0)).toBeLessThan(1e-5);
      // a custom rule: the neck copies the head
      const W2 = run({ neck: { copy: 'head' } } as never);
      expect(qAngle(W2, at('neck'), Wg.head!, 0)).toBeLessThan(1e-5);
    });

    it('rest mapping: bones that rest turned 180° about Y (one quaternion, or per part) give the same shadow', () => {
      const Y180 = yawQ(Math.PI), tilt = axisQ(0, 0, 1, 0.4);
      const outs: Float32Array[] = [];
      for (const mode of ['identity', 'global', 'perPart'] as const) {
        const clock = { time: 0.5 - FIXED_DT };
        const src = createExternalPoseSource(rig, mode === 'identity' ? { clock } : mode === 'global' ? { clock, boneRest: Y180 } : { clock, boneRest: { thigh_l: tilt, head: Y180 } });
        const smp = createGaitSample(rig);
        for (let i = 0; i < rig.partCount; i++) {
          const w = mul(yawQ(0.1 * i), axisQ(1, 0, 0, 0.03 * i));
          const n = rig.partNames[i]!;
          const rest = mode === 'identity' ? [0, 0, 0, 1] : mode === 'global' ? Y180 : n === 'thigh_l' ? tilt : n === 'head' ? Y180 : [0, 0, 0, 1];
          src.setRotation(i, mul(w, rest)); // the host's bone = W · its rest
        }
        src.setPelvisPosition(0, 0.95, 0);
        src.commit(0.5);
        src.sample(0, smp);
        outs.push(Float32Array.from(smp.pose));
      }
      for (const o of outs.slice(1)) for (let j = 0; j < rig.jointCount; j++) expect(qAngle(o, 4 * j, outs[0]!, 4 * j)).toBeLessThan(1e-5);
    });
  });
}

/**
 * The host renders at `hz` and the physics steps at 60 Hz in one loop (render time r: physics steps while
 * world.time + dt <= r, each followed by a sample; then the host commits the frame drawn at r). The truth W(t) of
 * part `pi` is compared with the sample's prediction for the step's end (clock.time + dt).
 */
function predictionError(rig: RigInfo, hz: number, truth: (t: number, part: number) => number[], pos: (t: number) => number[], pi: number, dur = 3): { max: number; mean: number; posMax: number } {
  const clock = { time: 0 };
  const src = createExternalPoseSource(rig, { clock, pelvisAnchor: 'com' });
  const smp = createGaitSample(rig);
  let max = 0, sum = 0, n = 0, posMax = 0;
  for (let k = 0; k <= dur * hz; k++) {
    const r = k / hz;
    while (clock.time + FIXED_DT <= r + 1e-9) {
      clock.time += FIXED_DT;
      if (src.frames > 0 && clock.time > 0.5) {
        src.sample(0, smp);
        const W = wFromSample(rig, smp), tt = clock.time + FIXED_DT;
        const e = qAngle(W, 4 * pi, truth(tt, pi), 0);
        const p = pos(tt);
        posMax = Math.max(posMax, Math.hypot(smp.anchor![0]! - p[0]!, smp.pelvisPosition![1]! - p[1]!, smp.anchor![2]! - p[2]!));
        max = Math.max(max, e); sum += e; n++;
      }
    }
    for (let i = 0; i < rig.partCount; i++) src.setRotation(i, truth(r, i));
    const p = pos(r);
    src.setPelvisPosition(p[0]!, p[1]!, p[2]!);
    src.commit(r);
  }
  return { max, mean: sum / n, posMax };
}

describe('external pose source: prediction to the physics step end', () => {
  const rig = RIGS[0]!.rig, th = rig.partIndex('thigh_l'), pel = rig.pelvis;
  const pos = (t: number): number[] => [1.4 * t, 0.95, 0.2 * t];
  it('constant angular velocity about fixed axes (a turning body, a limb spinning): exact at 30, 60 and 144 Hz', () => {
    const r = Math.SQRT1_2;
    const truth = (t: number, i: number): number[] => (i === th ? axisQ(r, r, 0, 2 * t) : yawQ(1.5 * t));
    for (const hz of [30, 60, 144]) {
      const e = predictionError(rig, hz, truth, pos, th);
      expect(e.max).toBeLessThan(1e-4);
      expect(e.posMax).toBeLessThan(1e-6);
    }
  });
  it('a swinging thigh (±0.5 rad at 1 Hz on a turning pelvis): error by host rate', () => {
    const truth = (t: number, i: number): number[] => (i === th ? mul(yawQ(1.5 * t), axisQ(1, 0, 0, 0.5 * Math.sin(2 * Math.PI * t))) : yawQ(1.5 * t));
    const res: Record<number, { max: number; mean: number }> = {};
    for (const hz of [30, 60, 144]) res[hz] = predictionError(rig, hz, truth, pos, th);
    // the host steps the physics before it animates the frame (the usual game loop), so a step is predicted from a frame
    // up to two host frames old. Measured: max 2.3° / 0.94° / 0.50° at 30 / 60 / 144 Hz; first-order bound
    // 0.5·A·ω²·h·(h + span) = 0.94° at 60 Hz (h = 2/60 s, span 1/60 s)
    expect(res[30]!.max).toBeLessThan(0.05);
    expect(res[60]!.max).toBeLessThan(0.02);
    expect(res[144]!.max).toBeLessThan(0.011);
    expect(res[144]!.mean).toBeLessThan(res[60]!.mean);
    expect(res[60]!.mean).toBeLessThan(res[30]!.mean);
    void pel;
  });
});

describe('external pose source: pause, teleport, rebase', () => {
  const rig = RIGS[0]!.rig;
  const push = (src: ReturnType<typeof createExternalPoseSource>, t: number, x: number, h = 0.3 * t): void => {
    for (let i = 0; i < rig.partCount; i++) src.setRotation(i, yawQ(h));
    src.setPelvisPosition(x, 0.95, 0);
    src.commit(t);
  };
  it('a pause holds the last frame (no extrapolation into it); frames resume smoothly', () => {
    const clock = { time: 0 };
    const src = createExternalPoseSource(rig, { clock, pelvisAnchor: 'com' });
    const smp = createGaitSample(rig);
    for (let k = 0; k < 30; k++) push(src, k / 60, 1.4 * k / 60);
    clock.time = 29 / 60;
    src.sample(0, smp);
    expect(src.info[3]).toBe(0);
    expect(smp.anchor![0]).toBeCloseTo(1.4 * 30 / 60, 6);
    expect(smp.rootVelocity[2]! ** 2 + smp.rootVelocity[0]! ** 2).toBeCloseTo(1.96, 4);
    clock.time = 29 / 60 + 1.0; // a one-second pause
    src.sample(0, smp);
    expect(src.info[3]).toBe(1);
    expect(smp.anchor![0]).toBeCloseTo(1.4 * 29 / 60, 6);
    expect(smp.rootVelocity[0]).toBe(0);
  });
  it('teleport (explicit or a jump faster than teleportSpeed): a discontinuity; the motion from before it carries on, not the jump', () => {
    const clock = { time: 0 };
    const src = createExternalPoseSource(rig, { clock, pelvisAnchor: 'com' });
    const smp = createGaitSample(rig);
    for (let k = 0; k < 10; k++) push(src, k / 60, 0.02 * k);
    expect(src.takeDiscontinuity!()).toBe(false);
    push(src, 10 / 60, 50); // 50 m in a frame
    expect(src.takeDiscontinuity!()).toBe(true);
    expect(src.takeDiscontinuity!()).toBe(false);
    clock.time = 10 / 60 - FIXED_DT;
    src.sample(0, smp);
    expect(smp.anchor![0]).toBeCloseTo(50, 6);
    expect(Math.hypot(smp.rootVelocity[0]!, smp.rootVelocity[2]!)).toBeCloseTo(1.2, 6); // 0.02 m per 1/60 s
    clock.time = 10 / 60; // one step ahead of the only frame after the jump: predicted with the velocity from before
    src.sample(0, smp);
    expect(smp.anchor![0]).toBeCloseTo(50 + 1.2 / 60, 6);
    src.teleport();
    push(src, 11 / 60, 50.01);
    expect(src.takeDiscontinuity!()).toBe(true);
  });
  it('rebase: the host shifts its origin by (dx, dy, dz); the physics positions and velocity do not jump', () => {
    const clock = { time: 0 };
    const src = createExternalPoseSource(rig, { clock, pelvisAnchor: 'com' });
    const smp = createGaitSample(rig);
    for (let k = 0; k < 10; k++) push(src, k / 60, 1000 + 0.02 * k);
    src.rebase(1000, 0, 0); // the host re-centres: the same point is now given 1000 m lower in x
    for (let k = 10; k < 20; k++) push(src, k / 60, 0.02 * k);
    expect(src.takeDiscontinuity!()).toBe(false);
    clock.time = 19 / 60 - FIXED_DT;
    src.sample(0, smp);
    expect(smp.anchor![0]).toBeCloseTo(1000 + 0.02 * 19, 6);
    expect(smp.rootVelocity[2]! ** 2 + smp.rootVelocity[0]! ** 2).toBeCloseTo(1.2 * 1.2, 4);
  });
  it('the hips anchor (default) puts the pelvis centre of mass below the hips point', () => {
    const clock = { time: 0.5 - FIXED_DT };
    const src = createExternalPoseSource(rig, { clock });
    const smp = createGaitSample(rig);
    for (let i = 0; i < rig.partCount; i++) src.setRotation(i, [0, 0, 0, 1]);
    const hl = rig.def.parts[rig.partIndex('thigh_l')]!.joint!.anchor, hr = rig.def.parts[rig.partIndex('thigh_r')]!.joint!.anchor;
    src.setPelvisPosition((hl[0] + hr[0]) / 2, (hl[1] + hr[1]) / 2, (hl[2] + hr[2]) / 2);
    src.commit(0.5);
    src.sample(0, smp);
    const rp = rig.partRestPosition, pv = rig.pelvis;
    expect(smp.anchor![0]).toBeCloseTo(rp[3 * pv]!, 6);
    expect(smp.pelvisPosition![1]).toBeCloseTo(rp[3 * pv + 1]!, 6);
    expect(smp.anchor![2]).toBeCloseTo(rp[3 * pv + 2]!, 6);
  });
});

describe('external pose source: allocation', () => {
  it('commit + sample: no allocation that grows with the parts (19 and 21 parts)', () => {
    const heap = (): number | undefined => (v8.getHeapStatistics() as unknown as { total_allocated_bytes?: number }).total_allocated_bytes;
    if (heap() === undefined) return;
    for (const { rig } of RIGS) {
      const clock = { time: 0 };
      const src = createExternalPoseSource(rig, { clock });
      const smp = createGaitSample(rig);
      const q = new Float64Array(4 * rig.partCount);
      const run = (n: number, k0: number): void => {
        for (let k = k0; k < k0 + n; k++) {
          const t = k / 90;
          for (let i = 0; i < rig.partCount; i++) { q[4 * i + 1] = Math.sin(0.1 * t + i); q[4 * i + 3] = Math.cos(0.1 * t + i); src.setRotation(i, q, 4 * i); }
          src.setPelvisPosition(t, 0.95, 0);
          src.commit(t);
          clock.time = t;
          src.sample(0, smp);
        }
      };
      run(5000, 0);
      let per = Infinity;
      for (let r = 0; r < 3; r++) { const a = heap()!; run(50000, 5000 + 50000 * r); per = Math.min(per, (heap()! - a) / 50000); }
      // measured ~25-60 B per frame (a few doubles boxed at call boundaries); one array per part would be > 700 B
      expect(per).toBeLessThan(160);
    }
  });
});
