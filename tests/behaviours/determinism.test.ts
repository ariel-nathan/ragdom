import v8 from 'node:v8';
import { describe, expect, it } from 'vitest';
import {
  createBehaviourStack, createRng, defineBehaviour, holdPose, relax, setSwingTwist, SmoothNoise, SpringSmoother,
  type ControlFrame,
} from '../../src/behaviours/index.js';
import { buildRig, DT, neutralSensors, noWorld } from './fixtures.js';

const rig = buildRig();
const sensors = neutralSensors(rig);
const LUMBAR = rig.jointIndex('lumbar');
const NECK = rig.jointIndex('neck');
const TICK = Object.freeze({ ok: true });

/** Random-driven behaviour: smooth noise sway + gaussian tone jitter + an occasional event. Allocation-free update. */
const jitter = defineBehaviour({
  id: 'jitter',
  doc: 'test: random sway',
  params: { amplitude: { default: 0.1, min: 0, max: 1, doc: 'rad' } },
  create(params, r) {
    let n1: SmoothNoise | null = null;
    let n2: SmoothNoise | null = null;
    const spring = new SpringSmoother(0.3);
    let steps = 0;
    return {
      onStart(ctx) {
        n1 = new SmoothNoise(ctx.rng.fork(1), 0.7, params.amplitude);
        n2 = new SmoothNoise(ctx.rng.fork(2), 1.3, params.amplitude);
      },
      update(ctx) {
        const a = n1!.update(ctx.dt), b = n2!.update(ctx.dt);
        setSwingTwist(r, ctx.out.pose, LUMBAR, a, b, 0);
        setSwingTwist(r, ctx.out.pose, NECK, b, a, spring.update(a, ctx.dt));
        ctx.out.poseWeight[LUMBAR] = 1;
        ctx.out.poseWeight[NECK] = 0.5;
        ctx.out.tone[LUMBAR] = 1 + 0.1 * ctx.rng.gauss();
        ctx.out.toneWeight[LUMBAR] = 1;
        if (++steps % 50 === 0) ctx.emit('tick', TICK);
        return 'running';
      },
    };
  },
});

/** Records its random draws. */
function recorder(id: string) {
  const draws: number[] = [];
  const def = defineBehaviour({
    id, doc: 'test: records draws', params: {},
    create: () => ({ update: (ctx) => { draws.push(ctx.rng.next()); return 'running'; } }),
  });
  return { def, draws };
}

function hashFrame(f: ControlFrame, h: number): number {
  for (const arr of [f.pose, f.poseWeight, f.tone, f.toneWeight, f.toneScale, f.torqueScale, f.dampingRatio]) {
    const u = new Uint32Array(arr.buffer, arr.byteOffset, arr.length);
    for (let i = 0; i < u.length; i++) h = Math.imul(h ^ u[i]!, 0x01000193) >>> 0;
  }
  return h;
}

/** 600-step scripted scenario with layers starting/stopping/finishing. Returns per-step frame hashes. */
function scenario(seed: number): number[] {
  const stack = createBehaviourStack(rig, createRng(seed));
  const hashes: number[] = [];
  for (let k = 0; k < 600; k++) {
    if (k === 0) stack.start(jitter, { amplitude: 0.2 });
    if (k === 30) stack.start(holdPose, { pose: 'crouch', tone: 1.5 }, { regions: ['leg_l', 'leg_r'], weight: 0.7 });
    if (k === 60) stack.start(jitter, { amplitude: 0.05 }, { priority: 2 });
    if (k === 100) stack.start(relax, { upperPeriod: 1, lowerPeriod: 2 }, { priority: 1 });
    if (k === 200) stack.stop('holdPose');
    if (k === 300) stack.start(jitter, {}, { regions: ['spine'], fadeIn: 0.5 });
    if (k === 450) stack.stopAll(0.4);
    if (k === 500) stack.start(jitter, { amplitude: 0.3 });
    hashes.push(hashFrame(stack.update(sensors, noWorld, k * DT, DT), 2166136261));
  }
  return hashes;
}

describe('determinism', () => {
  it('same seed gives identical frames over 600 updates; another seed differs', () => {
    const a = scenario(1234);
    expect(scenario(1234)).toEqual(a);
    expect(scenario(99)).not.toEqual(a);
  });

  it("a layer's random stream does not depend on other layers", () => {
    const solo = (() => {
      const stack = createBehaviourStack(rig, createRng(7));
      const x = recorder('x');
      stack.start(x.def);
      for (let k = 0; k < 50; k++) stack.update(sensors, noWorld, k * DT, DT);
      return x.draws;
    })();
    const crowded = (() => {
      const rng = createRng(7);
      const stack = createBehaviourStack(rig, rng);
      rng.next(); // drawing from the caller's rng after creation does not matter either
      const y = recorder('y'), z = recorder('z');
      stack.start(y.def, {}, { priority: 3 });
      stack.start(jitter);
      stack.update(sensors, noWorld, 0, DT);
      const x = recorder('x');
      stack.start(x.def);
      stack.start(z.def, {}, { priority: -1 });
      for (let k = 0; k < 50; k++) stack.update(sensors, noWorld, k * DT, DT);
      return x.draws;
    })();
    expect(crowded).toEqual(solo);
    // a second instance of the same behaviour gets a different stream
    const stack = createBehaviourStack(rig, createRng(7));
    const x1 = recorder('x'), x2 = recorder('x');
    stack.start(x1.def);
    stack.start(x2.def);
    stack.update(sensors, noWorld, 0, DT);
    expect(x1.draws[0]).toBe(solo[0]);
    expect(x2.draws[0]).not.toBe(solo[0]);
  });
});

/** Emits an event every step with a constant data object (must not allocate). */
const ticker = defineBehaviour({
  id: 'ticker', doc: 'test: emits every step', params: {},
  create: () => ({
    update(ctx) {
      ctx.out.torqueScale[0] = 0.8;
      ctx.emit('tick', TICK);
      return 'running';
    },
  }),
});

describe('allocation', () => {
  it('update() allocates nothing in steady state (several layers, weights, masks, per-step events)', () => {
    const heap = (): number | undefined => (v8.getHeapStatistics() as unknown as { total_allocated_bytes?: number }).total_allocated_bytes;
    if (heap() === undefined) {
      console.warn('v8 total_allocated_bytes unavailable: allocation test skipped');
      return;
    }
    const stack = createBehaviourStack(rig, createRng(3));
    stack.start(holdPose, { pose: 'foetal', tone: 1.3 }, { regions: ['arm_l', 'arm_r'], weight: 0.5 });
    stack.start(relax, { persist: true, holdPose: true, relaxation: 0.37 }, { priority: 1 });
    stack.start(holdPose, { pose: 'crouch' }, { priority: 2, regions: ['leg_l', 'leg_r'], weight: 0.3 });
    stack.start(ticker);
    // Constant time argument: a freshly computed double passed by the CALLER would itself be
    // boxed by V8 at the call, which is the caller's allocation, not the stack's.
    const T = 12.5;
    const runN = (n: number): void => {
      for (let k = 0; k < n; k++) stack.update(sensors, noWorld, T, DT);
    };
    runN(20000); // warm up: JIT tiers, pools, fades complete
    expect(stack.events.length).toBe(1);
    // Best of up to 5 rounds of 200000 updates, stopping at the first round under the bound. The
    // counter moves in allocation-buffer steps (a read can be off by a few hundred kB, < 2 B per
    // update here), and JIT tier-up that lands late under parallel load allocates once, in one
    // round; a real per-update allocation (one 16-byte HeapNumber) shows in every round.
    let perUpdate = Infinity;
    for (let r = 0; r < 5 && !(perUpdate < 4); r++) {
      const a = heap()!;
      runN(200000);
      perUpdate = Math.min(perUpdate, (heap()! - a) / 200000);
    }
    expect(perUpdate).toBeLessThan(4);
  });
});
