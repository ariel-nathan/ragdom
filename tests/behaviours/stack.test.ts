import { describe, expect, it } from 'vitest';
import {
  blendLayer, clearToNeutral, copyFrame, createControlFrame, createBehaviourStack, createRng, defineBehaviour, holdPose, type BehaviourContext, type BehaviourStatus,
} from '../../src/behaviours/index.js';
import { buildRig, DT, neutralSensors, noWorld } from './fixtures.js';

const rig = buildRig();
const J = rig.jointCount;
const sensors = neutralSensors(rig);
const smooth = (u: number): number => (u <= 0 ? 0 : u >= 1 ? 1 : u * u * (3 - 2 * u));

interface ProbeLog {
  starts: number;
  updates: number;
  stops: number;
  elapsed: number[];
  belowTone: number[];
  ctxs: BehaviourContext[];
}

/** Configurable test behaviour: writes `tone` with weight 1 on all joints. */
function probe(id: string, opts: {
  tone?: number;
  finishAt?: number;
  finishWith?: BehaviourStatus;
  throwAt?: number;
  throwInStart?: boolean;
  throwInStop?: boolean;
  badReturnAt?: number;
  toneScale?: number;
  assist?: boolean;
  emitEvery?: number;
} = {}) {
  const log: ProbeLog = { starts: 0, updates: 0, stops: 0, elapsed: [], belowTone: [], ctxs: [] };
  const def = defineBehaviour({
    id,
    doc: 'test probe',
    params: {},
    create() {
      return {
        onStart(ctx) {
          log.starts++;
          log.elapsed.push(ctx.elapsed);
          if (opts.throwInStart) throw new Error(`${id} start boom`);
        },
        update(ctx): BehaviourStatus {
          log.updates++;
          log.elapsed.push(ctx.elapsed);
          log.belowTone.push(ctx.below.tone[0]!);
          log.ctxs.push(ctx);
          if (opts.throwAt === log.updates) throw new Error(`${id} boom at ${log.updates}`);
          if (opts.badReturnAt === log.updates) return undefined as unknown as BehaviourStatus;
          ctx.out.tone.fill(opts.tone ?? 2);
          ctx.out.toneWeight.fill(1);
          if (opts.toneScale !== undefined) ctx.out.toneScale.fill(opts.toneScale);
          if (opts.assist) {
            ctx.out.assists.addForce(rig.pelvis, [0, 100, 0]);
            ctx.out.assists.addTorque(rig.handL, [1, 0, 0]);
          }
          if (opts.emitEvery && log.updates % opts.emitEvery === 0) ctx.emit('tick', { n: log.updates });
          if (opts.finishAt === log.updates) return opts.finishWith ?? 'succeeded';
          return 'running';
        },
        onStop() {
          log.stops++;
          if (opts.throwInStop) throw new Error(`${id} stop boom`);
        },
      };
    },
  });
  return { def, log };
}

const run = (stack: ReturnType<typeof createBehaviourStack>, n: number, t0 = 0) => {
  let f = stack.update(sensors, noWorld, t0, DT);
  for (let i = 1; i < n; i++) f = stack.update(sensors, noWorld, t0 + i * DT, DT);
  return f;
};

describe('stack basics', () => {
  it('with no layers returns the rest pose at tone 1, same frame object every time', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const f1 = stack.update(sensors, noWorld, 0, DT);
    expect(Array.from(f1.poseWeight)).toEqual(new Array(J).fill(1));
    expect(Array.from(f1.tone)).toEqual(new Array(J).fill(1));
    expect(Array.from(f1.pose.subarray(0, 4))).toEqual([0, 0, 0, 1]);
    expect(stack.update(sensors, noWorld, DT, DT)).toBe(f1);
  });

  it('orders layers by priority then start order; higher layers override; ctx.below is the blend underneath', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const a = probe('a', { tone: 2 }), b = probe('b', { tone: 3 }), c = probe('c', { tone: 0.5 });
    const ha = stack.start(a.def, {}, { priority: 1, fadeIn: 0 });
    const hb = stack.start(b.def, {}, { priority: 0, fadeIn: 0 });
    const hc = stack.start(c.def, {}, { priority: 1, fadeIn: 0 });
    expect(stack.layers.map((l) => l.behaviour)).toEqual(['b', 'a', 'c']);
    expect([ha.id, hb.id, hc.id]).toEqual([1, 2, 3]);
    const f = run(stack, 1);
    expect(b.log.belowTone[0]).toBe(1); // base
    expect(a.log.belowTone[0]).toBe(3); // b below a
    expect(c.log.belowTone[0]).toBe(2); // a over b, below c
    expect(f.tone[0]).toBe(0.5);
    expect(c.log.ctxs[0]!.below).toBe(f);
  });

  it('weights blend; setWeight changes the base weight', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const a = probe('a', { tone: 3, toneScale: 0.5 });
    const h = stack.start(a.def, {}, { fadeIn: 0, weight: 0.5 });
    let f = run(stack, 1);
    expect(h.weight).toBe(0.5);
    expect(f.tone[0]).toBe(2);
    expect(f.toneScale[0]).toBe(0.75);
    h.setWeight(1);
    f = run(stack, 1);
    expect(f.tone[0]).toBe(3);
    h.setWeight(7);
    run(stack, 1);
    expect(h.weight).toBe(1);
    expect(() => h.setWeight(NaN)).toThrow();
  });

  it('validates options', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const a = probe('a');
    expect(() => stack.start(a.def, {}, { weight: 2 })).toThrow(/weight/);
    expect(() => stack.start(a.def, {}, { fadeIn: -1 })).toThrow(/fadeIn/);
    expect(() => stack.start(a.def, {}, { regions: [] })).toThrow(/regions/);
    expect(() => stack.start(a.def, {}, { regions: ['tail' as never] })).toThrow(/unknown region 'tail'/);
    expect(stack.layers.length).toBe(0);
  });
});

describe('fades', () => {
  it('fade-in follows smoothstep and reaches exactly 1 at fadeIn', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const h = stack.start(probe('a').def, {}, { fadeIn: 0.15 });
    expect(h.weight).toBe(0);
    for (let k = 1; k <= 12; k++) {
      run(stack, 1, k * DT);
      if (k < 9) expect(h.weight).toBeCloseTo(smooth(k / 9), 9);
      if (k < 9) expect(h.weight).toBeLessThan(1);
      else expect(h.weight).toBe(1);
    }
  });

  it('default fades are 0.15 s in / 0.25 s out; stop fades out to exactly 0 and removes', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const a = probe('a');
    const h = stack.start(a.def);
    run(stack, 9);
    expect(h.weight).toBe(1);
    h.stop();
    expect(h.status).toBe('stopped');
    expect(stack.isRunning('a')).toBe(false);
    for (let k = 1; k <= 14; k++) {
      run(stack, 1);
      expect(h.weight).toBeCloseTo(smooth(1 - k / 15), 9);
      expect(stack.layers.length).toBe(1);
    }
    const updatesBefore = a.log.updates;
    const f = run(stack, 1);
    expect(stack.layers.length).toBe(0);
    expect(h.weight).toBe(0);
    expect(a.log.updates).toBe(updatesBefore); // removal step does not run the behaviour
    expect(a.log.stops).toBe(1);
    expect(f.tone[0]).toBe(1);
    expect(stack.events.map((e) => e.type)).toEqual(['removed']);
    expect(stack.events[0]!.data).toEqual({ status: 'stopped' });
  });

  it('stop during fade-in fades out from the current weight', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const h = stack.start(probe('a').def, {}, { fadeIn: 0.5 });
    run(stack, 3); // u = 0.1
    const w0 = h.weight;
    expect(w0).toBeCloseTo(smooth(0.1), 9);
    h.stop(0.3); // u falls by (1/60)/0.3 per step: 0.1 → 0.0444 → removed
    run(stack, 1);
    expect(h.weight).toBeCloseTo(smooth(0.1 - DT / 0.3), 9);
    expect(h.weight).toBeLessThan(w0);
    run(stack, 1);
    expect(stack.layers.length).toBe(0);
  });

  it('fadeOut 0 removes on the next update; stopping a never-updated layer skips onStart/onStop', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const a = probe('a');
    stack.start(a.def).stop(0);
    run(stack, 1);
    expect(stack.layers.length).toBe(0);
    expect(a.log.starts).toBe(0);
    expect(a.log.stops).toBe(0);
  });
});

describe('lifecycle', () => {
  it('onStart once on the first update, elapsed = dt·k, onStop exactly once', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const a = probe('a');
    const h = stack.start(a.def, {}, { fadeIn: 0 });
    expect(a.log.starts).toBe(0);
    run(stack, 3);
    expect(a.log.starts).toBe(1);
    expect(a.log.elapsed[0]).toBe(0); // onStart
    expect(a.log.elapsed.slice(1)).toEqual([DT, 2 * DT, 3 * DT]);
    expect(stack.events.length).toBe(0);
    h.stop(0);
    h.stop(0);
    run(stack, 3);
    expect(a.log.stops).toBe(1);
  });

  it('auto fade-out and removal on succeeded/failed, with finished event; output held while fading', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const a = probe('a', { tone: 3, finishAt: 3, finishWith: 'succeeded' });
    const b = probe('b', { tone: 3, finishAt: 1, finishWith: 'failed' });
    const ha = stack.start(a.def, {}, { fadeIn: 0, fadeOut: 0.1 });
    const hb = stack.start(b.def, {}, { fadeIn: 0, fadeOut: 0, priority: -1 });
    run(stack, 1);
    expect(hb.status).toBe('failed');
    expect(stack.events.find((e) => e.behaviour === 'b' && e.type === 'finished')?.data).toMatchObject({ status: 'failed' });
    let f = run(stack, 2);
    expect(stack.layers.map((l) => l.behaviour)).toEqual(['a']);
    expect(ha.status).toBe('succeeded');
    expect(f.tone[0]).toBe(3); // the finishing step is still blended at full weight
    expect(stack.events.map((e) => `${e.behaviour}:${e.type}`)).toContain('a:finished');
    expect(stack.isRunning('a')).toBe(false);
    f = run(stack, 1);
    expect(a.log.updates).toBe(3); // not updated after finishing
    expect(f.tone[0]).toBeGreaterThan(1); // held output, fading
    expect(f.tone[0]).toBeLessThan(3);
    run(stack, 5);
    expect(stack.layers.length).toBe(0);
    expect(a.log.stops).toBe(1);
    expect(b.log.stops).toBe(1);
  });

  it('stop(id), stopAll and isRunning', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const a = probe('a'), b = probe('b');
    stack.start(a.def);
    stack.start(a.def);
    stack.start(b.def);
    expect(stack.isRunning('a')).toBe(true);
    stack.stop('a', 0);
    expect(stack.isRunning('a')).toBe(false);
    expect(stack.isRunning('b')).toBe(true);
    run(stack, 1);
    expect(stack.layers.map((l) => l.behaviour)).toEqual(['b']);
    stack.stopAll(0);
    run(stack, 2);
    expect(stack.layers.length).toBe(0);
  });

  it('ctx.layerBelow: true only for a running layer of that id blended below this one', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const seen: Record<string, boolean[]> = { low: [], high: [] };
    const asker = (id: string) => defineBehaviour({ id, doc: '', params: {}, create: () => ({ update(ctx) { seen[id]!.push(!!ctx.layerBelow?.('loco')); return 'running'; } }) });
    const loco = probe('loco');
    stack.start(asker('low'), {}, { priority: 0 });
    const h = stack.start(loco.def, {}, { priority: 5 });
    stack.start(asker('high'), {}, { priority: 10 });
    run(stack, 1);
    expect(seen.low!.at(-1)).toBe(false);
    expect(seen.high!.at(-1)).toBe(true);
    h.stop(0.5);
    run(stack, 1);
    expect(seen.high!.at(-1)).toBe(false); // fading out: no longer counts
  });

  it('reset removes everything immediately, calls onStop once for started layers only', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const a = probe('a'), b = probe('b');
    const ha = stack.start(a.def);
    run(stack, 2);
    const hb = stack.start(b.def);
    stack.reset();
    expect(stack.layers.length).toBe(0);
    expect(a.log.stops).toBe(1);
    expect(b.log.stops).toBe(0);
    expect(ha.status).toBe('stopped');
    expect(hb.status).toBe('stopped');
    expect(ha.weight).toBe(0);
    const f = run(stack, 1);
    expect(f.tone[0]).toBe(1);
    expect(a.log.stops).toBe(1);
    ha.stop();
    run(stack, 1);
    expect(a.log.stops).toBe(1);
  });

  it('start/reset cannot be called from inside update', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const bad = defineBehaviour({
      id: 'bad', doc: '', params: {},
      create: () => ({ update: () => { stack.reset(); return 'running'; } }),
    });
    stack.start(bad, {}, { fadeIn: 0 });
    run(stack, 1);
    expect(stack.events.find((e) => e.type === 'error')?.data?.message).toMatch(/cannot be called from inside update/);
  });
});

describe('error isolation', () => {
  it('a throwing behaviour is failed and removed; others unaffected; error event carries the message', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const good = probe('good', { tone: 2 });
    const bad = probe('bad', { tone: 3, throwAt: 3 });
    const above = probe('above', { tone: 1.5 });
    stack.start(good.def, {}, { fadeIn: 0 });
    const hb = stack.start(bad.def, {}, { fadeIn: 0, regions: ['leg_l'] });
    stack.start(above.def, {}, { fadeIn: 0, regions: ['arm_r'] });
    run(stack, 2);
    const f = run(stack, 1);
    expect(hb.status).toBe('failed');
    expect(stack.layers.map((l) => l.behaviour)).toEqual(['good', 'above']);
    const types = stack.events.map((e) => `${e.behaviour}:${e.type}`);
    expect(types).toEqual(['bad:error', 'bad:finished', 'bad:removed']);
    expect(stack.events[0]!.data).toMatchObject({ message: 'bad boom at 3', where: 'update' });
    expect(bad.log.stops).toBe(1);
    // the failed layer's output for that step was discarded
    const leg = rig.jointIndex('knee_l'), arm = rig.jointIndex('elbow_r');
    expect(f.tone[leg]).toBe(2);
    expect(f.tone[arm]).toBe(1.5);
    expect(above.log.belowTone.at(-1)).toBe(2);
    run(stack, 3);
    expect(good.log.updates).toBe(6);
  });

  it('throw in onStart, bad return value and throw in onStop are all contained', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const s = probe('s', { throwInStart: true });
    const r = probe('r', { badReturnAt: 1 });
    const o = probe('o', { throwInStop: true });
    stack.start(s.def);
    stack.start(r.def);
    const ho = stack.start(o.def);
    run(stack, 1);
    expect(stack.layers.map((l) => l.behaviour)).toEqual(['o']);
    expect(s.log.stops).toBe(1);
    const msgs = stack.events.filter((e) => e.type === 'error').map((e) => e.data?.message);
    expect(msgs).toEqual(['s start boom', expect.stringMatching(/returned undefined/)]);
    ho.stop(0);
    run(stack, 1);
    expect(stack.events.find((e) => e.type === 'error')?.data).toMatchObject({ message: 'o stop boom', where: 'onStop' });
    expect(stack.layers.length).toBe(0);
  });

  it('debug mode completes the update, then rethrows the first error', () => {
    const stack = createBehaviourStack(rig, createRng(1), { debug: true });
    const bad = probe('bad', { throwAt: 1 });
    const good = probe('good', { tone: 2 });
    stack.start(bad.def, {}, { fadeIn: 0 });
    stack.start(good.def, {}, { fadeIn: 0 });
    expect(() => stack.update(sensors, noWorld, 0, DT)).toThrow('bad boom at 1');
    expect(good.log.updates).toBe(1);
    expect(stack.layers.map((l) => l.behaviour)).toEqual(['good']);
    const f = stack.update(sensors, noWorld, DT, DT);
    expect(f.tone[0]).toBe(2);
  });
});

describe('events, masks, assists', () => {
  it('custom events carry behaviour id and time and last one update', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const h = stack.start(probe('e', { emitEvery: 2 }).def, {}, { fadeIn: 0 });
    stack.update(sensors, noWorld, 0, DT);
    expect(stack.events.map((e) => e.type)).toEqual(['started']);
    stack.update(sensors, noWorld, 0.5, DT);
    expect(stack.events).toEqual([{ type: 'tick', behaviour: 'e', time: 0.5, data: { n: 2 }, layer: h.id }]);
    stack.update(sensors, noWorld, 0.6, DT);
    expect(stack.events.length).toBe(0);
  });

  it('regions mask joints (weight 0, scales 1) and assists on other parts', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    stack.start(probe('m', { tone: 3, toneScale: 0.5, assist: true }).def, {}, { fadeIn: 0, regions: ['leg_l', 'pelvis'] });
    const f = run(stack, 1);
    for (let j = 0; j < J; j++) {
      const inside = rig.jointRegion[j] === 'leg_l' || rig.jointRegion[j] === 'pelvis';
      expect(f.tone[j]).toBe(inside ? 3 : 1);
      expect(f.toneScale[j]).toBe(inside ? 0.5 : 1);
    }
    expect(f.assists.count).toBe(1); // pelvis force kept, left-hand torque dropped
    expect(f.assists.part[0]).toBe(rig.pelvis);
    expect(Array.from(f.assists.vector.subarray(0, 3))).toEqual([0, 100, 0]);
  });

  it('assist overflow is counted and reported, never thrown', () => {
    const stack = createBehaviourStack(rig, createRng(1), { layerAssists: 1 });
    stack.start(probe('o', { assist: true }).def, {}, { fadeIn: 0 });
    run(stack, 1);
    expect(stack.events.find((e) => e.type === 'assistOverflow')?.data).toMatchObject({ dropped: 1 });
  });
});

describe('pooling and identity', () => {
  it('contexts and frames are reused across updates and recycled for new layers', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const a = probe('a');
    const h = stack.start(a.def, {}, { fadeIn: 0 });
    const f = run(stack, 5);
    expect(new Set(a.log.ctxs).size).toBe(1);
    const ctx = a.log.ctxs[0]!;
    expect(ctx.below).toBe(f);
    const out = ctx.out;
    h.stop(0);
    run(stack, 1);
    const b = probe('b');
    stack.start(b.def, {}, { fadeIn: 0 });
    run(stack, 2);
    expect(b.log.ctxs[0]).toBe(ctx); // pooled slot reused
    expect(b.log.ctxs[0]!.out).toBe(out);
  });
});

describe('substep request (ControlFrame.minSubsteps)', () => {
  /** Requests `n` substeps (value read every update, so tests can change it). */
  function subReq(id: string, req: { n: number }) {
    return defineBehaviour({
      id,
      doc: 'test: substep request',
      params: {},
      create() {
        return {
          update(ctx): BehaviourStatus {
            ctx.out.minSubsteps = req.n;
            return 'running';
          },
        };
      },
    });
  }

  it('frames start at 0; the blend takes the max over layers with weight > 0; removal returns to 0', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    expect(run(stack, 1).minSubsteps).toBe(0);
    const ra = { n: 3 }, rb = { n: 2 };
    const ha = stack.start(subReq('a', ra), {}, { fadeIn: 0, fadeOut: 0 });
    const hb = stack.start(subReq('b', rb), {}, { fadeIn: 0, fadeOut: 0, priority: 1 });
    expect(run(stack, 1).minSubsteps).toBe(3); // max, not the top layer's value
    rb.n = 5;
    expect(run(stack, 1).minSubsteps).toBe(5);
    hb.setWeight(0);
    expect(run(stack, 1).minSubsteps).toBe(3); // weight 0: no request
    hb.setWeight(0.01);
    expect(run(stack, 1).minSubsteps).toBe(5); // any weight > 0 requests in full
    hb.stop();
    ha.stop();
    expect(run(stack, 2).minSubsteps).toBe(0);
    expect(stack.layers.length).toBe(0);
  });

  it('fading in counts from its first weighted frame; a layer fading out keeps requesting until removed', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const h = stack.start(subReq('a', { n: 4 }), {}, { fadeIn: 0.1, fadeOut: 0.1 });
    expect(run(stack, 1).minSubsteps).toBe(4); // first frame of the fade-in already has weight > 0
    run(stack, 20); // fully in
    h.stop();
    let f = run(stack, 1);
    expect(f.minSubsteps).toBe(4);
    f = run(stack, 20);
    expect(stack.layers.length).toBe(0);
    expect(f.minSubsteps).toBe(0);
  });

  it('sanitises: NaN / negative -> no request, fractions round up', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const r = { n: NaN };
    stack.start(subReq('a', r), {}, { fadeIn: 0 });
    expect(run(stack, 1).minSubsteps).toBe(0);
    r.n = -3;
    expect(run(stack, 1).minSubsteps).toBe(0);
    r.n = 2.2;
    expect(run(stack, 1).minSubsteps).toBe(3);
  });

  it('frame helpers: createControlFrame / clearToNeutral give 0, copyFrame copies, blendLayer takes the max when weight > 0', () => {
    const a = createControlFrame(J), b = createControlFrame(J), o = createControlFrame(J);
    expect(a.minSubsteps).toBe(0);
    a.minSubsteps = 2;
    b.minSubsteps = 7;
    blendLayer(a, b, 0, o);
    expect(o.minSubsteps).toBe(2);
    blendLayer(a, b, 0.3, o);
    expect(o.minSubsteps).toBe(7);
    b.minSubsteps = 1;
    blendLayer(a, b, 1, o);
    expect(o.minSubsteps).toBe(2);
    copyFrame(b, o);
    expect(o.minSubsteps).toBe(1);
    clearToNeutral(o);
    expect(o.minSubsteps).toBe(0);
  });

  it('minVelocityIterations blends the same way (max over weighted layers, sanitised, cleared)', () => {
    const a = createControlFrame(J), b = createControlFrame(J), o = createControlFrame(J);
    expect(a.minVelocityIterations).toBe(0);
    a.minVelocityIterations = 30;
    b.minVelocityIterations = 40;
    blendLayer(a, b, 0, o);
    expect(o.minVelocityIterations).toBe(30);
    blendLayer(a, b, 0.5, o);
    expect(o.minVelocityIterations).toBe(40);
    b.minVelocityIterations = NaN;
    blendLayer(a, b, 1, o);
    expect(o.minVelocityIterations).toBe(30);
    b.minVelocityIterations = 30.5;
    blendLayer(createControlFrame(J), b, 1, o);
    expect(o.minVelocityIterations).toBe(31);
    copyFrame(a, o);
    expect(o.minVelocityIterations).toBe(30);
    clearToNeutral(o);
    expect(o.minVelocityIterations).toBe(0);
  });

  it('a layer that does not write it requests nothing (cleared to 0 before every update)', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const r = { n: 6 };
    stack.start(subReq('a', r), {}, { fadeIn: 0 });
    stack.start(probe('p').def, {}, { fadeIn: 0, priority: 1 });
    expect(run(stack, 1).minSubsteps).toBe(6);
    r.n = 0;
    expect(run(stack, 1).minSubsteps).toBe(0);
  });
});
