/**
 * Phase 2 framework additions: live parameters (setParams / onParams), layer ids
 * on events, StackOptions in the contract, assist capacity/dropped, PRIORITY,
 * rig anatomy metadata preference.
 */
import { describe, expect, it } from 'vitest';
import {
  createBehaviourStack, createRng, defineBehaviour, describeAnatomy, PRIORITY, validateAnatomy,
  type CreateBehaviourStack, type StackOptions,
} from '../../src/behaviours/index.js';
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { HUMANOID } from '../../src/rig/humanoid.js';
import { buildRig, DT, neutralSensors, noWorld } from './fixtures.js';

const rig = buildRig();
const sensors = neutralSensors(rig);

const seen: number[] = [];
const derived: number[] = [];
const live = defineBehaviour({
  id: 'live',
  doc: 'test',
  params: {
    gain: { default: 1, min: 0, max: 2, doc: 'gain' },
    mode: { default: 'a', options: ['a', 'b'], doc: 'mode' },
  },
  create(params) {
    let twice = params.gain * 2;
    return {
      onParams(p) {
        twice = p.gain * 2;
        derived.push(twice);
      },
      update(ctx) {
        seen.push(params.gain);
        ctx.out.tone[0] = twice;
        ctx.out.toneWeight[0] = 1;
        return 'running';
      },
    };
  },
});

describe('live parameters', () => {
  it('setParams updates the params object in place and calls onParams before the next update', () => {
    seen.length = 0;
    derived.length = 0;
    const stack = createBehaviourStack(rig, createRng(1));
    const h = stack.start(live, { gain: 0.5 }, { fadeIn: 0 });
    let f = stack.update(sensors, noWorld, 0, DT);
    expect(f.tone[0]).toBeCloseTo(1, 6);
    h.setParams({ gain: 1.5 });
    expect(derived).toEqual([]); // hook runs lazily, before the next update
    f = stack.update(sensors, noWorld, DT, DT);
    expect(derived).toEqual([3]);
    expect(seen).toEqual([0.5, 1.5]);
    expect(f.tone[0]).toBeCloseTo(3, 6);
    stack.update(sensors, noWorld, 2 * DT, DT);
    expect(derived).toEqual([3]); // once per change
  });

  it('validates like start: unknown keys and bad options throw, out-of-range clamps with a paramClamped event', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const h = stack.start(live, {}, { fadeIn: 0 });
    // @ts-expect-error unknown param
    expect(() => h.setParams({ gian: 1 })).toThrow(/unknown param 'gian'.*gain, mode/);
    // @ts-expect-error not an option
    expect(() => h.setParams({ mode: 'c' })).toThrow(/not one of/);
    stack.update(sensors, noWorld, 0, DT);
    h.setParams({ gain: 5 });
    stack.update(sensors, noWorld, DT, DT);
    const ev = stack.events.find((e) => e.type === 'paramClamped');
    expect(ev?.data).toEqual({ param: 'gain', requested: 5, value: 2, layer: h.id });
    expect(ev?.layer).toBe(h.id);
    expect(seen.at(-1)).toBe(2);
    const strict = createBehaviourStack(rig, createRng(1), { strictParams: true });
    const hs = strict.start(live, {}, { fadeIn: 0 });
    expect(() => hs.setParams({ gain: 5 })).toThrow(/outside/);
  });

  it('missing keys keep their current values; setParams after removal is a no-op', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const h = stack.start(live, { gain: 0.25, mode: 'b' }, { fadeIn: 0, fadeOut: 0 });
    stack.update(sensors, noWorld, 0, DT);
    h.setParams({ mode: 'a' });
    stack.update(sensors, noWorld, DT, DT);
    expect(seen.at(-1)).toBe(0.25);
    h.stop(0);
    stack.update(sensors, noWorld, 2 * DT, DT);
    expect(stack.layers.length).toBe(0);
    expect(() => h.setParams({ gain: 1 })).not.toThrow();
  });

  it('an exception in onParams fails the layer like one in update', () => {
    const bad = defineBehaviour({
      id: 'bad', doc: 'x', params: { a: { default: 0, doc: 'a' } },
      create: () => ({ onParams() { throw new Error('boom'); }, update: () => 'running' }),
    });
    const stack = createBehaviourStack(rig, createRng(1));
    const h = stack.start(bad, {}, { fadeIn: 0 });
    stack.update(sensors, noWorld, 0, DT);
    h.setParams({ a: 1 });
    stack.update(sensors, noWorld, DT, DT);
    expect(h.status).toBe('failed');
    expect(stack.events.find((e) => e.type === 'error')?.data?.message).toBe('boom');
  });
});

describe('contract additions', () => {
  it('every event carries the producing layer id', () => {
    const stack = createBehaviourStack(rig, createRng(1));
    const a = stack.start(live, {}, { fadeIn: 0, fadeOut: 0 });
    const b = stack.start(live, {}, { fadeIn: 0, fadeOut: 0 });
    stack.update(sensors, noWorld, 0, DT);
    expect(stack.events.map((e) => [e.type, e.layer])).toEqual([['started', a.id], ['started', b.id]]);
    a.stop(0);
    stack.update(sensors, noWorld, DT, DT);
    expect(stack.events.map((e) => [e.type, e.layer])).toEqual([['removed', a.id]]);
  });

  it('createBehaviourStack satisfies CreateBehaviourStack with StackOptions; assist buffers report capacity/dropped', () => {
    const make: CreateBehaviourStack = createBehaviourStack;
    const opts: StackOptions = { layerAssists: 2 };
    const flood = defineBehaviour({
      id: 'flood', doc: 'x', params: {},
      create: () => ({
        update(ctx) {
          expect(ctx.out.assists.capacity).toBe(2);
          for (let i = 0; i < 3; i++) ctx.out.assists.addTorque(0, [0, 1, 0]);
          expect(ctx.out.assists.dropped).toBe(1);
          return 'running';
        },
      }),
    });
    const stack = make(rig, createRng(1), opts);
    stack.start(flood, {}, { fadeIn: 0 });
    stack.update(sensors, noWorld, 0, DT);
    expect(stack.events.some((e) => e.type === 'assistOverflow')).toBe(true);
  });

  it('PRIORITY bands are ordered condition < balance < upper body < reactions < overrides', () => {
    expect(PRIORITY.condition).toBe(-100);
    expect(PRIORITY.balance).toBe(0);
    expect(PRIORITY.upperBody).toBeGreaterThan(PRIORITY.balance);
    expect(PRIORITY.reaction).toBeGreaterThan(PRIORITY.upperBodyHigh);
    expect(PRIORITY.override).toBe(100);
  });

  it('prefers RigInfo.jointAnatomy when present (falls back to names otherwise)', () => {
    // A copy of the humanoid whose spine joints have names the inference cannot classify.
    const NEW: Record<string, string> = { lumbar: 'waist', thoracic: 'ribs', neck: 'nape', head: 'skull' };
    const renamed = {
      ...HUMANOID,
      // strip the rig's own anatomy metadata so only the names are left
      parts: HUMANOID.parts.map((p) => (p.joint ? { ...p, joint: { ...p.joint, anatomy: undefined, name: NEW[p.joint.name] ?? p.joint.name } } : p)),
    };
    expect(describeAnatomy(createRigInfo(renamed)).some((d) => d.joint === 'waist')).toBe(false); // names alone: unclassified
    const base = createRigInfo(renamed);
    const real = buildRig();
    const anatomy = real.jointNames.map((n) => describeAnatomy(real).find((d) => d.joint === n)?.class ?? null);
    const withMeta = Object.assign(Object.create(Object.getPrototypeOf(base) as object) as object, base, { jointAnatomy: anatomy });
    const ri = withMeta as typeof base;
    expect(() => validateAnatomy(ri)).not.toThrow();
    const a = describeAnatomy(ri), b = describeAnatomy(real);
    expect(a.map((d) => [d.class, d.dofs])).toEqual(b.map((d) => [d.class, d.dofs]));
    const bad = Object.assign(Object.create(null) as object, base, { jointAnatomy: anatomy.map(() => 'tail') }) as typeof base;
    expect(() => validateAnatomy(bad)).toThrow(/unknown anatomy 'tail'/);
  });
});
