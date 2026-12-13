import { describe, expect, expectTypeOf, it } from 'vitest';
import {
  createBehaviourStack, createRng, defineBehaviour, describeBehaviour, holdPose, relax, validateParams,
  type BehaviourDef,
} from '../../src/behaviours/index.js';
import { buildRig } from './fixtures.js';

const rig = buildRig();

const sway = defineBehaviour({
  id: 'sway',
  doc: 'Test behaviour.',
  params: {
    amplitude: { default: 0.05, min: 0, max: 0.3, unit: 'rad', doc: 'Peak lean.' },
    side: { default: 'both', options: ['both', 'left', 'right'], doc: 'Which side.' },
    enabled: { default: true, doc: 'On/off.' },
    label: { default: 'x', doc: 'Free text.' },
    gain: { default: 2, doc: 'Unbounded.' },
  },
  create(params) {
    expectTypeOf(params.amplitude).toEqualTypeOf<number>();
    expectTypeOf(params.side).toEqualTypeOf<'both' | 'left' | 'right'>();
    expectTypeOf(params.enabled).toEqualTypeOf<boolean>();
    expectTypeOf(params.label).toEqualTypeOf<string>();
    if (Math.random() > 2) {
      // @ts-expect-error params are readonly (and frozen at runtime)
      params.amplitude = 1;
    }
    // @ts-expect-error unknown param
    void params.nope;
    return { update: () => 'running' };
  },
});

describe('defineBehaviour type inference', () => {
  it('infers the params type for create() and for stack.start()', () => {
    expectTypeOf(sway).toEqualTypeOf<BehaviourDef<{ amplitude: number; side: 'both' | 'left' | 'right'; enabled: boolean; label: string; gain: number }>>();
    const stack = createBehaviourStack(rig, createRng(1));
    stack.start(sway, { amplitude: 0.1, side: 'left' });
    // @ts-expect-error not one of the options
    expect(() => stack.start(sway, { side: 'up' })).toThrow(/not one of both, left, right/);
    // @ts-expect-error wrong type
    expect(() => stack.start(sway, { amplitude: 'big' })).toThrow(/expected a number/);
    // @ts-expect-error unknown key
    expect(() => stack.start(sway, { amplitud: 0.1 })).toThrow(/unknown param 'amplitud'. Valid params: amplitude, side, enabled, label, gain/);
    expectTypeOf(holdPose).toMatchTypeOf<BehaviourDef<{ tone: number }>>();
    // @ts-expect-error not a library pose
    expect(() => stack.start(holdPose, { pose: 'cartwheel' })).toThrow(/not one of/);
  });
});

describe('validateParams', () => {
  it('fills defaults; undefined counts as missing; result is frozen', () => {
    const { values, clamped } = validateParams(sway, { amplitude: undefined, gain: 7 });
    expect(values).toEqual({ amplitude: 0.05, side: 'both', enabled: true, label: 'x', gain: 7 });
    expect(clamped).toEqual([]);
    expect(Object.isFrozen(values)).toBe(true);
    expect(validateParams(sway).values.side).toBe('both');
  });

  it('clamps numbers and reports, or throws in strict mode', () => {
    const r = validateParams(sway, { amplitude: 5 });
    expect(r.values.amplitude).toBe(0.3);
    expect(r.clamped).toEqual([{ param: 'amplitude', requested: 5, value: 0.3 }]);
    expect(validateParams(sway, { amplitude: -1 }).values.amplitude).toBe(0);
    expect(() => validateParams(sway, { amplitude: 5 }, { strict: true })).toThrow(/outside \[0, 0.3\]/);
    expect(() => validateParams(sway, { amplitude: NaN })).toThrow(/finite/);
    expect(() => validateParams(sway, { enabled: 1 as unknown as boolean })).toThrow(/expected a boolean/);
  });

  it('stack turns clamping into a paramClamped event on the next update (or throws with strictParams)', async () => {
    const { neutralSensors, noWorld } = await import('./fixtures.js');
    const stack = createBehaviourStack(rig, createRng(1));
    stack.start(sway, { amplitude: 9 });
    stack.update(neutralSensors(rig), noWorld, 0, 1 / 60);
    const ev = stack.events.find((e) => e.type === 'paramClamped');
    expect(ev?.data).toMatchObject({ param: 'amplitude', requested: 9, value: 0.3 });
    const strict = createBehaviourStack(rig, createRng(1), { strictParams: true });
    expect(() => strict.start(sway, { amplitude: 9 })).toThrow(RangeError);
    expect(strict.layers.length).toBe(0);
  });

  it('rejects inconsistent declarations at define time', () => {
    const mk = (params: Record<string, unknown>) => () =>
      defineBehaviour({ id: 'bad', doc: '', params: params as never, create: () => ({ update: () => 'running' as const }) });
    expect(mk({ a: { default: 5, min: 0, max: 1, doc: '' } })).toThrow(/default 5 > max 1/);
    expect(mk({ a: { default: 'q', options: ['x', 'y'], doc: '' } })).toThrow(/not one of/);
    expect(mk({ a: { default: true, min: 0, doc: '' } })).toThrow(/boolean/);
    expect(mk({ a: { default: 1, options: ['x'], doc: '' } })).toThrow(/options/);
    expect(mk({ a: { default: 1, min: 2, max: 1, doc: '' } })).toThrow(/min > max/);
  });
});

describe('describeBehaviour', () => {
  it('produces plain JSON', () => {
    const d = describeBehaviour(sway);
    expect(JSON.parse(JSON.stringify(d))).toEqual(d);
    expect(d.id).toBe('sway');
    expect(d.params.map((p) => p.name)).toEqual(['amplitude', 'side', 'enabled', 'label', 'gain']);
    expect(d.params[0]).toEqual({ name: 'amplitude', type: 'number', default: 0.05, min: 0, max: 0.3, unit: 'rad', doc: 'Peak lean.' });
    expect(d.params[1]).toEqual({ name: 'side', type: 'string', default: 'both', options: ['both', 'left', 'right'], doc: 'Which side.' });
    expect(describeBehaviour(relax).params.find((p) => p.name === 'curve')?.options).toEqual(['linear', 'smooth']);
  });
});
