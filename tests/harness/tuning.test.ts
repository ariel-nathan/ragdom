import { afterEach, describe, expect, it } from 'vitest';
import { BALANCE_B_TUNING } from '../../src/behaviours/library/balance2/controller.js';
import { applyTune, parseTune, pushScenario, setBalanceImpl, validateTune } from '../../src/harness/scenarios/phase2/index.js';
import { runScenario } from '../../src/harness/index.js';
import { createWorld } from '../../src/world/index.js';

afterEach(() => {
  setBalanceImpl(undefined);
  delete process.env.PHASE2_TUNE;
});

describe('phase 2 tuning overrides', () => {
  it('parses JSON objects only', () => {
    expect(parseTune('')).toEqual({});
    expect(parseTune('{"pdFollow": 0.5}')).toEqual({ pdFollow: 0.5 });
    expect(() => parseTune('[1]')).toThrow(/object/);
    expect(() => parseTune('{bad')).toThrow(/JSON/);
  });

  it('unknown keys and wrong types are errors', () => {
    expect(() => validateTune({ noSuchKnob: 1 }, 'B')).toThrow(/unknown tuning key "noSuchKnob"/);
    expect(() => validateTune({ pdFollow: 'x' }, 'B')).toThrow(/is a number/);
  });

  it('applies to the B tuning object and restores the previous values', () => {
    const before = BALANCE_B_TUNING.pdFollow;
    const restore = applyTune({ pdFollow: before + 0.1 }, 'B');
    expect(BALANCE_B_TUNING.pdFollow).toBeCloseTo(before + 0.1);
    restore();
    expect(BALANCE_B_TUNING.pdFollow).toBe(before);
  });

  it('a scenario run applies PHASE2_TUNE during the run and restores it after the judge', async () => {
    setBalanceImpl('B');
    const before = BALANCE_B_TUNING.pdFollow;
    process.env.PHASE2_TUNE = JSON.stringify({ pdFollow: before + 0.1 });
    const sc = pushScenario(0, 10);
    let seen = Number.NaN;
    const inner = sc.onStep!;
    const wrapped = { ...sc, onStep: (ctx: Parameters<typeof inner>[0]) => { seen = BALANCE_B_TUNING.pdFollow; inner(ctx); }, duration: 0.2 };
    await runScenario(wrapped, (seed) => createWorld({ seed }), { seeds: [1] });
    expect(seen).toBeCloseTo(before + 0.1);
    expect(BALANCE_B_TUNING.pdFollow).toBe(before);
  });
});
