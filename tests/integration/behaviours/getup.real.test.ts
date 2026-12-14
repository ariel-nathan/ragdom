/**
 * bodyGetUp on the real world, from real falls (phase 5 runs, no staged poses). These pin what works today
 * (docs/GETUP-NOTES.md): the resting pose is classified from the measured body, the prone plan gets the body from lying
 * prone up onto hands and knees / sitting back, unconscious or disabled characters stay down, a knocked-out character tries
 * once it wakes, and a shove during a get-up hands back to bodyFall. A full stand-up from a fall is not reached yet, so no
 * test asserts one.
 */
import { describe, expect, it } from 'vitest';
import { LIBRARY } from '../../../src/behaviours/library/index.js';
import { PHASE5_SCENARIOS, phase5Checks, runPhase5 } from '../../../src/harness/scenarios/phase5/index.js';

const scenario = (name: string) => {
  const s = PHASE5_SCENARIOS.find((x) => x.name === name);
  if (!s) throw new Error(name);
  return s;
};

describe('bodyGetUp (real world, after real falls)', () => {
  it('is off by default: not in the library', () => {
    expect(LIBRARY.some((d) => d.id === 'bodyGetUp')).toBe(false);
  });

  it('forward fall: classified prone, the prone plan gets past the push-up (sitting back on the heels)', async () => {
    const a = await runPhase5(scenario('push150/0'), 1);
    expect(a.fell).toBe(true);
    expect(a.startPose).toBe('prone');
    expect(a.furthest).toBeGreaterThanOrEqual(2);
    expect(a.penetration).toBeLessThanOrEqual(0);
    expect(a.limitViolationDeg).toBeLessThan(5);
  }, 120000);

  it('backward fall: classified supine', async () => {
    const a = await runPhase5(scenario('push150/180'), 1);
    expect(a.startPose).toBe('supine');
    expect(a.acted).toBe(true);
  }, 120000);

  it('unconscious or with a disabled leg: stays down', async () => {
    for (const n of ['refuse/unconscious', 'refuse/legDisabled']) {
      const s = scenario(n);
      const a = await runPhase5(s, 1);
      expect(a.acted, n).toBe(false);
      expect(a.refused, n).not.toBe('');
      expect(phase5Checks(s, a).every((c) => c.pass), n).toBe(true);
    }
  }, 240000);

  it('knocked out: refuses while unconscious, tries after waking', async () => {
    const a = await runPhase5(scenario('knockout/wake'), 1);
    expect(a.refused).toBe('unconscious');
    expect(a.acted).toBe(true);
  }, 120000);

  it('a shove during the get-up interrupts it and bodyFall takes the body again', async () => {
    const s = scenario('interrupt/shove');
    const a = await runPhase5(s, 1);
    expect(a.interrupted).toBeGreaterThan(0);
    expect(a.fallRestarted).toBe(true);
  }, 120000);

  it('deterministic: the same seed gives the same final state', async () => {
    const s = scenario('push150/0');
    const [a, b] = [await runPhase5(s, 2), await runPhase5(s, 2)];
    expect(a.hash).toBe(b.hash);
  }, 240000);
});
