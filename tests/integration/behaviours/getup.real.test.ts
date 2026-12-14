/**
 * The animated get-up on the real world, from real falls (phase 5 runs, no staged poses; docs/GETUP-NOTES.md): the resting
 * pose is classified from the measured body, the matching clip plays and the body ends standing on the balancer, holding
 * 3 s and a light push; unconscious or dying characters stay down; a knocked-out character gets up once it wakes; a shove
 * during the get-up hands the body back to bodyFall without an explosion; same seed, same final state.
 */
import { describe, expect, it } from 'vitest';
import { LIBRARY } from '../../../src/behaviours/library/index.js';
import { PHASE5_SCENARIOS, phase5Checks, runPhase5 } from '../../../src/harness/scenarios/phase5/index.js';

const scenario = (name: string) => {
  const s = PHASE5_SCENARIOS.find((x) => x.name === name);
  if (!s) throw new Error(name);
  return s;
};

describe('animated get-up (real world, after real falls)', () => {
  it('is off by default: no get-up behaviour in the library', () => {
    expect(LIBRARY.some((d) => /getup/i.test(d.id))).toBe(false);
  });

  it('forward fall: classified prone, stands up and holds (balancer, light push)', async () => {
    const s = scenario('push150/0');
    const a = await runPhase5(s, 1);
    expect(a.fell).toBe(true);
    expect(a.startPose).toBe('prone');
    expect(a.stood).toBe(true);
    expect(phase5Checks(s, a).filter((c) => !c.pass).map((c) => c.name)).toEqual([]);
  }, 180000);

  it('backward fall: classified supine, stands up', async () => {
    const a = await runPhase5(scenario('push150/180'), 1);
    expect(a.startPose).toBe('supine');
    expect(a.stood).toBe(true);
  }, 180000);

  it('unconscious, dying or with a disabled leg: stays down with the reason', async () => {
    for (const n of ['refuse/unconscious', 'refuse/legDisabled', 'refuse/dying']) {
      const s = scenario(n);
      const a = await runPhase5(s, 1);
      expect(a.attempts, n).toBe(0);
      expect(a.refused, n).toBe(s.reason);
      expect(phase5Checks(s, a).every((c) => c.pass), n).toBe(true);
    }
  }, 360000);

  it('knocked out: refuses while unconscious, gets up after waking', async () => {
    const a = await runPhase5(scenario('knockout/wake'), 1);
    expect(a.refused).toBe('unconscious');
    expect(a.stood).toBe(true);
  }, 180000);

  it('a shove during the get-up interrupts it, bodyFall takes the body, no explosion', async () => {
    const s = scenario('interrupt/mid');
    const a = await runPhase5(s, 1);
    expect(a.interrupted).toBeGreaterThan(0);
    expect(a.fallRestarted).toBe(true);
    expect(a.shoveSpeed).toBeLessThan(15);
  }, 180000);

  it('deterministic: the same seed gives the same final state', async () => {
    const s = scenario('push150/0');
    const [a, b] = [await runPhase5(s, 2), await runPhase5(s, 2)];
    expect(a.hash).toBe(b.hash);
  }, 360000);
});
