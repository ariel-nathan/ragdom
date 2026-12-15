/**
 * Contacts between characters (docs/EXTERNAL-POSE-NOTES.md): two animated walkers into each other, a walker into a
 * standing animated character and into a physical one, under the three shadow contact policies; the per-pair filter;
 * bumpSpeed against a crate.
 */
import { describe, expect, it } from 'vitest';
import { createWorld } from '../../../src/world/index.js';
import { flatTerrain } from '../../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../../src/harness/scenarios/terrainSpawn.js';
import { AnimatedLocomotion } from '../../../src/behaviours/library/locomotion/animated/index.js';
import { CASES, runCase, type ContactCase } from './contactsRun.js';

const byLabel = (s: string): ContactCase => CASES.find((k) => k.label.startsWith(s))!;
const headOn = byLabel('walk 1.4 into walk 1.4 head-on'), past = byLabel('walk 1.4 past'), runRun = byLabel('run 3.5 into run 3.5');
const intoStanding = byLabel('walk 1.4 into standing animated'), intoPhysical = byLabel('walk 1.4 into standing physical');
const T = 120000;

describe('shadow-vs-shadow contacts', () => {
  it('the default policy is "pair"', async () => {
    const w = await createWorld({ seed: 1 });
    const c = spawnOnTerrain(w, flatTerrain(w), { heading: 0 });
    const a = new AnimatedLocomotion(w, c);
    expect(a.shadowContacts).toBe('pair');
    a.dispose();
    w.dispose();
  });

  it('reproduction, old behaviour ("wall"): walkers meeting at 1.4 m/s both take over and fall', async () => {
    const r = await runCase(headOn, 'wall');
    // measured: first touch 2.07 s (hand, closing 0.98 m/s); A 'wall' at once, B stays kinematic and shoves A until its
    // own contact trigger (B 'contact' 2.22 s); both fall
    expect(r.takeovers[0]).toEqual(['A', expect.any(Number), 'wall']);
    expect(r.takeovers.some(([who, , why]) => who === 'B' && why === 'contact')).toBe(true);
    expect(r.fallen).toContain('A');
    expect(r.fallen).toContain('B');
  }, T);

  it('"pair": walking into, past and into a standing animated character never takes over', async () => {
    for (const k of [headOn, past, intoStanding]) {
      const r = await runCase(k, 'pair');
      expect(r.touches.length, k.label).toBeGreaterThan(0); // they do touch
      expect(r.takeovers, k.label).toEqual([]);
      expect(r.modes, k.label).toEqual(['animated', 'animated']);
    }
  }, T);

  it('"pair": two runners (pelvis closing 7 m/s) both go physical in the same step; neither is shoved', async () => {
    const r = await runCase(runRun, 'pair');
    expect(r.takeovers.map(([who, , why]) => `${who} ${why}`).sort()).toEqual(['A shadow', 'B shadow']);
    expect(r.takeovers[0]![1]).toBe(r.takeovers[1]![1]);
    // measured max pelvis speed while physical 3.14 / 2.61 m/s: no faster than their own run (3.5 m/s)
    expect(Math.max(...r.maxV)).toBeLessThan(3.6);
  }, T);

  it('"ignore" and AnimatedLocomotion.ignoreContacts: never a take-over between the two, even running', async () => {
    const a = await runCase(runRun, 'ignore');
    expect(a.takeovers).toEqual([]);
    const b = await runCase({ ...runRun, ignorePair: true }, 'pair');
    expect(b.takeovers).toEqual([]);
    expect(b.modes).toEqual(['animated', 'animated']);
  }, T);

  it('a shadow walking into a physical character: the same under every policy (its contact impulse decides)', async () => {
    const texts: string[] = [];
    for (const p of ['wall', 'pair', 'ignore'] as const) {
      const r = await runCase(intoPhysical, p);
      expect(r.takeovers[0]).toEqual(['A', expect.any(Number), 'contact']);
      texts.push(JSON.stringify([r.takeovers, r.maxV]));
    }
    expect(texts[1]).toBe(texts[0]);
    expect(texts[2]).toBe(texts[0]);
  }, T);
});

describe('bumpSpeed (opt-in): a slow touch of a dynamic body does not take over', () => {
  it('walker into a 40 kg crate: bumpSpeed 0 takes over at the first touch (1.4 m/s), bumpSpeed 2 does not', async () => {
    const off = await runCase(byLabel('walk 1.4 into a 40 kg 0.8 x 1.4 x 0.4 m crate'), 'pair');
    const on = await runCase(byLabel('walk 1.4 into a 40 kg 0.8 x 1.4 x 0.4 m crate, bumpSpeed 2'), 'pair');
    expect(off.touches[0]!).toBeLessThan(2);
    const firstTouch = 1.68; // measured, both runs
    expect(off.takeovers[0]![1]).toBeCloseTo(firstTouch, 2);
    expect(on.takeovers.length === 0 || on.takeovers[0]![1] > firstTouch + 0.1).toBe(true);
  }, T);
});
