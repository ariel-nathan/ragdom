/**
 * InjuryDirector on the real world (Jolt), standing on bodyBalanceB: an unwounded character with a director is
 * bit-identical to one without; a hit produces the events in order and the hand reaches the wound. The full
 * part × direction × impulse × kind matrix is `npm run phase4:report`.
 */
import { describe, expect, it } from 'vitest';
import { createWorld } from '../../../src/world/index.js';
import type { Character, World } from '../../../src/world/types.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import { InjuryDirector, type InjuryEvent } from '../../../src/behaviours/library/injury/index.js';
import { flatTerrain } from '../../../src/harness/scenarios/terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../../../src/harness/scenarios/terrainSpawn.js';

async function standing(seed: number): Promise<{ world: World; c: Character }> {
  const world = await createWorld({ seed });
  const terrain = flatTerrain(world);
  const c = spawnOnTerrain(world, terrain, { heading: 0 });
  c.behaviours.start(bodyBalanceB);
  holdSpawnPose(c);
  return { world, c };
}
function hashStates(c: Character, h: number): number {
  const s = c.sensors.states;
  const u = new Uint32Array(s.buffer, s.byteOffset, s.length);
  for (let i = 0; i < u.length; i++) h = Math.imul(h ^ u[i]!, 0x01000193) >>> 0;
  return h;
}

describe('InjuryDirector (real world)', () => {
  it('an unwounded character with a director moves exactly as one without', async () => {
    const run = async (withDirector: boolean): Promise<number> => {
      const { world, c } = await standing(4);
      const d = withDirector ? new InjuryDirector(c) : null;
      let h = 2166136261;
      for (let k = 0; k < 180; k++) { world.step(); d?.update(); h = hashStates(c, h); }
      d?.dispose();
      return h;
    };
    expect(await run(true)).toBe(await run(false));
  }, 60_000);

  it('a chest shot: events in order, the hand goes to the wound and holds it', async () => {
    const { world, c } = await standing(2);
    const d = new InjuryDirector(c);
    for (let k = 0; k < 60; k++) { world.step(); d.update(); }
    const w = d.applyHit({ part: 'spine_upper', direction: [0, 0, -1], impulse: 10, kind: 'bullet' });
    expect(w.zone).toBe('chest');
    const types: string[] = d.events.map((e: InjuryEvent) => e.type);
    let reachedAt = -1;
    let minDist = Infinity;
    const wp = new Float64Array(3);
    for (let k = 0; k < 180; k++) {
      world.step(); d.update();
      for (const e of d.events) types.push(e.type);
      if (d.heldWound === w.id && reachedAt < 0) reachedAt = k;
      const p = d.woundWorldPoint(w, wp);
      const st = c.sensors.states;
      if (k > 120) for (const hand of ['hand_l', 'hand_r']) { // hand centre to the wound point, in the last second
        const hi = 13 * c.rig.partIndex(hand);
        minDist = Math.min(minDist, Math.hypot(st[hi]! - p[0]!, st[hi + 1]! - p[1]!, st[hi + 2]! - p[2]!));
      }
    }
    expect(types.slice(0, 5), types.join(',')).toEqual(['hit', 'wound', 'bleedStart', 'stun', 'stageChanged']);
    expect(types).toContain('pressure');
    const hands = types.filter((t) => t === 'hand');
    expect(hands.length).toBeGreaterThanOrEqual(2); // start, reached
    expect(reachedAt).toBeGreaterThan(0);
    expect(minDist).toBeLessThan(0.15);
    expect(d.stage).toBe('wounded');
    d.dispose();
  }, 60_000);

  it('a disabled left arm: the right hand goes to a chest wound', async () => {
    const { world, c } = await standing(3);
    const d = new InjuryDirector(c);
    for (let k = 0; k < 60; k++) { world.step(); d.update(); }
    d.applyHit({ part: 'upperarm_l', direction: [1, 0, 0], impulse: 10, kind: 'bullet', damage: 1, arterial: false }); // (entry on the inner side: forbid the brachial artery, this test is about the hand)
    for (let k = 0; k < 30; k++) { world.step(); d.update(); }
    const chest = d.applyHit({ part: 'spine_upper', direction: [0, 0, -1], impulse: 10, kind: 'bullet', damage: 0.85 }); // (0.9 would be an instant kill: chest lethal 0.9)
    // 0.85: the chest must out-bleed the held arm wound 1.5× to take the hand (score 11.05 vs 7 × 1.5 = 10.5)
    const starts: string[] = [];
    for (let k = 0; k < 150; k++) {
      world.step(); d.update();
      for (const e of d.events) if (e.type === 'hand' && e.state === 'start' && e.woundId === chest.id) starts.push(e.hand);
    }
    expect(starts[0]).toBe('right');
    expect(d.heldWound).toBe(chest.id);
    d.dispose();
  }, 60_000);

  it('a walking controller handle gets the strength and the leg favour once per step (one reused object)', async () => {
    const { world, c } = await standing(6);
    const calls: { strength?: number; favourLeft?: number; favourRight?: number }[] = [];
    const seen = new Set<object>();
    const handle = { setCondition(k: { strength?: number; favourLeft?: number; favourRight?: number }): void { calls.push({ ...k }); seen.add(k); } };
    const d = new InjuryDirector(c, { locomotion: handle });
    for (let k = 0; k < 30; k++) { world.step(); d.update(); }
    expect(calls.length).toBe(30);
    expect(calls[29]).toEqual({ strength: 1, favourLeft: 0, favourRight: 0, holding: false }); // holding: a hand is on a wound
    d.applyHit({ part: 'thigh_l', direction: [0, 0, -1], impulse: 10, kind: 'bullet', damage: 0.5, arterial: false });
    for (let k = 0; k < 60; k++) { world.step(); d.update(); }
    expect(calls.length).toBe(90);
    const last = calls[89]!;
    expect(last.strength).toBeCloseTo(d.strength, 12);
    expect(last.favourLeft).toBeGreaterThan(0); // the left thigh is spared (a limp)
    expect(last.favourRight).toBe(0);
    expect(seen.size).toBe(1); // no allocation per step
    d.setLocomotion(null);
    world.step(); d.update();
    expect(calls.length).toBe(90);
    d.dispose();
  }, 60_000);

  it('a shattered shin (damage 1): stagger on the other leg for the seeded delay, then a controlled descent', async () => {
    const { world, c } = await standing(5);
    // defaults: legGoneLift on, but a 15 N·s hit is above legGoneLiftMaxImpulse, so no lift (stagger, then descent)
    const d = new InjuryDirector(c);
    for (let k = 0; k < 60; k++) { world.step(); d.update(); }
    d.applyHit({ part: 'shin_r', direction: [0, 0, -1], impulse: 15, kind: 'bullet', damage: 1 });
    const lg: { phase: string; delay: number; limb: string; k: number }[] = [];
    for (const e of d.events) if (e.type === 'legGone') lg.push({ phase: e.phase, delay: e.delay, limb: e.limb, k: -1 });
    for (let k = 0; k < 90; k++) {
      world.step(); d.update();
      for (const e of d.events) if (e.type === 'legGone') lg.push({ phase: e.phase, delay: e.delay, limb: e.limb, k });
    }
    expect(lg.map((e) => e.phase), JSON.stringify(lg)).toEqual(['stagger', 'descent']);
    expect(lg[0]!.limb).toBe('legR');
    expect(lg[0]!.delay).toBeGreaterThanOrEqual(0.5);
    expect(lg[0]!.delay).toBeLessThanOrEqual(1);
    expect(Math.abs((lg[1]!.k - lg[0]!.k) / 60 - lg[0]!.delay)).toBeLessThan(0.04);
    expect(d.fall).not.toBeNull();
    d.dispose();
  }, 60_000);
  it('a broken shin gives while standing: ankle (and passively knee) swing freely under a poke (looseLegs); a thigh muscle wound does not', async () => {
    const S = 13;
    const rel = (st: Float32Array, a: number, b: number): number => {
      const oa = a * S + 3, ob = b * S + 3;
      const dot = Math.abs(st[oa]! * st[ob]! + st[oa + 1]! * st[ob + 1]! + st[oa + 2]! * st[ob + 2]! + st[oa + 3]! * st[ob + 3]!);
      return 2 * Math.acos(Math.min(1, dot));
    };
    // poke the foot 20 steps after the hit (legGone's stagger, still standing): largest ankle / knee excursion in 20 steps
    const poke = async (part: 'shin_r' | 'thigh_r', looseLegs: boolean): Promise<[number, number]> => {
      const { world, c } = await standing(1);
      const d = new InjuryDirector(c, { looseLegs, legGoneLift: false });
      const P = (n: string): number => c.rig.partNames.indexOf(n);
      const thigh = P('thigh_r'), shin = P('shin_r'), foot = P('foot_r'), st = c.sensors.states;
      for (let k = 0; k < 60; k++) { world.step(); d.update(); }
      d.applyHit({ part, direction: [0, 0, -1], impulse: 3, kind: 'bullet', damage: 0.7, ...(part === 'shin_r' ? { damageType: 'bone' as const } : {}) });
      let a1 = 0, k1 = 0, pa = 0, pk = 0;
      for (let k = 0; k <= 40; k++) {
        world.step(); d.update();
        expect(d.fall, `standing at step ${k}`).toBeNull();
        if (k === 20) { a1 = rel(st, shin, foot); k1 = rel(st, thigh, shin); c.applyImpulse(foot, [0, 0, 1], [st[foot * S]!, st[foot * S + 1]!, st[foot * S + 2]!]); }
        if (k > 20) { pa = Math.max(pa, Math.abs(rel(st, shin, foot) - a1)); pk = Math.max(pk, Math.abs(rel(st, thigh, shin) - k1)); }
      }
      d.dispose(); world.dispose();
      return [pa, pk];
    };
    const [aHeld, kHeld] = await poke('shin_r', false), [aLoose, kLoose] = await poke('shin_r', true);
    expect(aLoose, `ankle ${aHeld} -> ${aLoose} rad`).toBeGreaterThan(5 * aHeld);
    expect(aLoose).toBeGreaterThan(0.17); // ~10 degrees
    expect(kLoose, `knee ${kHeld} -> ${kLoose} rad`).toBeGreaterThan(5 * kHeld);
    const [aT0, kT0] = await poke('thigh_r', false), [aT1, kT1] = await poke('thigh_r', true);
    expect([aT1, kT1]).toEqual([aT0, kT0]); // muscle damage: no structural loss, nothing loose
  }, 60_000);
  it('legGone with the lift: stands on the good leg with the broken shin foot up and dangling, then descends', async () => {
    const S = 13;
    const rel = (st: Float32Array, a: number, b: number): number => {
      const oa = a * S + 3, ob = b * S + 3;
      const dot = Math.abs(st[oa]! * st[ob]! + st[oa + 1]! * st[ob + 1]! + st[oa + 2]! * st[ob + 2]! + st[oa + 3]! * st[ob + 3]!);
      return 2 * Math.acos(Math.min(1, dot));
    };
    const { world, c } = await standing(1);
    const d = new InjuryDirector(c, { legGoneLift: true });
    const shin = c.rig.partNames.indexOf('shin_r'), foot = c.rig.partNames.indexOf('foot_r'), st = c.sensors.states;
    for (let k = 0; k < 60; k++) { world.step(); d.update(); }
    const a0 = rel(st, shin, foot);
    d.applyHit({ part: 'shin_r', direction: [0, 0, -1], impulse: 3, kind: 'bullet', damage: 0.7, damageType: 'bone' });
    const phases: string[] = [];
    let air = 0, clr = 0, dangle = 0, k = 0;
    for (; k < 240 && !d.fall; k++) {
      world.step(); d.update();
      for (const e of d.events) if (e.type === 'legGone') phases.push(e.phase);
      for (const e of c.behaviours.events) expect(e.type === 'balanceLost' ? (e.data as { reason?: string }).reason : '').not.toBe('singleSupport');
      const f = c.sensors.footR;
      if (!f.contact && phases.length === 2) { air++; clr = Math.max(clr, f.clearance); dangle = Math.max(dangle, rel(st, shin, foot) - a0); }
    }
    // the lift comes once the hit's transient has passed (a 3 N·s hit: ~0.1 s), between the stagger and the descent
    expect(phases).toEqual(['stagger', 'lift', 'descent']);
    expect(d.fall).not.toBeNull();
    expect(air / 60, 'seconds with the foot up').toBeGreaterThan(0.4);
    expect(clr).toBeGreaterThan(0.04);
    expect(dangle * 180 / Math.PI, 'ankle drop while up (deg)').toBeGreaterThan(10);
    d.dispose(); world.dispose();
  }, 60_000);
});
