/**
 * The injury host API on the real world (Jolt, standing on bodyBalanceB): weapon profiles, mortal wounds, host kill,
 * delayed knockout, per-director zone tables, describeHit, serialize / restore onto a freshly spawned character, and the
 * stagger couple. Model-only behaviour: tests/behaviours/injury.api.test.ts.
 */
import { describe, expect, it } from 'vitest';
import { createWorld } from '../../../src/world/index.js';
import type { Character, World } from '../../../src/world/types.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import {
  createWeaponProfile, InjuryDirector, staggerImpulse, ZONE_SPECS, type InjuryDirectorOptions, type InjuryEvent,
} from '../../../src/behaviours/library/injury/index.js';
import { flatTerrain } from '../../../src/harness/scenarios/terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../../../src/harness/scenarios/terrainSpawn.js';

const S = 13;
async function standing(seed: number): Promise<{ world: World; c: Character }> {
  const world = await createWorld({ seed });
  const terrain = flatTerrain(world);
  const c = spawnOnTerrain(world, terrain, { heading: 0 });
  c.behaviours.start(bodyBalanceB);
  holdSpawnPose(c);
  return { world, c };
}
async function settled(seed: number, opts: InjuryDirectorOptions = {}): Promise<{ world: World; c: Character; d: InjuryDirector }> {
  const { world, c } = await standing(seed);
  const d = new InjuryDirector(c, opts);
  for (let k = 0; k < 60; k++) { world.step(); d.update(); }
  return { world, c, d };
}
function hashStates(c: Character, h: number): number {
  const s = c.sensors.states;
  const u = new Uint32Array(s.buffer, s.byteOffset, s.length);
  for (let i = 0; i < u.length; i++) h = Math.imul(h ^ u[i]!, 0x01000193) >>> 0;
  return h;
}
const run = (world: World, d: InjuryDirector, n: number, ev: InjuryEvent[] = []): InjuryEvent[] => { for (let k = 0; k < n; k++) { world.step(); d.update(); ev.push(...d.events); } return ev; };
const deaths = (ev: InjuryEvent[]): Extract<InjuryEvent, { type: 'dead' }>[] => ev.filter((e) => e.type === 'dead') as never;

describe('InjuryDirector host API (real world)', () => {
  it('an empty weapon profile hits exactly like no profile (bit-identical)', async () => {
    const go = async (weapon: boolean): Promise<number> => {
      const { world, c, d } = await settled(3);
      d.applyHit({ part: 'spine_upper', direction: [0, 0, -1], impulse: 15, kind: 'bullet', ...(weapon ? { weapon: createWeaponProfile({ kind: 'bullet' }) } : {}) });
      let h = 2166136261;
      for (let k = 0; k < 120; k++) { world.step(); d.update(); h = hashStates(c, h); }
      d.dispose(); world.dispose();
      return h;
    };
    expect(await go(true)).toBe(await go(false));
  }, 60_000);

  it('a mortal chest shot (weapon profile): the reaction and the hand first, then death in the seeded range, then the fall', async () => {
    const revolver = createWeaponProfile({ kind: 'bullet', severity: 0.95, mortalZones: { chest: [3, 5], head: [1.2, 2] } });
    const { world, d } = await settled(2);
    const w = d.applyHit({ part: 'spine_upper', direction: [0, 0, -1], impulse: 18, weapon: revolver });
    expect(w.severity).toBe(0.95); // over the chest lethal threshold 0.9: a plain hit would kill at once
    const ev = run(world, d, 360);
    const m = ev.find((e) => e.type === 'mortal') as Extract<InjuryEvent, { type: 'mortal' }>;
    expect(m.delay).toBeGreaterThanOrEqual(3); expect(m.delay).toBeLessThanOrEqual(5);
    const dd = deaths(ev);
    expect(dd.map((e) => [e.cause, e.woundId])).toEqual([['mortal', w.id]]);
    expect(dd[0]!.time - w.time).toBeCloseTo(m.delay, 1);
    const handStart = ev.find((e) => e.type === 'hand' && e.state === 'start');
    expect(handStart && handStart.time < dd[0]!.time).toBe(true);
    expect(d.fall).not.toBeNull();
    d.dispose(); world.dispose();
  }, 60_000);

  it('kill(): dead (cause host) at the next update and down; kill({ reaction }) plays the reaction first', async () => {
    const a = await settled(4);
    a.d.kill();
    const ev = run(a.world, a.d, 60);
    expect(deaths(ev).map((e) => e.cause)).toEqual(['host']);
    expect(a.d.fall).not.toBeNull();
    a.d.dispose(); a.world.dispose();

    const b = await settled(4);
    const w = b.d.applyHit({ part: 'spine_upper', direction: [0, 0, -1], impulse: 12, kind: 'bullet', damage: 0.5 });
    run(b.world, b.d, 90); // the first reaction is over
    expect(b.d.state.S[3]).toBeLessThan(0.05); // S_TRUNK
    const t0 = b.d.model.time;
    b.d.kill({ reaction: true });
    expect(b.d.state.S[3]).toBeGreaterThan(0.3); // the trunk reaction again
    const ev2 = run(b.world, b.d, 60);
    const dd = deaths(ev2);
    expect(dd.map((e) => [e.cause, e.woundId])).toEqual([['host', w.id]]);
    expect(dd[0]!.time - t0).toBeCloseTo(0.4, 1);
    b.d.dispose(); b.world.dispose();
  }, 60_000);

  it('a head shot with knockoutDelay: conscious and reacting for the delay, then knocked out and falling', async () => {
    const { world, d } = await settled(5);
    const w = d.applyHit({ part: 'head', direction: [0, 0, -1], impulse: 10, kind: 'bullet', damage: 0.7, lethal: false, knockoutDelay: 0.6 });
    const ev = run(world, d, 30);
    expect(d.stage).not.toBe('unconscious');
    expect(ev.some((e) => e.type === 'knockout')).toBe(false);
    run(world, d, 90, ev);
    const ko = ev.find((e) => e.type === 'knockout') as Extract<InjuryEvent, { type: 'knockout' }>;
    expect(ko.time - w.time).toBeCloseTo(0.6, 1);
    expect(ev.some((e) => e.type === 'unconscious')).toBe(true);
    expect(d.fall).not.toBeNull();
    d.dispose(); world.dispose();
  }, 60_000);

  it('zone tables per director: a lower chest threshold kills an 18 N·s shot; the default director and ZONE_SPECS are untouched', async () => {
    const t = await settled(6, { zones: { chest: { lethal: 0.6 } } });
    const p = await settled(6);
    t.d.applyHit({ part: 'spine_upper', direction: [0, 0, -1], impulse: 18, kind: 'bullet' });
    p.d.applyHit({ part: 'spine_upper', direction: [0, 0, -1], impulse: 18, kind: 'bullet' });
    expect([t.d.stage, p.d.stage]).toEqual(['dead', 'wounded']);
    expect([t.d.zoneTable.chest.lethal, p.d.zoneTable.chest.lethal, ZONE_SPECS.chest.lethal]).toEqual([0.6, 0.9, 0.9]);
    expect(() => new InjuryDirector(p.c, { zones: { chest: { lethal: -1 } } })).toThrow();
    for (const x of [t, p]) { x.d.dispose(); x.world.dispose(); }
  }, 60_000);

  it('describeHit predicts the next applyHit (same point and options) and changes nothing', async () => {
    const opts = [
      { part: 'thigh_l', direction: [0, 0, -1] as const, impulse: 20, kind: 'bullet' as const },
      { part: 'head', direction: [0, 0, -1] as const, impulse: 18, kind: 'bullet' as const },
      { part: 'neck', direction: [-1, 0, 0] as const, impulse: 20, kind: 'blade' as const, mortal: true },
    ];
    for (const o of opts) {
      const a = await settled(7, { config: { seed: 3 } });
      const w = a.d.applyHit({ ...o, direction: [...o.direction] });
      const b = await settled(7, { config: { seed: 3 } });
      const before = JSON.stringify(b.d.serialize());
      const r = b.d.describeHit(o.part, w.local, { ...o, direction: [...o.direction] });
      expect(JSON.stringify(b.d.serialize())).toBe(before);
      expect([r.zone, r.severity, r.bleedRate, r.arterial, r.damageType, r.wouldKill]).toEqual([w.zone, w.severity, w.bleedRate0, w.arterial, w.damageType, a.d.stage === 'dead']);
      if (o.mortal) expect(r.mortalDelay).toBeCloseTo(a.d.deathIn, 9);
      for (const x of [a, b]) { x.d.dispose(); x.world.dispose(); }
    }
  }, 60_000);
});

describe('InjuryDirector serialize / restore (real world)', () => {
  // the physiology after a restore on a freshly spawned character, step by step against the uninterrupted run
  it('without the hand: the model continues bit-identically (wounds, blood, stages, the scheduled death)', async () => {
    const opts = { config: { timeScale: 20, seed: 5 }, reach: false } as const;
    const a = await settled(1, opts);
    a.d.applyHit({ part: 'thigh_r', direction: [0, 0, -1], impulse: 12, kind: 'bullet', damage: 0.6, arterial: false, mortal: 9 });
    a.d.applyHit({ part: 'upperarm_l', direction: [1, 0, 0], impulse: 6, kind: 'blade', damage: 0.4, arterial: false });
    run(a.world, a.d, 180);
    const saved = JSON.stringify(a.d.serialize());
    const ref: string[] = [], refEv: string[] = [];
    for (let k = 0; k < 480; k++) {
      a.world.step(); a.d.update();
      ref.push(JSON.stringify(a.d.model.snapshot()));
      for (const e of a.d.events) if (e.type !== 'legGone') refEv.push(JSON.stringify(e));
    }
    expect(deaths(refEv.map((s) => JSON.parse(s))).map((e) => e.cause)).toEqual(['mortal']);
    a.d.dispose(); a.world.dispose();

    // a new world (another seed, the character spawned elsewhere in time): restore and continue
    const { world, c } = await standing(9);
    for (let k = 0; k < 30; k++) world.step();
    const b = InjuryDirector.restore(c, JSON.parse(saved), { reach: false });
    const got: string[] = [], gotEv: string[] = [];
    for (let k = 0; k < 480; k++) {
      world.step(); b.update();
      got.push(JSON.stringify(b.model.snapshot()));
      for (const e of b.events) if (e.type !== 'legGone') gotEv.push(JSON.stringify(e));
    }
    for (let k = 0; k < 480; k++) expect(got[k], `step ${k}`).toBe(ref[k]);
    expect(gotEv).toEqual(refEv);
    expect(b.stage).toBe('dead');
    b.dispose(); world.dispose();
  }, 60_000);

  it('with the hand: the held wound gets the hand again and stays pressed; blood loss tracks the uninterrupted run', async () => {
    const opts = { config: { timeScale: 5, seed: 2 } } as const;
    const a = await settled(2, opts);
    const w = a.d.applyHit({ part: 'spine_lower', direction: [0, 0, -1], impulse: 10, kind: 'bullet', damage: 0.5 });
    run(a.world, a.d, 150);
    expect(a.d.heldWound).toBe(w.id);
    expect(a.d.wounds[0]!.pressure).toBe(true);
    const saved = a.d.serialize();
    expect(saved.director.held?.wound).toBe(w.id);
    run(a.world, a.d, 240);
    const refLost = a.d.model.bloodLost;
    a.d.dispose(); a.world.dispose();

    const { world, c } = await standing(8);
    const b = InjuryDirector.restore(c, JSON.parse(JSON.stringify(saved)), opts);
    expect(b.heldWound).toBe(w.id);
    expect(b.wounds[0]!.pressure).toBe(true); // kept while the hand travels
    const ev = run(world, b, 240);
    expect(ev.some((e) => e.type === 'hand' && e.state === 'reached')).toBe(true);
    expect(b.heldWound).toBe(w.id);
    expect(Math.abs(b.model.bloodLost - refLost) / refLost).toBeLessThan(0.02);
    b.dispose(); world.dispose();
  }, 60_000);

  it('a state taken while down: the restored body goes down again; versions are checked', async () => {
    const a = await settled(3, { config: { timeScale: 30 } });
    a.d.applyHit({ part: 'thigh_l', direction: [0, 0, -1], impulse: 12, kind: 'bullet', damage: 0.8, arterial: false });
    let k = 0;
    for (; k < 900 && !(a.d.fall && a.d.stage === 'downed'); k++) { a.world.step(); a.d.update(); }
    run(a.world, a.d, 30);
    expect(a.d.fall).not.toBeNull();
    const saved = a.d.serialize();
    expect(saved.director.down).toBe(true);
    a.d.dispose(); a.world.dispose();
    const { world, c } = await standing(4);
    const b = InjuryDirector.restore(c, saved);
    run(world, b, 120);
    expect(b.fall).not.toBeNull();
    expect(c.sensors.states[c.rig.partIndex('pelvis') * S + 1]!).toBeLessThan(0.6);
    expect(() => InjuryDirector.restore(c, { ...saved, version: 2 } as never)).toThrow(/version/);
    expect(() => InjuryDirector.restore(c, {} as never)).toThrow(/not an injury state/);
    b.dispose(); world.dispose();
  }, 60_000);
});

describe('stagger (real world)', () => {
  it('staggerImpulse at the default strength right after a chest hit: a visible stagger in every direction, nobody falls (seeds 1-3)', async () => {
    const dirs: [number, number, number][] = [[0, 0, -1], [0, 0, 1], [1, 0, 0], [-1, 0, 0]];
    for (const dir of dirs) for (const seed of [1, 2, 3]) {
      const { world, c, d } = await settled(seed);
      const pel = c.rig.partIndex('pelvis'), st = c.sensors.states;
      const x0 = st[pel * S]!, z0 = st[pel * S + 2]!, y0 = st[pel * S + 1]!;
      d.applyHit({ part: 'spine_upper', direction: dir, impulse: 18, kind: 'bullet', damage: 0.6, lethal: false });
      const r = staggerImpulse(c, { direction: dir });
      expect(r.chest).toBeCloseTo(0.8 * r.budget, 9);
      let travel = 0, low = Infinity;
      for (let k = 0; k < 240; k++) { world.step(); d.update(); travel = Math.max(travel, Math.hypot(st[pel * S]! - x0, st[pel * S + 2]! - z0)); low = Math.min(low, st[pel * S + 1]!); }
      expect(low, `dir ${dir} seed ${seed}`).toBeGreaterThan(0.6 * y0);
      expect(travel, `dir ${dir} seed ${seed}`).toBeGreaterThan(0.25);
      d.dispose(); world.dispose();
    }
  }, 120_000);

  it('applyHit({ stagger }) applies the same couple along the hit', async () => {
    const go = async (viaHit: boolean): Promise<number> => {
      const { world, c, d } = await settled(2);
      d.applyHit({ part: 'spine_upper', direction: [0, 0, -1], impulse: 18, kind: 'bullet', damage: 0.6, lethal: false, ...(viaHit ? { stagger: 0.8 } : {}) });
      if (!viaHit) staggerImpulse(c, { direction: [0, 0, -1], strength: 0.8 });
      let h = 2166136261;
      for (let k = 0; k < 60; k++) { world.step(); d.update(); h = hashStates(c, h); }
      d.dispose(); world.dispose();
      return h;
    };
    expect(await go(true)).toBe(await go(false));
  }, 60_000);
});
