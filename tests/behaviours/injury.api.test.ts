/**
 * Unit tests of the injury host API (no physics): public kill / scheduled death / mortal wounds, knockout opt-out and
 * delay, per-instance zone / kind tables, the describe dry run, weapon profiles, and snapshots carrying all of it.
 * Director-level behaviour on the real world: tests/integration/behaviours/injury.api.real.test.ts.
 */
import { describe, expect, it } from 'vitest';
import {
  createWeaponProfile, InjuryModel, KIND_SPECS, resolveKindTable, resolveZoneTable, weaponArterial, weaponLethal, weaponMortal, weaponSeverity,
  ZONE_SPECS, type HitKind, type InjuryEvent, type ResolvedHit, type Zone,
} from '../../src/behaviours/library/injury/index.js';
import { buildRig, DT } from './fixtures.js';

const rig = buildRig();
function hit(part: string, impulse: number, kind: HitKind, extra: Partial<ResolvedHit> = {}): ResolvedHit {
  return { part, partIndex: rig.partIndex(part), local: [0, 0, 0.1], normal: [0, 0, 1], point: [0, 1, 0.1], direction: [0, 0, -1], impulse, kind, ...extra };
}
function drain(m: InjuryModel): InjuryEvent[] { const out: InjuryEvent[] = []; m.drain(out); return out; }
function steps(m: InjuryModel, n: number, ev: InjuryEvent[] = []): InjuryEvent[] { for (let i = 0; i < n; i++) { m.advance(DT); m.drain(ev); } return ev; }
const deaths = (ev: InjuryEvent[]): Extract<InjuryEvent, { type: 'dead' }>[] => ev.filter((e) => e.type === 'dead') as never;

describe('severity scale (the worked examples of INJURY.md)', () => {
  it('impulse / refImpulse: an 18 N·s bullet is 0.6, under the chest lethal threshold; damage overrides it', () => {
    expect(InjuryModel.severityOf({ impulse: 18, kind: 'bullet' })).toBeCloseTo(0.6, 12);
    expect(InjuryModel.severityOf({ impulse: 40, kind: 'blunt' })).toBeCloseTo(0.5, 12);
    expect(InjuryModel.severityOf({ impulse: 10, kind: 'blade' })).toBeCloseTo(0.5, 12);
    expect(InjuryModel.severityOf({ impulse: 60, kind: 'blast' })).toBeCloseTo(0.5, 12);
    expect(InjuryModel.severityOf({ impulse: 18, kind: 'bullet', damage: 0.95 })).toBe(0.95);
    const m = new InjuryModel();
    const chest = m.describe(hit('spine_upper', 18, 'bullet'), 'chest', 0);
    expect([chest.severity, chest.wouldKill, chest.lethalAt]).toEqual([0.6, false, 0.9]);
    const head = m.describe(hit('head', 18, 'bullet'), 'head', 0);
    expect([head.wouldKill, head.wouldKnockOut]).toEqual([false, true]); // 0.6 × bullet stun 0.6 = 0.36 ≥ 0.35
  });
});

describe('InjuryModel host kill and scheduled death', () => {
  it('kill(): one dead event, cause host; a second kill does nothing', () => {
    const m = new InjuryModel();
    m.applyHit(hit('thigh_l', 10, 'bullet', { arterial: false }), 'thigh', 1);
    drain(m);
    expect(m.kill({ woundId: 1 })).toBe(true);
    expect(m.kill()).toBe(false);
    const ev = drain(m);
    expect(deaths(ev).map((e) => [e.cause, e.woundId])).toEqual([['host', 1]]);
    expect(m.stageName).toBe('dead');
    expect(m.deathCause).toBe('host');
  });

  it('scheduleDeath: a mortal event now, dead on the step the delay runs out, the earlier of two kept', () => {
    const m = new InjuryModel();
    m.scheduleDeath(1.5, { woundId: 7 });
    m.scheduleDeath(3); // later: ignored
    expect(drain(m).map((e) => e.type)).toEqual(['mortal']);
    expect(m.deathIn).toBeCloseTo(1.5, 12);
    const ev = steps(m, 89);
    expect(deaths(ev)).toHaveLength(0);
    steps(m, 1, ev);
    expect(deaths(ev).map((e) => [e.cause, e.woundId, Math.round(e.time / DT)])).toEqual([['mortal', 7, 90]]);
    expect(m.deathIn).toBe(-1);
  });

  it('stabilise() and heal({ closeWounds }) cancel it; frozen pauses it; delay ≤ 0 kills now', () => {
    const a = new InjuryModel();
    a.scheduleDeath(0.5);
    expect(a.stabilise()).toBe(true);
    expect(a.stabilise()).toBe(false);
    const ev = steps(a, 60);
    expect(drain(a)).toEqual([]);
    expect(ev.map((e) => e.type)).toEqual(['mortal', 'stabilised']);
    const b = new InjuryModel();
    b.scheduleDeath(0.5);
    b.heal({ closeWounds: true });
    expect(deaths(steps(b, 60))).toHaveLength(0);
    const c = new InjuryModel();
    c.scheduleDeath(0.5);
    c.frozen = true;
    steps(c, 120);
    expect(c.dead).toBe(false);
    c.frozen = false;
    expect(deaths(steps(c, 31)).length).toBe(1);
    const d = new InjuryModel();
    d.scheduleDeath(0, { cause: 'host' });
    expect(deaths(drain(d)).map((e) => e.cause)).toEqual(['host']);
  });

  it('a mortal hit: no instant kill even past the lethal threshold, death after the delay (cause mortal)', () => {
    const m = new InjuryModel();
    m.applyHit(hit('head', 30, 'bullet', { mortal: 2 }), 'head', 0); // severity 1 ≥ head lethal 0.75
    const first = drain(m);
    expect(first.map((e) => e.type)).toContain('mortal');
    expect(deaths(first)).toHaveLength(0);
    const ev = steps(m, 120);
    expect(deaths(ev).map((e) => [e.cause, e.woundId, Math.round(e.time / DT)])).toEqual([['mortal', 1, 120]]);
    // lethal: true still kills at once
    const k = new InjuryModel();
    k.applyHit(hit('head', 30, 'bullet', { mortal: 2, lethal: true }), 'head', 0);
    expect(deaths(drain(k)).map((e) => e.cause)).toEqual(['instant']);
  });

  it('a seeded mortal range: in range, same seed same delay, seeds differ', () => {
    const delay = (seed: number): number => {
      const m = new InjuryModel({ seed });
      m.applyHit(hit('spine_upper', 18, 'bullet', { mortal: [3, 5] }), 'chest', 0);
      return (drain(m).find((e) => e.type === 'mortal') as Extract<InjuryEvent, { type: 'mortal' }>).delay;
    };
    const ds = [1, 2, 3, 4, 5, 6].map(delay);
    for (const d of ds) { expect(d).toBeGreaterThanOrEqual(3); expect(d).toBeLessThanOrEqual(5); }
    expect(delay(3)).toBe(ds[2]);
    expect(new Set(ds).size).toBeGreaterThan(3);
  });
});

describe('InjuryModel knockout opt-out and delay', () => {
  it('knockout: false: the stun is added (capped), no knockout, conscious', () => {
    const m = new InjuryModel();
    m.applyHit(hit('head', 60, 'blunt', { knockout: false }), 'head', 0);
    const ev = drain(m);
    expect(ev.map((e) => e.type)).toContain('stun');
    expect(ev.map((e) => e.type)).not.toContain('knockout');
    expect(ev.map((e) => e.type)).not.toContain('unconscious');
    expect(m.knockoutLeft).toBe(0);
    expect(m.stun).toBe(0.8);
    expect(m.consciousness).toBeGreaterThan(m.config.unconsciousAt);
  });
  it('knockoutDelay: conscious at the hit, the knockout lands after the delay with the same duration', () => {
    const now = new InjuryModel(), late = new InjuryModel();
    now.applyHit(hit('head', 60, 'blunt'), 'head', 0);
    late.applyHit(hit('head', 60, 'blunt', { knockoutDelay: 0.5 }), 'head', 0);
    const ko = (drain(now).find((e) => e.type === 'knockout') as Extract<InjuryEvent, { type: 'knockout' }>).duration;
    expect(drain(late).map((e) => e.type)).not.toContain('knockout');
    expect(late.stageName).not.toBe('unconscious');
    expect(late.knockoutIn).toBeCloseTo(0.5, 12);
    const ev = steps(late, 30);
    const k = ev.find((e) => e.type === 'knockout') as Extract<InjuryEvent, { type: 'knockout' }>;
    expect(Math.round(k.time / DT)).toBe(30);
    expect(k.duration).toBe(ko);
    expect(ev.some((e) => e.type === 'unconscious')).toBe(true);
  });
});

describe('per-instance zone and kind tables', () => {
  it('defaults: the frozen tables themselves; overrides deep-merge without touching them', () => {
    expect(new InjuryModel().zones).toBe(ZONE_SPECS);
    expect(new InjuryModel().kinds).toBe(KIND_SPECS);
    const t = resolveZoneTable({ chest: { lethal: 0.6 } });
    expect(t.chest).toEqual({ ...ZONE_SPECS.chest, lethal: 0.6 });
    expect(t.head).toBe(ZONE_SPECS.head);
    expect(Object.isFrozen(t) && Object.isFrozen(t.chest)).toBe(true);
    expect(ZONE_SPECS.chest.lethal).toBe(0.9);
    expect(resolveKindTable({ bullet: { refImpulse: 18 } }).bullet.refImpulse).toBe(18);
    expect(KIND_SPECS.bullet.refImpulse).toBe(30);
  });
  it('a model with a lower chest threshold kills where the default does not; severity follows its refImpulse', () => {
    const tuned = new InjuryModel({}, { zones: { chest: { lethal: 0.6 } } }), plain = new InjuryModel();
    tuned.applyHit(hit('spine_upper', 18, 'bullet'), 'chest', 0);
    plain.applyHit(hit('spine_upper', 18, 'bullet'), 'chest', 0);
    expect([tuned.dead, plain.dead]).toEqual([true, false]);
    const k = new InjuryModel({}, { kinds: { bullet: { refImpulse: 18 } } });
    expect(k.applyHit(hit('thigh_l', 18, 'bullet', { arterial: false }), 'thigh', 1).severity).toBe(1);
  });
  it('validates: unknown zone / field, structural fields, ranges', () => {
    expect(() => resolveZoneTable({ elbow: { bleed: 1 } } as never)).toThrow(/unknown zone/);
    expect(() => resolveZoneTable({ chest: { blood: 1 } } as never)).toThrow(/unknown zone field/);
    expect(() => resolveZoneTable({ chest: { limb: 'arm' } } as never)).toThrow(/structural/);
    expect(() => resolveZoneTable({ chest: { bleed: -1 } })).toThrow(/≥ 0/);
    expect(() => resolveZoneTable({ chest: { bleed: Infinity } })).toThrow();
    expect(() => resolveZoneTable({ chest: { pain: Number.NaN } })).toThrow();
    expect(resolveZoneTable({ chest: { lethal: Infinity } }).chest.lethal).toBe(Infinity);
    expect(() => resolveKindTable({ bullet: { refImpulse: 0 } })).toThrow(/> 0/);
    expect(() => resolveKindTable({ arrow: {} } as never)).toThrow(/unknown kind/);
    expect(() => resolveKindTable({ blunt: { penetrating: 1 } } as never)).toThrow(/boolean/);
  });
});

describe('describe (dry run)', () => {
  const cases: [string, number, HitKind, Zone, number, Partial<ResolvedHit>][] = [
    ['spine_upper', 18, 'bullet', 'chest', 0, {}],
    ['head', 30, 'bullet', 'head', 0, {}],
    ['head', 60, 'blunt', 'head', 0, {}],
    ['thigh_l', 20, 'bullet', 'thigh', 1, { local: [-0.06, 0.05, 0.02] }],
    ['thigh_l', 20, 'bullet', 'thigh', 1, { local: [-0.015, 0.05, 0.02] }], // edge band: seeded
    ['forearm_r', 12, 'blade', 'forearm', -1, { damage: 0.7 }],
    ['spine_upper', 25, 'bullet', 'chest', 0, { mortal: [2, 4] }],
  ];
  it('predicts exactly what applyHit then does, and changes nothing', () => {
    for (const seed of [1, 2, 3]) {
      const m = new InjuryModel({ seed });
      m.applyHit(hit('hand_l', 1, 'bullet'), 'hand', 1);
      drain(m);
      for (const [part, imp, kind, zone, side, extra] of cases) {
        const h = hit(part, imp, kind, extra);
        const before = JSON.stringify(m.snapshot());
        const d = m.describe(h, zone, side);
        expect(JSON.stringify(m.snapshot())).toBe(before);
        expect(m.pending).toHaveLength(0);
        const twin = InjuryModel.restore(JSON.parse(before));
        const w = twin.applyHit(h, zone, side);
        const ev = drain(twin);
        expect([d.severity, d.bleedRate, d.arterial, d.damageType, d.bleedClass]).toEqual([w.severity, w.bleedRate0, w.arterial, w.damageType, w.bleedClass]);
        expect(d.wouldKill).toBe(ev.some((e) => e.type === 'dead'));
        expect(d.wouldKnockOut).toBe(ev.some((e) => e.type === 'knockout'));
        const mo = ev.find((e) => e.type === 'mortal') as Extract<InjuryEvent, { type: 'mortal' }> | undefined;
        expect(d.mortalDelay).toBe(mo ? mo.delay : -1);
      }
    }
  });
});

describe('snapshot carries the new state', () => {
  it('scheduled death, delayed knockout and table overrides (Infinity) survive JSON and continue identically', () => {
    const a = new InjuryModel({ timeScale: 5, seed: 4 }, { zones: { neck: { knockout: 0.3, lethal: Infinity } }, kinds: { blunt: { stun: 1.6 } } });
    a.applyHit(hit('neck', 60, 'blunt', { knockoutDelay: 1 }), 'neck', 0);
    a.applyHit(hit('spine_upper', 20, 'bullet', { mortal: 4 }), 'chest', 0);
    steps(a, 30);
    const s = JSON.parse(JSON.stringify(a.snapshot()));
    expect(s.tables.zones.neck.lethal).toBeNull();
    const b = InjuryModel.restore(s);
    expect(b.zones.neck.lethal).toBe(Infinity);
    expect(b.kinds.blunt.stun).toBe(1.6);
    expect([b.deathIn, b.knockoutIn]).toEqual([a.deathIn, a.knockoutIn]);
    const ea = steps(a, 300), eb = steps(b, 300);
    expect(eb).toEqual(ea);
    expect(ea.map((e) => e.type)).toEqual(expect.arrayContaining(['knockout', 'dead']));
    expect(b.bloodLost).toBe(a.bloodLost);
  });
  it('an older snapshot (no new fields) still restores', () => {
    const a = new InjuryModel();
    a.applyHit(hit('thigh_l', 12, 'bullet', { arterial: false }), 'thigh', 1);
    drain(a);
    const s = JSON.parse(JSON.stringify(a.snapshot()));
    for (const k of ['deathLeft', 'deathWound', 'deathNext', 'koLeft', 'koDuration', 'koWound', 'tables']) delete s[k];
    const b = InjuryModel.restore(s);
    expect(b.deathIn).toBe(-1);
    expect(steps(b, 60)).toEqual(steps(a, 60));
  });
});

describe('weapon profiles', () => {
  it('validated and frozen', () => {
    const p = createWeaponProfile({ kind: 'bullet', severity: { head: 0.55, chest: 0.85 }, mortalZones: { chest: [3, 5] }, lethalZones: ['neck'] });
    expect(Object.isFrozen(p) && Object.isFrozen(p.severity)).toBe(true);
    expect(() => createWeaponProfile({ kind: 'laser' as never })).toThrow(/kind/);
    expect(() => createWeaponProfile({ kind: 'bullet', severity: 1.2 })).toThrow(/0..1/);
    expect(() => createWeaponProfile({ kind: 'bullet', lethalZones: ['elbow' as Zone] })).toThrow(/zone/);
    expect(() => createWeaponProfile({ kind: 'bullet', mortalZones: { chest: [5, 3] } })).toThrow(/mortal/);
    expect(() => createWeaponProfile({ kind: 'bullet', refImpulse: 0 })).toThrow(/refImpulse/);
  });
  it('resolves severity, lethality, mortality and arteries per zone', () => {
    const ctx = (zone: Zone, impulse = 18) => ({ zone, side: 0, part: 'x', impulse, kind: 'bullet' as const, local: [0, 0, 0] as const });
    const p = createWeaponProfile({ kind: 'bullet', refImpulse: 20, severity: { head: 0.55 }, lethalZones: { neck: true, chest: 0.8, head: false }, mortalZones: ['chest'], arterial: { abdomen: true } });
    expect(weaponSeverity(p, ctx('head'))).toBe(0.55);
    expect(weaponSeverity(p, ctx('thigh', 10))).toBe(0.5); // refImpulse 20
    expect(weaponSeverity(createWeaponProfile({ kind: 'bullet' }), ctx('thigh'))).toBeUndefined(); // the kind's scale
    expect(weaponSeverity(createWeaponProfile({ kind: 'bullet', severity: (c) => (c.zone === 'head' ? 1 : 0.4) }), ctx('head'))).toBe(1);
    expect([weaponLethal(p, 'neck', 0.1), weaponLethal(p, 'chest', 0.85), weaponLethal(p, 'chest', 0.7), weaponLethal(p, 'head', 1), weaponLethal(p, 'thigh', 1)]).toEqual([true, true, false, false, undefined]);
    expect([weaponMortal(p, 'chest'), weaponMortal(p, 'head')]).toEqual([true, undefined]);
    expect([weaponArterial(p, 'abdomen'), weaponArterial(p, 'thigh')]).toEqual([true, undefined]);
  });
});
