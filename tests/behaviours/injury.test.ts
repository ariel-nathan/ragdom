/**
 * Unit tests of the injury module (Phase 4): the pure InjuryModel (events, stages on the analytic
 * timeline, knockout / instant kill / flesh wound, pressure / bandage / heal, freeze, snapshot), and
 * the two layers on the (kinematic) neutral sensor frame: neutral when unhurt, active when hurt,
 * deterministic, allocation-free. Physics behaviour is measured by `npm run phase4:report`.
 */
import { Session } from 'node:inspector/promises';
import { describe, expect, it, vi } from 'vitest';
import { createBehaviourStack, createRng, PRIORITY, type ControlFrame } from '../../src/behaviours/index.js';
import {
  createHitReactionDef, createInjuryConditionDef, InjuryBodyState, InjuryModel, JOINT_SLOTS, zoneOf,
  type HitKind, type InjuryEvent, type ResolvedHit, type Zone,
} from '../../src/behaviours/library/injury/index.js';
import { buildRig, DT, neutralSensors, noWorld } from './fixtures.js';

const rig = buildRig();

function hit(part: string, impulse: number, kind: HitKind, extra: Partial<ResolvedHit> = {}): ResolvedHit {
  return {
    part, partIndex: rig.partIndex(part), local: [0, 0, 0.1], normal: [0, 0, 1], point: [0, 1, 0.1], direction: [0, 0, -1],
    impulse, kind, ...extra,
  };
}
function drainTypes(m: InjuryModel): string[] {
  const out: InjuryEvent[] = [];
  m.drain(out);
  return out.map((e) => e.type);
}
function runFor(m: InjuryModel, seconds: number, events: InjuryEvent[] = []): InjuryEvent[] {
  const n = Math.round(seconds / DT);
  for (let i = 0; i < n; i++) { m.advance(DT); m.drain(events); }
  return events;
}

describe('zones', () => {
  it('maps part + local point to anatomical zones', () => {
    expect(zoneOf('spine_upper', [0, 0, 0.1])).toEqual({ zone: 'chest', side: 0 });
    expect(zoneOf('spine_upper', [0, 0, -0.1]).zone).toBe('upperBack');
    expect(zoneOf('spine_lower', [0, 0, 0.1]).zone).toBe('abdomen');
    expect(zoneOf('thigh_l', [0, 0, 0])).toEqual({ zone: 'thigh', side: 1 });
    expect(zoneOf('head', [0, 0, 0]).zone).toBe('head');
  });
});

describe('InjuryModel', () => {
  it('a thigh bullet: events in order, once each, with payloads', () => {
    const m = new InjuryModel();
    const w = m.applyHit(hit('thigh_l', 12, 'bullet', { damage: 0.8 }), 'thigh' as Zone, 1);
    expect(w.severity).toBeCloseTo(0.8);
    expect(w.bleedRate0).toBeGreaterThan(0);
    const out: InjuryEvent[] = [];
    m.drain(out);
    expect(out.map((e) => e.type)).toEqual(['hit', 'wound', 'limbImpaired', 'jointImpaired', 'jointImpaired', 'bleedStart', 'stageChanged']);
    const sc = out[6] as Extract<InjuryEvent, { type: 'stageChanged' }>;
    expect([sc.from, sc.to]).toEqual(['healthy', 'wounded']);
    expect(m.limb[2]).toBeCloseTo(0.2); // left leg: capability 1 - impair·severity
    // per joint (muscle): the knee (the thigh's muscles move it) loses it all, the hip 0.4 of it, the ankle nothing
    expect(w.damageType).toBe('muscle');
    expect(out.filter((e) => e.type === 'jointImpaired').map((e) => (e as { joint: string }).joint)).toEqual(['hipL', 'kneeL']);
    expect(m.joint[7]).toBeCloseTo(0.2); expect(m.joint[6]).toBeCloseTo(0.68); expect(m.joint[8]).toBe(1);
    expect(drainTypes(m)).toEqual([]); // drained
  });

  it('bleed-out: stages in order on the analytic timeline, one dead event, then nothing', () => {
    const cfg = { timeScale: 10, pressureFactor: 0 };
    const m = new InjuryModel(cfg);
    const w = m.applyHit(hit('thigh_l', 12, 'bullet', { damage: 0.8 }), 'thigh' as Zone, 1);
    m.drain([]);
    const rate = w.bleedRate0; // thigh: no clotting → constant rate
    const ev = runFor(m, 40);
    const stages = ev.filter((e) => e.type === 'stageChanged') as Extract<InjuryEvent, { type: 'stageChanged' }>[];
    expect(stages.map((e) => e.to)).toEqual(['weakening', 'sinking', 'downed', 'unconscious', 'dead']);
    const V = m.config.bloodVolume;
    const expect_ = [m.config.weakLoss, m.config.sinkLoss, m.config.downedLoss];
    for (let i = 0; i < 3; i++) expect(Math.abs(stages[i]!.time - expect_[i]! * V / rate)).toBeLessThan(2 * DT);
    expect(ev.filter((e) => e.type === 'dead')).toHaveLength(1);
    expect(ev.filter((e) => e.type === 'unconscious')).toHaveLength(1);
    expect(m.dead).toBe(true);
    expect(m.consciousness).toBe(0);
    expect(runFor(m, 2)).toEqual([]);
  });

  it('a blunt head hit knocks out, and the character comes round', () => {
    const m = new InjuryModel();
    m.applyHit(hit('head', 60, 'blunt'), 'head' as Zone, 0);
    const first = drainTypes(m);
    expect(first).toContain('knockout');
    expect(first).not.toContain('dead');
    expect(m.consciousness).toBeLessThan(0.1);
    const ev = runFor(m, 30);
    expect(ev.map((e) => e.type)).toContain('conscious');
    expect(m.consciousness).toBeGreaterThan(0.5);
  });

  it('a penetrating head hit at lethal severity kills at once; lethal: false forbids it', () => {
    const m = new InjuryModel();
    m.applyHit(hit('head', 30, 'bullet'), 'head' as Zone, 0);
    const types = drainTypes(m);
    expect(types.filter((t) => t === 'dead')).toHaveLength(1);
    expect(m.stageName).toBe('dead');
    const m2 = new InjuryModel();
    m2.applyHit(hit('head', 30, 'bullet', { lethal: false }), 'head' as Zone, 0);
    expect(drainTypes(m2)).not.toContain('dead');
  });

  it('bleed class from the rate: thresholds, and it drops when pressed', () => {
    const m = new InjuryModel({ timeScale: 2 });
    // ml/s at timeScale 1: < 1.5 trickle, < 6 steady, < 15 heavy, else arterial (the rate passed includes timeScale)
    expect([0, 0.001 * 2 * 1.4, 0.001 * 2 * 1.5, 0.001 * 2 * 5.9, 0.001 * 2 * 6, 0.001 * 2 * 14.9, 0.001 * 2 * 15].map((r) => m.classOf(r)))
      .toEqual(['none', 'trickle', 'steady', 'steady', 'heavy', 'heavy', 'arterial']);
    const w = m.applyHit(hit('thigh_l', 30, 'bullet', { damage: 1, local: [0.07, 0.05, 0] }), 'thigh', 1); // outer thigh: 12 ml/s
    expect(w.arterial).toBeNull();
    expect(w.bleedClass).toBe('heavy');
    m.setPressure(w.id, true);
    const ev = runFor(m, 0.1);
    expect(w.bleedClass).toBe('steady'); // 12 × 0.4 = 4.8 ml/s
    expect(ev.some((e) => e.type === 'bleedClass' && e.woundId === w.id && e.from === 'heavy' && e.to === 'steady')).toBe(true);
  });

  it('arteries by hit point: inner thigh opens the femoral, outer does not; never clots; a host can force or forbid it', () => {
    const m = new InjuryModel();
    const inner = m.applyHit(hit('thigh_l', 20, 'bullet', { local: [-0.06, 0.05, 0.02] }), 'thigh', 1);
    const outer = m.applyHit(hit('thigh_l', 20, 'bullet', { local: [0.07, 0.05, 0] }), 'thigh', 1);
    const back = m.applyHit(hit('neck', 20, 'bullet', { local: [0, 0, -0.045] }), 'neck', 0);
    const side = m.applyHit(hit('neck', 20, 'bullet', { local: [0.035, 0, 0.01] }), 'neck', 1);
    const blunt = m.applyHit(hit('thigh_l', 70, 'blunt', { local: [-0.06, 0.05, 0.02] }), 'thigh', 1);
    expect([inner.arterial, outer.arterial, back.arterial, side.arterial, blunt.arterial]).toEqual(['femoral', null, null, 'carotid', null]);
    expect(inner.bleedClass).toBe('arterial');
    const forced = m.applyHit(hit('thigh_l', 20, 'bullet', { local: [0.07, 0.05, 0], arterial: true }), 'thigh', 1);
    const forbidden = m.applyHit(hit('thigh_l', 20, 'bullet', { local: [-0.06, 0.05, 0.02], arterial: false }), 'thigh', 1);
    expect([forced.arterial, forbidden.arterial]).toEqual(['femoral', null]);
    const m2 = new InjuryModel();
    const fem = m2.applyHit(hit('thigh_l', 20, 'bullet', { local: [-0.06, 0.05, 0.02] }), 'thigh', 1);
    runFor(m2, 30);
    expect(fem.bleeding).toBe(true);
    expect(fem.bleedRate).toBeCloseTo(fem.bleedRate0, 12); // non-clotting
  });

  it('a hit in the edge band of a vessel region is a seeded draw: same seed same answer, the chance is about arterialEdgeChance', () => {
    const decide = (seed: number, i: number): boolean => {
      const m = new InjuryModel({ seed });
      for (let k = 0; k < i; k++) m.applyHit(hit('hand_l', 1, 'bullet'), 'hand', 1); // advance the wound id
      return m.applyHit(hit('thigh_l', 20, 'bullet', { local: [-0.015, 0.05, 0.02] }), 'thigh', 1).arterial !== null; // in the 1 cm band
    };
    let yes = 0;
    for (let i = 0; i < 200; i++) { const a = decide(7, i % 20) && true; expect(decide(7, i % 20)).toBe(a); if (decide(i, 0)) yes++; }
    expect(yes / 200).toBeGreaterThan(0.2);
    expect(yes / 200).toBeLessThan(0.5);
  });

  it('setTimeScale changes existing wounds live; writing config.timeScale only affects later wounds', () => {
    const a = new InjuryModel({ timeScale: 1 }), b = new InjuryModel({ timeScale: 1 });
    for (const m of [a, b]) m.applyHit(hit('thigh_l', 12, 'bullet', { damage: 0.5 }), 'thigh', 1);
    b.setTimeScale(10);
    expect(b.wounds[0]!.bleedRate0 / a.wounds[0]!.bleedRate0).toBeCloseTo(10, 9);
    for (let i = 0; i < 60; i++) { a.advance(DT); b.advance(DT); }
    expect(b.bloodLost / a.bloodLost).toBeCloseTo(10, 6);
    expect(b.config.timeScale).toBe(10);
  });

  it('a hand flesh wound clots and never gets past wounded', () => {
    const m = new InjuryModel({ timeScale: 10 });
    m.applyHit(hit('hand_l', 8, 'bullet'), 'hand' as Zone, 1);
    m.drain([]);
    const ev = runFor(m, 30);
    expect(ev.filter((e) => e.type === 'stageChanged')).toEqual([]);
    expect(m.stageName).toBe('wounded');
  });

  it('pressure and bandage slow the bleed; heal reverses the stage; freeze stops time', () => {
    const m = new InjuryModel({ timeScale: 10 });
    const w = m.applyHit(hit('thigh_l', 12, 'bullet', { damage: 0.8 }), 'thigh' as Zone, 1);
    m.advance(DT);
    const r0 = w.bleedRate;
    m.setPressure(w.id, true);
    m.advance(DT);
    expect(w.bleedRate).toBeCloseTo(r0 * (1 - m.config.pressureFactor), 6);
    m.bandage(w.id);
    m.advance(DT);
    expect(w.bleedRate).toBeLessThan(r0 * 0.1);
    runFor(new InjuryModel(), 0); // no-op
    m.setPressure(w.id, false);
    const lostBefore = m.bloodLost;
    m.frozen = true;
    runFor(m, 5);
    expect(m.bloodLost).toBe(lostBefore);
    m.frozen = false;
    // drive into weakening, then heal back
    m.bloodLost = m.config.bloodVolume * (m.config.weakLoss + 0.02);
    m.advance(DT);
    expect(m.stageName).toBe('weakening');
    m.heal({ blood: 1, closeWounds: true });
    const ev: InjuryEvent[] = [];
    m.advance(DT); m.drain(ev);
    expect(m.bloodLost).toBe(0);
    expect(m.stage).toBeLessThanOrEqual(1);
    expect(ev.some((e) => e.type === 'stageChanged')).toBe(true);
  });

  it('snapshot / restore continues identically', () => {
    const a = new InjuryModel({ timeScale: 5 });
    a.applyHit(hit('spine_upper', 25, 'bullet'), 'chest' as Zone, 0);
    a.applyHit(hit('thigh_r', 10, 'blade'), 'thigh' as Zone, -1);
    runFor(a, 3);
    const s = JSON.parse(JSON.stringify(a.snapshot()));
    const b = InjuryModel.restore(s);
    const ea = runFor(a, 10), eb = runFor(b, 10);
    expect(eb).toEqual(ea);
    expect(b.bloodLost).toBe(a.bloodLost);
    expect(b.stage).toBe(a.stage);
  });

  it('rejects unknown config keys', () => {
    expect(() => new InjuryModel({ bogus: 1 } as never)).toThrow(/unknown config key/);
  });
});

describe('injury layers', () => {
  const sensors = neutralSensors(rig);
  const frameHash = (f: ControlFrame): number => {
    let h = 2166136261;
    for (const arr of [f.pose, f.poseWeight, f.tone, f.toneWeight, f.toneScale, f.torqueScale]) {
      const a = arr as unknown as Float32Array | Float64Array;
      const u = new Uint8Array(a.buffer, a.byteOffset, a.byteLength);
      for (let i = 0; i < u.length; i++) h = Math.imul(h ^ u[i]!, 0x01000193) >>> 0;
    }
    return h;
  };
  const build = (state: InjuryBodyState | null, seed = 3) => {
    const s = createBehaviourStack(rig, createRng(seed));
    if (state) {
      s.start(createInjuryConditionDef(state), {}, { priority: PRIORITY.condition, fadeIn: 0 });
      s.start(createHitReactionDef(state), {}, { priority: PRIORITY.reactionHigh, fadeIn: 0 });
    }
    return s;
  };
  const run = (s: ReturnType<typeof build>, n: number): ControlFrame => {
    let f!: ControlFrame;
    for (let k = 0; k < n; k++) f = s.update(sensors, noWorld, k * DT, DT);
    return f;
  };

  it('unhurt: the stack frame is bit-identical with and without the injury layers', () => {
    const a = run(build(null), 120), ha = frameHash(a);
    const b = run(build(new InjuryBodyState()), 120);
    expect(frameHash(b)).toBe(ha);
  });

  it('a chest hit moves the trunk, then the reaction fades back to the unhurt frame', () => {
    const ref = frameHash(run(build(null), 240));
    const st = new InjuryBodyState();
    const s = build(st);
    run(s, 30);
    st.trigger(1, 'chest', 1, [0, 0, -1], [0, 0.6, 0]);
    let moved = false;
    for (let k = 0; k < 20; k++) {
      const f = s.update(sensors, noWorld, (30 + k) * DT, DT);
      if (k === 19) moved = frameHash(f) !== ref;
    }
    expect(moved).toBe(true);
    const f = run(s, 240);
    expect(frameHash(f)).toBe(frameHash(run(build(null), 240)));
  });

  it('an impaired leg lowers that leg\'s torque scale only; strength scales all', () => {
    const st = new InjuryBodyState();
    st.limb[2] = 0.2;
    const f = run(build(st), 10);
    const kl = rig.jointIndex('knee_l'), kr = rig.jointIndex('knee_r');
    const ts = f.torqueScale as unknown as Float64Array;
    // torqueScale per joint (first DOF slot)
    const at = (j: number): number => ts[j]!;
    expect(at(kl)).toBeLessThan(0.7);
    expect(at(kr)).toBeCloseTo(1, 6);
  });

  it('same inputs → identical frames (determinism)', () => {
    const go = (): number => {
      const st = new InjuryBodyState();
      st.limb[0] = 0.4;
      const s = build(st, 9);
      run(s, 20);
      st.trigger(0.8, 'abdomen', 0, [0, 0, -1], [0.1, 0.2, 0]);
      return frameHash(run(s, 60));
    };
    expect(go()).toBe(go());
  });

  it('update() of both layers + the model\'s advance() allocate < 16 B per step in steady state (hurt, reacting)', async () => {
    interface PNode { callFrame: { url: string; functionName: string; lineNumber: number }; selfSize: number; children: PNode[] }
    type Lib = typeof import('../../src/behaviours/index.js');
    type Inj = typeof import('../../src/behaviours/library/injury/index.js');
    vi.resetModules();
    const B = (await import('../../src/behaviours/index.js')) as Lib;
    const I = (await import('../../src/behaviours/library/injury/index.js')) as Inj;
    const make = (): { s: ReturnType<Lib['createBehaviourStack']>; st: InstanceType<Inj['InjuryBodyState']> } => {
      const st = new I.InjuryBodyState();
      st.limb[0] = 0.5; st.limb[3] = 0.6; st.S[1] = 0.9; st.S[0] = 0.8;
      st.S[7] = 0.1; st.S[8] = -0.05; st.S[10] = 0.7; // sustained guard: hunch, lean, right arm held in
      const s = B.createBehaviourStack(rig, B.createRng(5));
      s.start(I.createInjuryConditionDef(st), {}, { priority: B.PRIORITY.condition, fadeIn: 0 });
      s.start(I.createHitReactionDef(st), {}, { priority: B.PRIORITY.reactionHigh, fadeIn: 0 });
      return { s, st };
    };
    const T = 12.5;
    const dir = new Float64Array([0, 0, -1]), mom = new Float64Array([0, 0.5, 0.1]);
    const step = (x: ReturnType<typeof make>, k: number): void => {
      for (let i = 0; i < k; i++) {
        if (i % 30 === 0) x.st.trigger(0.7, 'chest', 1, dir, mom); // keep the reaction slots busy
        x.s.update(sensors, noWorld, T, DT);
      }
    };
    // Under parallel load (the full suite) a single window once read > 16 B: V8 tier-up / deopt allocations land in
    // the sampled frames. As in tests/behaviours/balance2/alloc.test.ts: warm up well past tier-up, then take the
    // median of several measurement windows. The bound stays 16 B.
    const pre = make(); step(pre, 3000);
    const x = make(); step(x, 60000);
    // the model too: advance + drain with no events pending
    const m = new I.InjuryModel({ timeScale: 0.01 }); // slow: stays 'wounded' (no events) through warm-up and measurement
    m.applyHit(hit('thigh_l', 12, 'bullet', { damage: 0.3 }), 'thigh', 1);
    const sink: InjuryEvent[] = [];
    m.drain(sink);
    for (let i = 0; i < 300000; i++) { m.advance(DT); sink.length = 0; m.drain(sink); }
    const N = 20000, WINDOWS = 5;
    const ses = new Session();
    ses.connect();
    const wins: { per: number; sites: [string, number][] }[] = [];
    for (let w = 0; w < WINDOWS; w++) {
      await ses.post('HeapProfiler.startSampling', { samplingInterval: 16, includeObjectsCollectedByMajorGC: true, includeObjectsCollectedByMinorGC: true });
      step(x, N);
      for (let i = 0; i < N; i++) { m.advance(DT); sink.length = 0; m.drain(sink); }
      const { profile } = (await ses.post('HeapProfiler.stopSampling')) as unknown as { profile: { head: PNode } };
      let bytes = 0;
      const sites: [string, number][] = [];
      const walk = (n: PNode, inside: boolean): void => {
        const ins = inside || n.callFrame.url.includes('/src/behaviours/');
        if (ins && n.selfSize > 0) { bytes += n.selfSize; sites.push([`${n.callFrame.functionName}@${n.callFrame.url.split('/').pop()}:${n.callFrame.lineNumber + 1}`, n.selfSize]); }
        for (const c of n.children) walk(c, ins);
      };
      walk(profile.head, false);
      sites.sort((p, q) => q[1] - p[1]);
      wins.push({ per: bytes / N, sites });
    }
    ses.disconnect();
    wins.sort((p, q) => p.per - q.per);
    const med = wins[WINDOWS >> 1]!;
    const per = med.per, sites = med.sites;
    process.stderr.write(`\ninjury layers + model: median ${per.toFixed(1)} B/update (windows ${wins.map((w) => w.per.toFixed(1)).join(' ')}); top: ${sites.slice(0, 5).map(([k, v]) => `${k} ${(v / N).toFixed(1)}`).join(', ')}\n`);
    expect(per, sites.slice(0, 4).map(([k, v]) => `${k} ${v}`).join(', ')).toBeLessThan(16);
  }, 120_000);
});

describe('InjuryModel per-joint capability', () => {
  const jointOf = (m: InjuryModel, name: string): number => m.joint[JOINT_SLOTS.indexOf(name as never)]!;
  it('a forearm slash: the wrist goes, shoulder and elbow keep working', () => {
    const m = new InjuryModel();
    const w = m.applyHit(hit('forearm_r', 12, 'blade', { damage: 0.6, damageType: 'nerve' }), 'forearm' as Zone, -1);
    expect(w.damageType).toBe('nerve');
    expect(jointOf(m, 'wristR')).toBe(0);
    expect(m.jointLoose[JOINT_SLOTS.indexOf('wristR')]).toBe(1);
    expect(jointOf(m, 'elbowR')).toBe(1); expect(jointOf(m, 'shoulderR')).toBe(1);
    for (const n of ['shoulderL', 'elbowL', 'wristL', 'hipL', 'kneeL', 'ankleL', 'hipR', 'kneeR', 'ankleR']) expect(jointOf(m, n)).toBe(1);
  });
  it('a broken shin: knee and ankle loose, no load on that leg (standing summary 0)', () => {
    const m = new InjuryModel();
    m.applyHit(hit('shin_l', 12, 'bullet', { damage: 0.5, damageType: 'bone' }), 'shin' as Zone, 1);
    expect(jointOf(m, 'kneeL')).toBe(0); expect(jointOf(m, 'ankleL')).toBe(0); expect(jointOf(m, 'hipL')).toBe(1);
    expect(m.limb[2]).toBe(0);
    const ev: InjuryEvent[] = []; m.drain(ev);
    const ji = ev.filter((e) => e.type === 'jointImpaired') as Extract<InjuryEvent, { type: 'jointImpaired' }>[];
    expect(ji.map((e) => [e.joint, e.damageType, e.loose])).toEqual([['kneeL', 'bone', 1], ['ankleL', 'bone', 1]]);
  });
  it('a bullet into the knee joint: the knee cannot drive (bone, by default), the hip keeps most of it', () => {
    const m = new InjuryModel();
    const w = m.applyHit(hit('shin_l', 12, 'bullet'), 'knee' as Zone, 1);
    expect(w.damageType).toBe('bone');
    expect(jointOf(m, 'kneeL')).toBe(0);
    expect(jointOf(m, 'hipL')).toBe(1);
    expect(m.limb[2]).toBeCloseTo(1 - 1.6 * 0.4); // the standing summary keeps the original rule (the knee is not a long bone)
  });
  it('the damage type is seeded: same seed and hit, same type; a blunt bruise is pain', () => {
    const types = (seed: number): string[] => {
      const m = new InjuryModel({ seed });
      return [0, 1, 2, 3, 4, 5].map((i) => m.applyHit(hit('thigh_l', 30, 'bullet', { damage: 1, local: [0.01 * i, 0, 0.07] }), 'thigh' as Zone, 1).damageType);
    };
    expect(types(3)).toEqual(types(3));
    expect(new Set([...types(1), ...types(2), ...types(3)])).toEqual(new Set(['muscle', 'bone']));
    const b = new InjuryModel();
    expect(b.applyHit(hit('thigh_l', 30, 'blunt', { damage: 0.4 }), 'thigh' as Zone, 1).damageType).toBe('pain');
  });
});
