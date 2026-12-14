/**
 * Unit tests of the upper-body library behaviours on the (kinematic) neutral
 * sensor frame: params, events, side-safety (left/right mirror), live params,
 * determinism and allocation-free updates. Physics behaviour is measured in
 * tests/integration/behaviours/upperBody.real.test.ts.
 */
import { Session } from 'node:inspector/promises';
import { describe, expect, it, vi } from 'vitest';
import {
  armReach, armsCounterbalance, breathe, createBehaviourStack, createRng, describeBehaviour, flinch, getJointAngles, headLook,
  LIBRARY, PRIORITY, type ControlFrame,
} from '../../src/behaviours/index.js';
import type { SensorFrame } from '../../src/sensors/types.js';
import { buildRig, DEG, DT, neutralSensors, noWorld } from './fixtures.js';

const rig = buildRig();
interface Angles { flexion: number; abduction: number; rotation: number; lateralBend: number; elevation: number }
const ang = (f: ControlFrame, n: string): Angles => getJointAngles(rig, f.pose, n) as unknown as Angles;
// note: the stack's FINAL frame has poseWeight 1 everywhere (it is a complete pose), so tests check angles

function run(stack: ReturnType<typeof createBehaviourStack>, sensors: SensorFrame, steps: number, t0 = 0): { frame: ControlFrame; events: string[] } {
  let frame!: ControlFrame;
  const events: string[] = [];
  for (let k = 0; k < steps; k++) {
    frame = stack.update(sensors, noWorld, t0 + k * DT, DT);
    for (const e of stack.events) events.push(e.type);
  }
  return { frame, events };
}

describe('library registry', () => {
  it('LIBRARY lists every library behaviour once, each with an accurate description', () => {
    const ids = LIBRARY.map((d) => d.id);
    for (const id of ['bodyBalance', 'holdPose', 'relax', 'limp', 'breathe', 'armsCounterbalance', 'headLook', 'armReach', 'flinch']) expect(ids).toContain(id);
    expect(new Set(ids).size).toBe(ids.length);
    for (const d of LIBRARY) {
      const desc = describeBehaviour(d);
      expect(desc.id).toBe(d.id);
      for (const p of desc.params) expect(p.doc.length).toBeGreaterThan(3);
    }
  });
});

describe('headLook', () => {
  it('turns toward the target side over thoracic/neck/head (mirror-symmetric), pitch up = extension', () => {
    const res: Angles[][] = [];
    for (const x of [3, -3]) {
      const s = createBehaviourStack(rig, createRng(1));
      s.start(headLook, { mode: 'point', x, y: 2.6, z: 4, drift: 0 });
      const { frame, events } = run(s, neutralSensors(rig), 120);
      res.push([ang(frame, 'neck'), ang(frame, 'head'), ang(frame, 'thoracic')]);
      expect(events).toContain('onTarget');
    }
    const [L, R] = res as [Angles[], Angles[]];
    expect(L[0]!.rotation).toBeGreaterThan(5 * DEG); // toward +X = the character's left
    expect(L[1]!.rotation).toBeGreaterThan(5 * DEG);
    expect(L[0]!.flexion + L[1]!.flexion).toBeLessThan(-5 * DEG); // looking up
    for (let i = 0; i < 2; i++) {
      expect(R[i]!.rotation).toBeCloseTo(-L[i]!.rotation, 4);
      expect(R[i]!.flexion).toBeCloseTo(L[i]!.flexion, 4);
    }
  });

  it('follows setParams live; auto mode looks along the fall direction when the capture point is outside', () => {
    const s = createBehaviourStack(rig, createRng(2));
    const h = s.start(headLook, { mode: 'direction', x: 1, y: 0, z: 1, drift: 0 });
    let r = run(s, neutralSensors(rig), 90);
    expect(ang(r.frame, 'neck').rotation).toBeGreaterThan(0);
    h.setParams!({ x: -1 });
    r = run(s, neutralSensors(rig), 90, 90 * DT);
    expect(ang(r.frame, 'neck').rotation).toBeLessThan(0);
    const s2 = createBehaviourStack(rig, createRng(2));
    s2.start(headLook, { mode: 'auto', drift: 0 });
    const sens = neutralSensors(rig);
    (sens as { stabilityMargin: number }).stabilityMargin = -0.1;
    sens.fallDirection.set([-1, 0, 0]); // falling to the right
    const r2 = run(s2, sens, 90);
    expect(ang(r2.frame, 'neck').rotation).toBeLessThan(-5 * DEG);
    expect(ang(r2.frame, 'neck').flexion).toBeGreaterThan(5 * DEG); // and down
  });
});

describe('flinch', () => {
  const peakOf = (x: number) => {
    const s = createBehaviourStack(rig, createRng(3));
    const h = s.start(flinch, { x, y: 0.2, z: 0.3, intensity: 1 }, { fadeIn: 0, priority: PRIORITY.reaction });
    // speed-capped minimum-jerk moves: the shield arm arrives ~0.4–0.5 s after the threat
    const r = run(s, neutralSensors(rig), Math.round(0.6 / DT));
    return { s, h, r };
  };
  it('turns the head away, shrugs, and shields with the threat-side arm (mirror-symmetric)', () => {
    const L = peakOf(1), R = peakOf(-1);
    expect(L.r.events).toEqual(expect.arrayContaining(['flinch', 'peak']));
    const hl = ang(L.r.frame, 'head'), hr = ang(R.r.frame, 'head');
    expect(hl.rotation).toBeLessThan(-10 * DEG); // threat on the left → look right
    expect(hl.flexion).toBeGreaterThan(5 * DEG); // duck
    expect(hr.rotation).toBeCloseTo(-hl.rotation, 4);
    expect(ang(L.r.frame, 'clavicle_l').elevation).toBeGreaterThan(10 * DEG);
    // left arm shields: shoulder raised and elbow bent; right arm only pulls in
    expect(ang(L.r.frame, 'shoulder_l').flexion).toBeGreaterThan(40 * DEG);
    expect(ang(L.r.frame, 'elbow_l').flexion).toBeGreaterThan(60 * DEG);
    expect(ang(R.r.frame, 'shoulder_r').flexion).toBeCloseTo(ang(L.r.frame, 'shoulder_l').flexion, 3);
    expect(ang(L.r.frame, 'shoulder_r').flexion).toBeLessThan(0.6 * ang(L.r.frame, 'shoulder_l').flexion);
  });
  it('succeeds after latency + onset + hold + release', () => {
    const s = createBehaviourStack(rig, createRng(4));
    const h = s.start(flinch, { x: 0, y: 0.5, z: 1, hold: 0.2, release: 0.3, onset: 0.1, latency: 0.03 }, { fadeIn: 0 });
    run(s, neutralSensors(rig), Math.round(0.6 / DT));
    expect(h.status).toBe('running');
    const r = run(s, neutralSensors(rig), Math.round(0.6 / DT), 0.6);
    expect(r.events).toContain('finished');
  });
});

describe('armsCounterbalance', () => {
  it('stays out of the way when stable; windmills when the capture point leaves the support', () => {
    const s = createBehaviourStack(rig, createRng(5));
    s.start(armsCounterbalance, {}, { priority: PRIORITY.upperBody, fadeIn: 0 });
    let r = run(s, neutralSensors(rig), 30);
    expect(Math.abs(ang(r.frame, 'shoulder_l').flexion)).toBeLessThan(1e-6);
    expect(r.events).not.toContain('engaged');
    const sens = neutralSensors(rig);
    (sens as { stabilityMargin: number }).stabilityMargin = -0.12;
    sens.fallDirection.set([0, 0, 1]);
    const flex: number[] = [];
    const evs: string[] = [];
    for (let k = 0; k < 90; k++) {
      r = run(s, sens, 1, (30 + k) * DT);
      evs.push(...r.events);
      flex.push(ang(r.frame, 'shoulder_l').flexion);
    }
    expect(evs).toContain('engaged');
    expect(Math.max(...flex) - Math.min(...flex)).toBeGreaterThan(60 * DEG); // circling, not a static pose
    // stable again → eases back and releases
    const back = run(s, neutralSensors(rig), 90, 120 * DT);
    expect(back.events).toContain('released');
    expect(Math.abs(ang(back.frame, 'shoulder_l').flexion)).toBeLessThan(1e-6);
  });
  it('sideways fall: the opposite arm goes out (mirror-symmetric)', () => {
    const abd = (fx: number) => {
      const s = createBehaviourStack(rig, createRng(6));
      s.start(armsCounterbalance, { noise: 0 }, { fadeIn: 0 });
      const sens = neutralSensors(rig);
      (sens as { stabilityMargin: number }).stabilityMargin = -0.12;
      sens.fallDirection.set([fx, 0, 0]);
      let sl = 0, sr = 0;
      for (let k = 0; k < 60; k++) {
        const r = run(s, sens, 1, k * DT);
        sl += ang(r.frame, 'shoulder_l').abduction; sr += ang(r.frame, 'shoulder_r').abduction;
      }
      return [sl / 60, sr / 60] as const;
    };
    const right = abd(-1), left = abd(1);
    expect(right[0]).toBeGreaterThan(right[1] + 30 * DEG); // falling right: left arm out
    expect(left[1]).toBeGreaterThan(left[0] + 30 * DEG);
  });
});

describe('breathe', () => {
  it('extends the chest periodically at the requested rate (additive over the layers below)', () => {
    const s = createBehaviourStack(rig, createRng(7));
    s.start(breathe, { rate: 20, depth: 1, sway: 0 }, { priority: PRIORITY.idle, fadeIn: 0 });
    const fl: number[] = [];
    let inhales = 0;
    for (let k = 0; k < 600; k++) {
      const r = run(s, neutralSensors(rig), 1, k * DT);
      inhales += r.events.filter((e) => e === 'inhale').length;
      fl.push(ang(r.frame, 'thoracic').flexion);
    }
    expect(Math.min(...fl)).toBeLessThan(-2 * DEG);
    expect(Math.max(...fl)).toBeLessThanOrEqual(1e-6);
    expect(inhales).toBeGreaterThanOrEqual(3); // 10 s at 20/min (one per 3 s) with ±8 % jitter
    expect(inhales).toBeLessThanOrEqual(4);
  });
});

describe('armReach', () => {
  it("'auto' picks the hand on the target side, or the other hand for a target on an arm", () => {
    for (const [params, side] of [
      [{ target: 'point', x: 0.25, y: 1.3, z: 0.35 }, 'l'],
      [{ target: 'point', x: -0.25, y: 1.3, z: 0.35 }, 'r'],
      [{ target: 'part', part: 'upperarm_l', x: 0.025, y: 0, z: 0.037 }, 'r'],
      [{ target: 'part', part: 'thigh_r', x: 0, y: 0.1, z: 0.07 }, 'r'],
    ] as const) {
      const s = createBehaviourStack(rig, createRng(8));
      s.start(armReach, params as never, { fadeIn: 0 });
      // a target on the other arm: that arm first comes forward (0.6 s), then the hand reaches
      const onArm = params.target === 'part' && params.part.startsWith('upperarm');
      const { frame } = run(s, neutralSensors(rig), onArm ? 70 : 40);
      const other = side === 'l' ? 'r' : 'l';
      const moved = (n: string) => { const a = ang(frame, n); return Math.abs(a.flexion) + Math.abs(a.abduction) + Math.abs(a.rotation); };
      expect(moved(`shoulder_${side}`)).toBeGreaterThan(0.05);
      if (onArm) expect(ang(frame, `shoulder_${other}`).flexion / DEG).toBeCloseTo(35, 0); // presented (a point on the upper arm: 35 deg flexion, in against the ribs), not reaching
      else expect(moved(`shoulder_${other}`)).toBeLessThan(1e-6);
    }
  });
  it("emits 'unreachable' for a target out of reach, and 'reached' when the hand gets there", () => {
    const s = createBehaviourStack(rig, createRng(9));
    s.start(armReach, { target: 'point', x: 0.2, y: 1.4, z: 2, hand: 'left' }, { fadeIn: 0 });
    const r = run(s, neutralSensors(rig), 420);
    expect(r.events).toContain('unreachable');
    expect(r.events).not.toContain('reached');
    expect(() => createBehaviourStack(rig, createRng(1)).start(armReach, { part: 'tail' } as never)).toThrow();
  });
  it('a mirrored request gives the mirrored command (left/right symmetry of the planning and the solver)', () => {
    // the neutral frame is left/right symmetric, so the mirrored site with the other hand must
    // give the same anatomical angles on the other side (anatomical DOFs are mirrored), and
    // the same on the spine with lateral bend and rotation negated
    const mir = (n: string): string => n.endsWith('_l') ? n.slice(0, -2) + '_r' : n.endsWith('_r') ? n.slice(0, -2) + '_l' : n;
    const cases: [string, 'left' | 'right'][] = [['flank_r', 'left'], ['kidney_l', 'left'], ['lower_back', 'left'], ['elbow_r', 'left'], ['head_side_r', 'left'], ['thigh_outer_l', 'right']];
    const joints = ['clavicle_l', 'shoulder_l', 'elbow_l', 'wrist_l', 'clavicle_r', 'shoulder_r', 'elbow_r', 'wrist_r', 'lumbar', 'thoracic'];
    for (const [site, hand] of cases) {
      const frames: ControlFrame[] = [];
      for (const [st, h] of [[site, hand], [mir(site), hand === 'left' ? 'right' : 'left']] as const) {
        const s = createBehaviourStack(rig, createRng(3));
        s.start(armReach, { target: 'part', site: st, hand: h }, { fadeIn: 0 });
        frames.push(run(s, neutralSensors(rig), 90).frame);
      }
      for (const j of joints) {
        const a = getJointAngles(rig, frames[0]!.pose, j) as Record<string, number>;
        const b = getJointAngles(rig, frames[1]!.pose, mir(j)) as Record<string, number>;
        const central = mir(j) === j;
        Object.keys(a).forEach((k, i) => {
          const bv = central && i > 0 ? -b[k]! : b[k]!;
          expect(Math.abs(a[k]! - bv) / DEG, `${site}/${hand} ${j}.${k}`).toBeLessThan(0.05);
        });
      }
    }
  });
});

describe('determinism and allocation', () => {
  const build = (seed: number) => {
    const s = createBehaviourStack(rig, createRng(seed));
    s.start(breathe, {}, { priority: PRIORITY.idle });
    s.start(armsCounterbalance, {}, { priority: PRIORITY.upperBody });
    s.start(headLook, { mode: 'point', x: 1, y: 1.7, z: 3 }, { priority: 15 });
    s.start(armReach, { target: 'point', x: 0.25, y: 1.3, z: 0.35, hand: 'left' }, { priority: PRIORITY.upperBodyHigh });
    s.start(flinch, { x: -1, y: 0.2, z: 0.3, hold: 10 }, { priority: PRIORITY.reaction });
    return s;
  };
  const danger = (() => {
    const sens = neutralSensors(rig);
    (sens as { stabilityMargin: number }).stabilityMargin = -0.05;
    (sens as { tilt: number }).tilt = 0.4; // armsCounterbalance natural reads trunk tilt / rotation, not the margin
    return sens;
  })();

  it('same seed → identical frames', () => {
    const hash = (seed: number): number => {
      const s = build(seed);
      let h = 2166136261;
      for (let k = 0; k < 300; k++) {
        const f = s.update(danger, noWorld, k * DT, DT);
        const u = new Uint32Array(f.pose.buffer, f.pose.byteOffset, f.pose.length);
        for (let i = 0; i < u.length; i++) h = Math.imul(h ^ u[i]!, 0x01000193) >>> 0;
      }
      return h;
    };
    expect(hash(11)).toBe(hash(11));
    expect(hash(11)).not.toBe(hash(12));
  });

  it('update() allocates < 16 B per behaviour per update in steady state (framework included)', async () => {
    // V8's sampling heap profiler (every allocation counted, also those already collected),
    // attributed by call stack: only allocations made inside src/behaviours/ count. The total
    // heap counter cannot be used here: the vitest worker allocates ~50 B per update-time in
    // the background (RPC, timers), more than the budget being checked.
    interface PNode { callFrame: { url: string; functionName: string; lineNumber: number }; selfSize: number; children: PNode[] }
    let top = '';
    const ses = new Session();
    ses.connect();
    const measure = async (runN: (k: number) => void, k0: number): Promise<number> => {
      const k = k0;
      await ses.post('HeapProfiler.startSampling', { samplingInterval: 16, includeObjectsCollectedByMajorGC: true, includeObjectsCollectedByMinorGC: true });
      runN(k);
      const { profile } = (await ses.post('HeapProfiler.stopSampling')) as unknown as { profile: { head: PNode } };
      let bytes = 0;
      const sites: [string, number][] = [];
      const walk = (n: PNode, inside: boolean): void => {
        const ins = inside || n.callFrame.url.includes('/src/behaviours/');
        if (ins && n.selfSize > 0) {
          bytes += n.selfSize;
          sites.push([`${n.callFrame.functionName}@${n.callFrame.url.split('/').pop()}:${n.callFrame.lineNumber + 1}`, n.selfSize]);
        }
        for (const c of n.children) walk(c, ins);
      };
      walk(profile.head, false);
      sites.sort((x, y) => y[1] - x[1]);
      top = sites.slice(0, 4).map(([k, v]) => `${k} ${(v / k0).toFixed(0)} B`).join(', ');
      return bytes / k;
    };
    // Each configuration runs on a freshly evaluated copy of the behaviour modules
    // (vi.resetModules + import): JIT feedback left by the other tests in this file (other
    // params, modes, sensor shapes) would otherwise leak into the measurement. A throwaway
    // instance of the same configuration runs first, so the measured one is a SECOND
    // instance (shared optimised code), as with several characters.
    type Lib = typeof import('../../src/behaviours/index.js');
    type Cfg = [string, (s: ReturnType<typeof createBehaviourStack>, B: Lib) => void, number];
    const configs: Cfg[] = [
      ['empty stack', () => {}, 0],
      ['breathe', (s, B) => s.start(B.breathe, {}, { priority: B.PRIORITY.idle }), 1],
      ['armsCounterbalance (engaged)', (s, B) => s.start(B.armsCounterbalance, {}, { priority: B.PRIORITY.upperBody }), 1],
      ['armsCounterbalance natural (engaged)', (s, B) => s.start(B.armsCounterbalance, { style: 'natural' }, { priority: B.PRIORITY.upperBody }), 1],
      ['headLook', (s, B) => s.start(B.headLook, { mode: 'point', x: 1, y: 1.7, z: 3 }, { priority: 15 }), 1],
      ['armReach (body part)', (s, B) => s.start(B.armReach, { part: 'spine_upper', hand: 'left' }, { priority: B.PRIORITY.upperBodyHigh }), 1],
      ['armReach (point)', (s, B) => s.start(B.armReach, { target: 'point', x: 0.25, y: 1.3, z: 0.35, hand: 'left' }, { priority: B.PRIORITY.upperBodyHigh }), 1],
      // flinch is time-limited (hold ≤ 10 s): warmed up over many restarts, measured inside one hold
      ['flinch (hold phase)', (s, B) => s.start(B.flinch, { x: -1, y: 0.2, z: 0.3, hold: 10 }, { priority: B.PRIORITY.reaction }), 1],
      ['all five', (s, B) => {
        s.start(B.breathe, {}, { priority: B.PRIORITY.idle });
        s.start(B.armsCounterbalance, {}, { priority: B.PRIORITY.upperBody });
        s.start(B.headLook, { mode: 'point', x: 1, y: 1.7, z: 3 }, { priority: 15 });
        s.start(B.armReach, { part: 'spine_upper', hand: 'left' }, { priority: B.PRIORITY.upperBodyHigh });
        s.start(B.flinch, { x: -1, y: 0.2, z: 0.3, hold: 10 }, { priority: B.PRIORITY.reaction });
      }, 5],
    ];
    const T = 12.5; // constant time argument: a fresh double per call would be the caller's boxing
    const rows: string[] = [];
    for (const [name, setup, n] of configs) {
      vi.resetModules();
      const B = (await import('../../src/behaviours/index.js')) as Lib;
      const pre = B.createBehaviourStack(rig, B.createRng(29));
      setup(pre, B);
      for (let i = 0; i < 3000; i++) pre.update(danger, noWorld, T, DT);
      const s = B.createBehaviourStack(rig, B.createRng(30));
      setup(s, B);
      const runN = (k: number): void => {
        for (let i = 0; i < k; i++) {
          if (s.layers.length < n) s.start(B.flinch, { x: -1, y: 0.2, z: 0.3, hold: 10 }, { priority: B.PRIORITY.reaction });
          s.update(danger, noWorld, T, DT);
        }
      };
      runN(20000); // warm-up (JIT tiers up late in the vitest worker) and past every start transient
      const timed = s.layers.some((l) => l.behaviour === 'flinch');
      if (timed) {
        // a fresh flinch, past its attack: the window below lies inside its 10 s hold
        s.stop('flinch', 0);
        runN(2); // removed, then restarted by runN
        runN(60);
      }
      const best = await measure(runN, timed ? 450 : 20000);
      rows.push(`  ${name.padEnd(30)} ${best.toFixed(1).padStart(6)} B/update`);
      expect(best, `${name} (top sites: ${top})`).toBeLessThan(16 * Math.max(1, n));
      expect(s.layers.length, name).toBe(n);
    }
    ses.disconnect();
    process.stderr.write('\nallocation per update inside src/behaviours (steady state, 20 000 updates, sampled):\n' + rows.join('\n') + '\n');
  }, 60_000);

});
