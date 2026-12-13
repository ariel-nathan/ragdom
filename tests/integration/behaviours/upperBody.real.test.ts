/**
 * Upper-body behaviours on the real world (Jolt): arm IK accuracy at settle,
 * armReach to body targets (both hands, self-penetration), flinch timing and
 * joint speeds, headLook speed / stabilisation, breathe amplitude, and the
 * measured effect of armsCounterbalance on bodyBalance recoveries.
 * Tables go to stderr (report()); thresholds are deliberately loose: they
 * catch regressions, the tables are the measurement.
 */
import { describe, expect, it } from 'vitest';
import { createWorld } from '../../../src/world/index.js';
import type { Character, World } from '../../../src/world/types.js';
import type { Vec3 } from '../../../src/core/types.js';
import {
  armReach, armsCounterbalance, breathe, defineBehaviour, flinch, getJointAngles, headLook, PRIORITY,
} from '../../../src/behaviours/index.js';
import { bodyBalance } from '../../../src/behaviours/library/balance/index.js';
import { partPointToWorld, worldToPartRest } from '../../../src/behaviours/bodyFrame.js';
import { armChain, createArmIKResult, handPoint, solveArmIK } from '../../../src/behaviours/ik/arm.js';
import { DEG, readStates, report, spawnPinned } from './helpers.js';

const STEP = 1 / 60;

// ---------------------------------------------------------------------------
// helpers

/** Relative angular speed child vs parent part of joint j (deg/s). */
function jointSpeed(ch: Character, st: Float32Array, j: number): number {
  const c = ch.rig.jointChild[j]!, p = ch.rig.partParent[c]!;
  const dx = st[13 * c + 10]! - st[13 * p + 10]!, dy = st[13 * c + 11]! - st[13 * p + 11]!, dz = st[13 * c + 12]! - st[13 * p + 12]!;
  return Math.sqrt(dx * dx + dy * dy + dz * dz) / DEG;
}

/** Head forward (world, unit) from the head part rotation (rest = +Z). */
function headForward(ch: Character, st: Float32Array, out: Float64Array): Float64Array {
  const h = 13 * ch.rig.partIndex('head');
  const x = st[h + 3]!, y = st[h + 4]!, z = st[h + 5]!, w = st[h + 6]!;
  // rotate (0,0,1)
  out[0] = 2 * (x * z + w * y);
  out[1] = 2 * (y * z - w * x);
  out[2] = 1 - 2 * (x * x + y * y);
  return out;
}

/** Keep-out boxes of the trunk in chest rest space (same as ik/arm.ts) → penetration of a sphere (m). */
function trunkPenetration(ch: Character, st: Float32Array, p: ArrayLike<number>, r: number): number {
  const rig = ch.rig;
  const chest = armChain(rig, 'left').chest;
  const q = new Float64Array(3);
  let worst = -Infinity;
  for (const name of ['pelvis', 'spine_lower', 'spine_upper']) {
    const i = rig.partIndex(name);
    const sh = rig.def.parts[i]!.shape as { kind: string; halfExtents?: [number, number, number] };
    if (sh.kind !== 'box') continue;
    // part-local rest space of THAT part (each spine part moves on its own)
    worldToPartRest(rig, st, i, p, q);
    const [hx, hy, hz] = sh.halfExtents!;
    const cx = rig.partRestPosition[3 * i]!, cy = rig.partRestPosition[3 * i + 1]!, cz = rig.partRestPosition[3 * i + 2]!;
    const dx = Math.abs(q[0]! - cx) - hx, dy = Math.abs(q[1]! - cy) - hy, dz = Math.abs(q[2]! - cz) - hz;
    const outside = Math.hypot(Math.max(dx, 0), Math.max(dy, 0), Math.max(dz, 0));
    const inside = Math.min(Math.max(dx, dy, dz), 0);
    worst = Math.max(worst, r - (outside + inside));
  }
  void chest;
  return worst;
}

const HAND_R = 0.035;

// ---------------------------------------------------------------------------
// (1) arm IK accuracy at settle: a tiny behaviour holding solveArmIK toward a fixed world target

function ikHold(target: Vec3, side: 'left' | 'right') {
  return defineBehaviour({
    id: `ikHold_${side}`, doc: 'test: hold solveArmIK toward a fixed world target',
    params: {},
    create(_p, rig) {
      const res = createArmIKResult();
      const t = Float64Array.from(target);
      const ch = armChain(rig, side);
      const joints = [ch.clavicle, ch.shoulder, ch.elbow, ch.wrist];
      return {
        update(ctx) {
          solveArmIK(rig, side, ctx.sensors.states, t, ctx.out.pose, {}, res);
          for (const j of joints) { if (j >= 0) ctx.out.poseWeight[j] = 1; }
          return 'running';
        },
      };
    },
  });
}

describe('upper body on real physics', () => {
  it('(1) arm IK: hand position error at settle, grid of targets around the body, both arms', async () => {
    const world = await createWorld({ seed: 7 });
    const PEL = 1.3; // pinned pelvis height
    const dy = PEL - 0.985;
    const cases: { side: 'left' | 'right'; t: Vec3; ch: Character; reach: boolean }[] = [];
    let i = 0;
    for (const side of ['left', 'right'] as const) {
      const sx = side === 'left' ? 1 : -1;
      for (const lx of [0.05, 0.3, 0.55]) for (const ly of [1.0, 1.3, 1.6]) for (const lz of [0.25, 0.45]) {
        const x0 = 3 * i;
        const t: Vec3 = [x0 + sx * lx, ly + dy, lz];
        const ch = spawnPinned(world, x0, PEL);
        ch.behaviours.start(ikHold(t, side), {});
        const res = createArmIKResult();
        // static reachability (rest pose)
        const st0 = readStates(world, ch);
        solveArmIK(ch.rig, side, st0, t, new Float32Array(ch.rig.jointCount * 4), {}, res);
        cases.push({ side, t, ch, reach: res.residual < 0.01 });
        i++;
      }
    }
    for (let k = 0; k < 150; k++) world.step();
    report('\n(1) arm IK at settle (pinned pelvis, 2.5 s): target relative to the shoulder side (lateral, height above ground at stance, forward)');
    report('  side   lat   h     fwd  | IK reachable | hand error (cm) | limit viol (deg)');
    const hp = new Float64Array(3);
    const errs: number[] = [];
    for (const c of cases) {
      const st = readStates(world, c.ch);
      handPoint(c.ch.rig, c.side, st, hp);
      const e = Math.hypot(hp[0]! - c.t[0], hp[1]! - c.t[1], hp[2]! - c.t[2]);
      const d = c.ch.diagnostics();
      const lx = Math.abs(c.t[0] - Math.round(c.t[0] / 3) * 3);
      report(`  ${c.side.padEnd(5)} ${lx.toFixed(2)} ${(c.t[1] - dy).toFixed(2)} ${c.t[2].toFixed(2)} | ${(c.reach ? 'yes' : 'no').padEnd(12)} | ${(100 * e).toFixed(1).padStart(15)} | ${d.maxLimitViolationDeg.toFixed(2)}`);
      if (c.reach) errs.push(e);
      expect(d.hasNaN).toBe(false);
      expect(d.maxLimitViolationDeg).toBeLessThan(1);
    }
    errs.sort((a, b) => a - b);
    const med = errs[Math.floor(errs.length / 2)]!, max = errs[errs.length - 1]!;
    report(`  reachable targets: ${errs.length}/${cases.length}; open-loop hand error median ${(100 * med).toFixed(1)} cm, max ${(100 * max).toFixed(1)} cm (gravity sag of the position-controlled arm)`);
    expect(med).toBeLessThan(0.06);
    world.dispose();
  }, 30_000);

  it('(2) armReach: settle distance per body target, both hands, with self-penetration checks', async () => {
    const world = await createWorld({ seed: 3 });
    const CASES: [string, string, Vec3, 'left' | 'right' | 'both' | 'auto'][] = [
      ['chest (L hand)', 'spine_upper', [0.05, 0, 0.1], 'left'],
      ['chest (R hand)', 'spine_upper', [-0.05, 0, 0.1], 'right'],
      ['chest (both)', 'spine_upper', [0, 0, 0.1], 'both'],
      ['abdomen L (auto)', 'spine_lower', [0.04, 0, 0.09], 'auto'],
      ['abdomen R (auto)', 'spine_lower', [-0.04, 0, 0.09], 'auto'],
      ['thigh_l (auto)', 'thigh_l', [0, 0.1, 0.07], 'auto'],
      ['thigh_r (auto)', 'thigh_r', [0, 0.1, 0.07], 'auto'],
      ['head side L', 'head', [0.1, 0, 0], 'left'],
      ['forehead (R)', 'head', [0, 0.02, 0.1], 'right'],
      ['upperarm_l (auto=R)', 'upperarm_l', [0.025, 0, 0.037], 'auto'],
      ['upperarm_r (auto=L)', 'upperarm_r', [-0.025, 0, 0.037], 'auto'],
      ['pelvis side R', 'pelvis', [-0.16, 0, 0], 'auto'],
    ];
    const runs = CASES.map(([, part, off, hand], i) => {
      const ch = spawnPinned(world, 3 * i);
      ch.behaviours.start(armReach, { part, x: off[0], y: off[1], z: off[2], hand }, { fadeIn: 0.1, priority: PRIORITY.upperBodyHigh });
      return { ch, events: [] as string[], minPen: -Infinity, peakSpeed: 0 };
    });
    const hp = new Float64Array(3);
    for (let k = 0; k < 180; k++) {
      world.step();
      for (const r of runs) {
        for (const e of r.ch.behaviours.events) if (e.type === 'reached' || e.type === 'unreachable' || e.type === 'lost') r.events.push(`${e.type}@${(k * STEP).toFixed(2)}`);
        const st = readStates(world, r.ch);
        for (const side of ['left', 'right'] as const) {
          handPoint(r.ch.rig, side, st, hp);
          r.minPen = Math.max(r.minPen, trunkPenetration(r.ch, st, hp, HAND_R));
        }
        for (const jn of ['shoulder_l', 'shoulder_r', 'elbow_l', 'elbow_r']) r.peakSpeed = Math.max(r.peakSpeed, jointSpeed(r.ch, st, r.ch.rig.jointIndex(jn)));
      }
    }
    report('\n(2) armReach to body targets (pinned pelvis, 3 s): distance from the hand centre to the contact point (surface + hand radius)');
    report('  target                | reaching | dist L (cm) | dist R (cm) | hand→trunk pen (cm) | peak joint speed (deg/s) | events');
    const sp = new Float64Array(3);
    let ok = 0;
    for (let i = 0; i < CASES.length; i++) {
      const [name, part, off] = CASES[i]!;
      const r = runs[i]!;
      const st = readStates(world, r.ch);
      const n = Math.hypot(...off);
      partPointToWorld(r.ch.rig, st, r.ch.rig.partIndex(part), [off[0] * (1 + HAND_R / n), off[1] * (1 + HAND_R / n), off[2] * (1 + HAND_R / n)], sp);
      const dists: number[] = [];
      for (const side of ['left', 'right'] as const) {
        handPoint(r.ch.rig, side, st, hp);
        dists.push(Math.hypot(hp[0]! - sp[0]!, hp[1]! - sp[1]!, hp[2]! - sp[2]!));
      }
      const both = CASES[i]![3] === 'both';
      const reaching = both ? 'both' : dists[0]! < dists[1]! ? 'left' : 'right';
      const best = both ? Math.max(dists[0]!, dists[1]!) : Math.min(dists[0]!, dists[1]!);
      if (best < (both ? 0.1 : 0.05)) ok++;
      const d = r.ch.diagnostics();
      report(`  ${name.padEnd(21)} | ${reaching.padEnd(8)} | ${(100 * dists[0]!).toFixed(1).padStart(11)} | ${(100 * dists[1]!).toFixed(1).padStart(11)} | ${(100 * Math.max(0, r.minPen)).toFixed(1).padStart(19)} | ${r.peakSpeed.toFixed(0).padStart(24)} | ${r.events.join(' ')}`);
      expect(d.hasNaN).toBe(false);
      expect(d.maxLimitViolationDeg).toBeLessThan(1);
    }
    // human reaching: shoulder/elbow peaks of a few hundred deg/s
    for (const r of runs) expect(r.peakSpeed).toBeLessThan(1000);
    report(`  within 5 cm (10 cm for both hands): ${ok}/${CASES.length}`);
    expect(ok).toBeGreaterThanOrEqual(5);
    world.dispose();
  }, 30_000);

  it('(2b) armReach follows a moving point target and reports reached', async () => {
    const world = await createWorld({ seed: 4 });
    const ch = spawnPinned(world, 0);
    const h = ch.behaviours.start(armReach, { target: 'point', x: 0.25, y: 1.55, z: 0.35, hand: 'left' }, { priority: PRIORITY.upperBodyHigh });
    const hp = new Float64Array(3);
    let reachedAt = NaN;
    const track: number[] = [];
    for (let k = 0; k < 240; k++) {
      if (k >= 120) {
        // target circles slowly (0.25 Hz, r = 8 cm)
        const a = 2 * Math.PI * 0.25 * (k - 120) * STEP;
        h.setParams!({ x: 0.25 + 0.08 * Math.cos(a), y: 1.55 + 0.08 * Math.sin(a) });
      }
      world.step();
      for (const e of ch.behaviours.events) if (e.type === 'reached' && Number.isNaN(reachedAt)) reachedAt = k * STEP;
      if (k >= 150) {
        const st = readStates(world, ch);
        handPoint(ch.rig, 'left', st, hp);
        const a = 2 * Math.PI * 0.25 * (k - 120) * STEP;
        track.push(Math.hypot(hp[0]! - (0.25 + 0.08 * Math.cos(a)), hp[1]! - (1.55 + 0.08 * Math.sin(a)), hp[2]! - 0.35));
      }
    }
    const mean = track.reduce((a, b) => a + b, 0) / track.length;
    report(`\n(2b) armReach point target: reached at ${reachedAt.toFixed(2)} s; tracking a 0.25 Hz 8 cm circle via setParams: mean error ${(100 * mean).toFixed(1)} cm, max ${(100 * Math.max(...track)).toFixed(1)} cm`);
    expect(reachedAt).toBeLessThan(1.5);
    expect(mean).toBeLessThan(0.06);
    world.dispose();
  }, 30_000);

  it('(3) flinch: onset, peak joint speeds, overshoot, shield height, hand/head distances', async () => {
    const world = await createWorld({ seed: 5 });
    const DIRS: [string, Vec3][] = [['left', [1, 0.2, 0.3]], ['right', [-1, 0.2, 0.3]], ['front high', [0, 0.5, 1]], ['front low', [0, -0.6, 1]]];
    const runs = DIRS.map(([, d], i) => {
      const ch = spawnPinned(world, 3 * i);
      return { ch, d, h: ch.behaviours.start(flinch, { x: d[0], y: d[1], z: d[2], intensity: 1 }, { fadeIn: 0, priority: PRIORITY.reaction }) };
    });
    const T = 120;
    const series = runs.map(() => ({ head: [] as number[], hand: [] as number[], speed: { neck: 0, head: 0, shoulder: 0, elbow: 0, clavicle: 0 }, minHeadHand: Infinity, pen: -Infinity, status: '' }));
    const f0 = runs.map((r) => headForward(r.ch, readStates(world, r.ch), new Float64Array(3)));
    const hf = new Float64Array(3), hp = new Float64Array(3);
    for (let k = 0; k < T; k++) {
      world.step();
      runs.forEach((r, i) => {
        const st = readStates(world, r.ch), s = series[i]!;
        headForward(r.ch, st, hf);
        const f = f0[i]!;
        s.head.push(Math.acos(Math.min(1, hf[0]! * f[0]! + hf[1]! * f[1]! + hf[2]! * f[2]!)) / DEG);
        const shieldSide = r.d[0] < -0.3 ? 'right' : 'left';
        handPoint(r.ch.rig, shieldSide, st, hp);
        s.hand.push(hp[1]!);
        const head = 13 * r.ch.rig.partIndex('head');
        for (const side of ['left', 'right'] as const) {
          handPoint(r.ch.rig, side, st, hp);
          s.minHeadHand = Math.min(s.minHeadHand, Math.hypot(hp[0]! - st[head]!, hp[1]! - st[head + 1]!, hp[2]! - st[head + 2]!) - 0.1 - HAND_R);
          s.pen = Math.max(s.pen, trunkPenetration(r.ch, st, hp, HAND_R));
        }
        const J = (n: string) => r.ch.rig.jointIndex(n);
        s.speed.neck = Math.max(s.speed.neck, jointSpeed(r.ch, st, J('neck')));
        s.speed.head = Math.max(s.speed.head, jointSpeed(r.ch, st, J('head')));
        s.speed.shoulder = Math.max(s.speed.shoulder, jointSpeed(r.ch, st, J(`shoulder_${shieldSide[0]}`)));
        s.speed.elbow = Math.max(s.speed.elbow, jointSpeed(r.ch, st, J(`elbow_${shieldSide[0]}`)));
        s.speed.clavicle = Math.max(s.speed.clavicle, jointSpeed(r.ch, st, J(`clavicle_${shieldSide[0]}`)));
      });
    }
    report('\n(3) flinch, intensity 1 (pinned pelvis). Onset = time for the head to reach 10 % / 50 % / 90 % of its hold-phase deviation');
    report('  threat     | head dev hold | t10/t50/t90 (ms) | overshoot | shield hand rise (cm) @ms | peak deg/s neck/head/clav/shoulder/elbow | min hand-head gap (cm) | hand→trunk pen (cm) | status');
    runs.forEach((r, i) => {
      const s = series[i]!;
      const hold = s.head[Math.round(0.35 / STEP)]!; // inside the hold phase
      const tAt = (fr: number) => s.head.findIndex((v) => v >= fr * hold) * STEP * 1000;
      const peak = Math.max(...s.head.slice(0, Math.round(0.45 / STEP)));
      const rise = Math.max(...s.hand) - s.hand[0]!;
      const riseT = s.hand.findIndex((v) => v - s.hand[0]! >= 0.9 * rise) * STEP * 1000;
      const d = r.ch.diagnostics();
      report(`  ${DIRS[i]![0].padEnd(10)} | ${hold.toFixed(1).padStart(9)} deg | ${tAt(0.1).toFixed(0)}/${tAt(0.5).toFixed(0)}/${tAt(0.9).toFixed(0)} | ${((peak / hold - 1) * 100).toFixed(0).padStart(7)} % | ${(100 * rise).toFixed(0).padStart(6)} @ ${riseT.toFixed(0)} | ${[s.speed.neck, s.speed.head, s.speed.clavicle, s.speed.shoulder, s.speed.elbow].map((v) => v.toFixed(0)).join('/')} | ${(100 * s.minHeadHand).toFixed(1).padStart(6)} | ${(100 * Math.max(0, s.pen)).toFixed(1).padStart(4)} | limitViol ${d.maxLimitViolationDeg.toFixed(2)}`);
      expect(hold).toBeGreaterThan(8);
      expect(tAt(0.5)).toBeLessThan(200);
      expect(tAt(0.1)).toBeGreaterThan(20);
      expect(rise).toBeGreaterThan(0.15);
      expect(d.maxLimitViolationDeg).toBeLessThan(1);
    });
    // completes: hold 0.35 + release 0.6 + onset ≈ 1.1 s
    for (let k = 0; k < 60; k++) world.step();
    for (const r of runs) expect(r.ch.behaviours.layers.length === 0 || r.h.status !== 'running').toBe(true);
    world.dispose();
  }, 30_000);

  it('(4) headLook: 60° turn timing / speed / overshoot, and gaze stabilisation against a swaying trunk', async () => {
    const world = await createWorld({ seed: 6 });
    // trunk sway layer below (lumbar rotation ±15° at 0.5 Hz)
    const sway = defineBehaviour({
      id: 'sway', doc: 'test: lumbar rotation sway', params: {},
      create(_p, rig) {
        const j = rig.jointIndex('lumbar');
        const a = { flexion: 0, lateralBend: 0, rotation: 0 };
        return {
          update(ctx) {
            a.rotation = 15 * DEG * Math.sin(2 * Math.PI * 0.5 * ctx.elapsed);
            const p = ctx.out.pose;
            // write via anatomy (imported lazily to keep this helper self-contained)
            setLumbar(rig, p, j, a);
            ctx.out.poseWeight[j] = 1;
            return 'running';
          },
        };
      },
    });
    const ch1 = spawnPinned(world, 0);
    ch1.behaviours.start(headLook, { mode: 'direction', x: Math.sin(60 * DEG), y: 0, z: Math.cos(60 * DEG), drift: 0 }, { fadeIn: 0, priority: PRIORITY.upperBody });
    const chS = [1, 0].map((stab, i) => {
      const ch = spawnPinned(world, 3 + 3 * i);
      ch.behaviours.start(sway, {}, { priority: PRIORITY.locomotion });
      ch.behaviours.start(headLook, { mode: 'direction', x: 0, y: 0, z: 1, drift: 0, stabilise: stab }, { fadeIn: 0, priority: PRIORITY.upperBody });
      return ch;
    });
    const hf = new Float64Array(3);
    const yaw1: number[] = [];
    let peakHead = 0, peakNeck = 0;
    const yawS: number[][] = [[], []];
    for (let k = 0; k < 240; k++) {
      world.step();
      const st = readStates(world, ch1);
      headForward(ch1, st, hf);
      yaw1.push(Math.atan2(hf[0]!, hf[2]!) / DEG);
      peakHead = Math.max(peakHead, jointSpeed(ch1, st, ch1.rig.jointIndex('head')));
      peakNeck = Math.max(peakNeck, jointSpeed(ch1, st, ch1.rig.jointIndex('neck')));
      chS.forEach((ch, i) => {
        const s2 = readStates(world, ch);
        headForward(ch, s2, hf);
        if (k >= 60) yawS[i]!.push(Math.atan2(hf[0]!, hf[2]!) / DEG);
      });
    }
    const final = yaw1[yaw1.length - 1]!;
    const tFrac = (fr: number) => yaw1.findIndex((v) => v >= fr * 60) * STEP * 1000;
    const over = Math.max(...yaw1) - final;
    const rms = (a: number[]) => Math.sqrt(a.reduce((s, v) => s + v * v, 0) / a.length);
    const neckAng = getJointAngles(ch1.rig, ch1.control.pose, 'neck') as { rotation: number };
    const headAng = getJointAngles(ch1.rig, ch1.control.pose, 'head') as { rotation: number };
    report('\n(4) headLook 60° to the left (pinned pelvis, no drift)');
    report(`  gaze yaw at 4 s ${final.toFixed(1)}°; t50 ${tFrac(0.5).toFixed(0)} ms, t90 ${tFrac(0.9).toFixed(0)} ms; overshoot ${over.toFixed(1)}°; peak joint speed head ${peakHead.toFixed(0)} deg/s, neck ${peakNeck.toFixed(0)} deg/s (human head saccades ~300-600 deg/s)`);
    report(`  final split (commanded): neck ${(neckAng.rotation / DEG).toFixed(1)}°, head ${(headAng.rotation / DEG).toFixed(1)}°`);
    report(`  stabilisation with lumbar sway ±15° at 0.5 Hz: gaze yaw RMS ${rms(yawS[0]!).toFixed(1)}° (stabilise 1) vs ${rms(yawS[1]!).toFixed(1)}° (stabilise 0)`);
    expect(final).toBeGreaterThan(48);
    expect(tFrac(0.9)).toBeLessThan(600);
    expect(over).toBeLessThan(8);
    expect(rms(yawS[0]!)).toBeLessThan(0.6 * rms(yawS[1]!));
    world.dispose();
  }, 30_000);

  it('(4b) headLook reaches the full requested angle up to the anatomical total (cervical 80° + thoracic 33°)', async () => {
    const world = await createWorld({ seed: 7 });
    // [yaw, pitch] requests (deg) and the expected achieved gaze (clamped to the anatomical range)
    const cases: [number, number, number, number][] = [
      [30, 0, 30, 0], [60, 0, 60, 0], [-60, 0, -60, 0], [90, 0, 90, 0], [110, 0, 110, 0], [-110, 0, -110, 0],
      [140, 0, 113, 0], [0, 50, 0, 50], [0, -60, 0, -60], [60, 30, 60, 30], [-45, -40, -45, -40],
    ];
    const chs = cases.map(([yw, pt], i) => {
      const ch = spawnPinned(world, 3 * i);
      const c = Math.cos(pt * DEG);
      ch.behaviours.start(headLook, { mode: 'direction', x: c * Math.sin(yw * DEG), y: Math.sin(pt * DEG), z: c * Math.cos(yw * DEG), drift: 0 }, { fadeIn: 0, priority: PRIORITY.upperBody });
      return ch;
    });
    for (let k = 0; k < 240; k++) world.step();
    const hf = new Float64Array(3);
    report('\n(4b) headLook full range (pinned pelvis, 4 s): requested → achieved gaze (head forward, world)');
    let worst = 0;
    cases.forEach(([yw, pt, ey, ep], i) => {
      const st = readStates(world, chs[i]!);
      headForward(chs[i]!, st, hf);
      const ay = Math.atan2(hf[0]!, hf[2]!) / DEG, ap = Math.atan2(hf[1]!, Math.hypot(hf[0]!, hf[2]!)) / DEG;
      const e = Math.hypot(ay - ey, ap - ep);
      worst = Math.max(worst, e);
      report(`  yaw ${String(yw).padStart(4)} pitch ${String(pt).padStart(4)} → yaw ${ay.toFixed(1).padStart(6)} pitch ${ap.toFixed(1).padStart(6)}  (expected ${ey}/${ep}, error ${e.toFixed(1)}°)`);
    });
    expect(worst).toBeLessThan(4);
  });

  it('(5) breathe: chest and clavicle amplitude and period', async () => {
    const world = await createWorld({ seed: 8 });
    const ch = spawnPinned(world, 0);
    ch.behaviours.start(breathe, { rate: 15, depth: 1, sway: 0 }, { priority: PRIORITY.idle });
    const chest: number[] = [], clav: number[] = [];
    let inhales = 0;
    const thor = ch.rig.jointIndex('thoracic');
    for (let k = 0; k < 600; k++) {
      world.step();
      for (const e of ch.behaviours.events) if (e.type === 'inhale') inhales++;
      if (k < 120) continue;
      const st = readStates(world, ch);
      // thoracic relative pitch: chest vs lower spine forward vectors
      const c = ch.rig.jointChild[thor]!, p = ch.rig.partParent[c]!;
      const pitch = (i: number) => { const x = st[13 * i + 3]!, y = st[13 * i + 4]!, z = st[13 * i + 5]!, w = st[13 * i + 6]!; return Math.asin(2 * (w * x - y * z)); };
      chest.push((pitch(c) - pitch(p)) / DEG);
      const cl = ch.rig.partIndex('clavicle_l');
      clav.push(st[13 * cl + 1]!);
    }
    const pp = (a: number[]) => Math.max(...a) - Math.min(...a);
    report(`\n(5) breathe 15/min depth 1: thoracic pitch peak-to-peak ${pp(chest).toFixed(2)}° (commanded 3°), clavicle rise ${(1000 * pp(clav)).toFixed(1)} mm, inhales in 10 s: ${inhales}`);
    expect(pp(chest)).toBeGreaterThan(1);
    expect(pp(chest)).toBeLessThan(6);
    expect(inhales).toBeGreaterThanOrEqual(2);
    world.dispose();
  }, 30_000);

  // Skipped: compares outcomes on the retired balancer A, where single runs are chaotic (a 1e-6 change in foot load flips them).
  // To be replaced by the paired evaluation against bodyBalanceB once that balancer is final.
  it.skip('(6) armsCounterbalance: effect on bodyBalance recoveries (with vs without, same pushes)', async () => {
    const PUSHES: [string, Vec3][] = [
      ['fwd 20', [0, 0, 20]], ['fwd 30', [0, 0, 30]], ['fwd 40', [0, 0, 40]], ['back 20', [0, 0, -20]], ['back 30', [0, 0, -30]],
      ['side 20', [20, 0, 0]], ['side 30', [30, 0, 0]], ['side 40', [40, 0, 0]],
    ];
    const run = async (impulse: Vec3, arms: boolean) => {
      const world: World = await createWorld({ seed: 11 });
      world.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [30, 0.5, 30] }, position: [0, -0.5, 0], friction: 0.9 });
      const ch = world.spawnCharacter({ position: [0, 0, 0] });
      ch.behaviours.start(bodyBalance, {}, { priority: PRIORITY.balance });
      if (arms) ch.behaviours.start(armsCounterbalance, {}, { priority: PRIORITY.upperBody });
      let steps = 0, engaged = false, maxTilt = 0, fell = false, recover = NaN, okTime = 0, armPeak = 0;
      for (let k = 0; k < 300; k++) {
        if (k === 60) ch.applyImpulse('spine_upper', impulse);
        world.step();
        const s = ch.sensors;
        for (const e of ch.behaviours.events) {
          if (e.type === 'step') steps++;
          if (e.type === 'engaged') engaged = true;
        }
        if (k > 60) {
          maxTilt = Math.max(maxTilt, s.tilt / DEG);
          const pel = ch.sensors.states[1]!;
          if (pel < 0.6) fell = true;
          if (Number.isNaN(recover)) {
            okTime = s.stabilityMargin > 0.01 ? okTime + STEP : 0;
            if (okTime >= 0.3) recover = (k - 60) * STEP - 0.3;
          }
          const st = readStates(world, ch);
          if (!fell && k < 60 + 90) armPeak = Math.max(armPeak, jointSpeed(ch, st, ch.rig.jointIndex('shoulder_l')), jointSpeed(ch, st, ch.rig.jointIndex('shoulder_r')));
        }
      }
      world.dispose();
      return { steps, engaged, maxTilt, fell, recover, armPeak };
    };
    report('\n(6) armsCounterbalance over bodyBalance: impulse on the chest (N·s) at t = 1 s, 4 s after');
    report('  push      | without: fell / recover (s) / steps / max tilt | with arms: fell / recover (s) / steps / max tilt / engaged / peak shoulder deg/s (first 1.5 s, while up)');
    let better = 0, worse = 0;
    for (const [name, imp] of PUSHES) {
      const a = await run(imp, false), b = await run(imp, true);
      report(`  ${name.padEnd(9)} | ${String(a.fell).padEnd(5)} / ${a.recover.toFixed(2).padStart(5)} / ${a.steps} / ${a.maxTilt.toFixed(1).padStart(5)} | ${String(b.fell).padEnd(5)} / ${b.recover.toFixed(2).padStart(5)} / ${b.steps} / ${b.maxTilt.toFixed(1).padStart(5)} / ${b.engaged} / ${b.armPeak.toFixed(0)}`);
      if (a.fell && !b.fell) better++;
      if (!a.fell && b.fell) worse++;
      expect(Number.isFinite(b.maxTilt)).toBe(true);
    }
    report(`  outcome changes: saved ${better}, lost ${worse}`);
    expect(worse).toBeLessThanOrEqual(1);
  }, 60_000);
});

// small anatomy helper for the sway layer (keeps the test's behaviour allocation-free)
import { setJointAngles } from '../../../src/behaviours/index.js';
function setLumbar(rig: Parameters<typeof setJointAngles>[0], p: Float32Array, j: number, a: { flexion: number; lateralBend: number; rotation: number }): void {
  setJointAngles(rig, p, j, a);
}
