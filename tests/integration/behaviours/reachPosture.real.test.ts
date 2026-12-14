/**
 * Posture of a wound reach and of the free arm, on real physics (balanced standing, bodyBalanceB, natural arms):
 *  - torso / thigh reaches: the elbow stays low and close and the shoulder is not shrugged (upper-arm elevation
 *    from the trunk's down axis, clavicle elevation, both held over the last second), the hand does not rise above
 *    its start and end on the way (user report: the hand went to the chest before coming down to the abdomen, and
 *    the upper arm and shoulder came up like a chicken wing);
 *  - self-arm hold: a bullet on the other arm (InjuryDirector), the wounded arm presented across the belly and the
 *    good hand on the wound, reached in 1.5 s and held (user report: the hand never got there, nothing was held);
 *  - free arm during a held hunch (blunt thigh hit): it hangs, it does not windmill (user report: held out
 *    sideways and wagging for as long as the hunch lasted).
 * Before / after this test (reports in the commit message): abdomen elevation 51 -> 36 deg, clavicle 7.0 -> 6.9 deg
 * (peak 34 -> 8), rise above the end 7.8 -> 0.4 cm; chest elevation 67 -> 29 deg, clavicle 21 -> 6 deg; free arm
 * 57 -> 24 cm from the pelvis.
 */
import { describe, expect, it } from 'vitest';
import { createWorld } from '../../../src/world/index.js';
import { armReach, armsCounterbalance, siteFor, PRIORITY, projectToSurface, partPointToWorld, worldToPartRest } from '../../../src/behaviours/index.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import { InjuryDirector } from '../../../src/behaviours/library/injury/index.js';
import { jointWorldPosition } from '../../../src/behaviours/kinematics.js';
import { handContactPoint } from '../../../src/behaviours/ik/arm.js';
import { flatTerrain } from '../../../src/harness/scenarios/terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../../../src/harness/scenarios/terrainSpawn.js';

const DT = 1 / 60;
const DEG = 180 / Math.PI;

interface PostureResult { reachedAt: number; rise: number; elevHeld: number; clavHeld: number; clavPeak: number }

async function reachPosture(site: string, hand: 'left' | 'right'): Promise<PostureResult> {
  const world = await createWorld({ seed: 7 });
  world.addStatic({ name: 'floor', shape: { kind: 'box', halfExtents: [3, 0.5, 3] }, position: [0, -0.5, 0], friction: 1 });
  const ch = world.spawnCharacter({ position: [0, 0, 0] });
  ch.behaviours.start(bodyBalanceB, {} as never, { priority: PRIORITY.balance });
  ch.behaviours.start(armsCounterbalance, { style: 'natural' } as never, { priority: PRIORITY.upperBody });
  const rig = ch.rig, sd = hand === 'left' ? 'l' : 'r';
  const chest = rig.partIndex('spine_upper');
  const jSh = rig.jointIndex(`shoulder_${sd}`), jEl = rig.jointIndex(`elbow_${sd}`), jCl = rig.jointIndex(`clavicle_${sd}`);
  const s = siteFor(rig, site)!, part = rig.partIndex(s.part);
  const sp = new Float64Array(3), sn = new Float64Array(3);
  projectToSurface(rig, part, s.offset, sp, sn);
  const w = new Float64Array(3), H = new Float64Array(3), S = new Float64Array(3), E = new Float64Array(3), C = new Float64Array(3), T = new Float64Array(3);
  const rel = (j: number, out: Float64Array): void => { jointWorldPosition(rig, ch.sensors.states, j, w, 13); worldToPartRest(rig, ch.sensors.states, chest, w, out); };
  const clavAngle = (): number => Math.atan2(S[1]! - C[1]!, Math.hypot(S[0]! - C[0]!, S[2]! - C[2]!));
  const SETTLE = 90, RUN = 150;
  let reachedAt = -1, cl0 = 0;
  const hy: number[] = [], el: number[] = [], clv: number[] = [];
  let ty = 0;
  for (let k = 0; k < SETTLE + RUN; k++) {
    if (k === SETTLE) {
      rel(jSh, S); rel(jCl, C); cl0 = clavAngle();
      ch.behaviours.start(armReach, { target: 'part', site, hand, press: 0.6, speed: 1.6 } as never, { priority: PRIORITY.upperBody + 5 });
    }
    world.step();
    if (k < SETTLE) continue;
    for (const e of ch.behaviours.events) if (e.behaviour === 'armReach' && e.type === 'reached' && reachedAt < 0) reachedAt = (k - SETTLE) * DT;
    const st = ch.sensors.states;
    handContactPoint(rig, hand, st, 0, w); worldToPartRest(rig, st, chest, w, H);
    partPointToWorld(rig, st, part, sp, w); worldToPartRest(rig, st, chest, w, T); ty = T[1]!;
    rel(jSh, S); rel(jEl, E); rel(jCl, C);
    const ax = E[1]! - S[1]!, L = Math.hypot(E[0]! - S[0]!, ax, E[2]! - S[2]!);
    el.push(Math.acos(-ax / L) * DEG);
    clv.push((clavAngle() - cl0) * DEG);
    if (reachedAt < 0) hy.push(H[1]!);
  }
  world.dispose();
  const med = (a: number[]): number => { const x = a.slice(-60).sort((p, q) => p - q); return x[30]!; };
  return { reachedAt, rise: Math.max(...hy) - Math.max(hy[0]!, ty), elevHeld: med(el), clavHeld: med(clv), clavPeak: Math.max(...clv) };
}

interface HoldResult { reachT: number; held: number; unreachable: number }

async function armHold(site: string, seed: number): Promise<HoldResult> {
  const world = await createWorld({ seed });
  const c = spawnOnTerrain(world, flatTerrain(world), { heading: 0 });
  c.behaviours.start(bodyBalanceB);
  c.behaviours.start(armsCounterbalance, { style: 'natural' } as never, { priority: PRIORITY.upperBody });
  holdSpawnPose(c);
  const dir = new InjuryDirector(c, {});
  const rig = c.rig, s = siteFor(rig, site)!, part = rig.partIndex(s.part);
  const sp = new Float64Array(3), sn = new Float64Array(3), w = new Float64Array(3), nw = new Float64Array(3);
  projectToSurface(rig, part, s.offset, sp, sn);
  const HIT = 60, HOLD = 4;
  let start = -1, reached = -1, on = 0, tot = 0, unreachable = 0;
  for (let k = 0; k < HIT + (0.4 + 1.5 + HOLD) / DT; k++) {
    if (k === HIT) {
      partPointToWorld(rig, c.sensors.states, part, sp, w);
      partPointToWorld(rig, c.sensors.states, part, [sp[0]! + sn[0]!, sp[1]! + sn[1]!, sp[2]! + sn[2]!], nw);
      dir.applyHit({ part: s.part, point: [w[0]!, w[1]!, w[2]!], direction: [w[0]! - nw[0]!, w[1]! - nw[1]!, w[2]! - nw[2]!], impulse: 6, kind: 'bullet' });
    }
    world.step(); dir.update(DT);
    for (const e of c.behaviours.events) {
      if (e.behaviour !== 'armReach') continue;
      if (e.type === 'started' && start < 0) start = k;
      if (e.type === 'reached' && reached < 0) reached = k;
      if (e.type === 'unreachable') unreachable++;
    }
    if (reached >= 0 && k > reached && k <= reached + HOLD / DT) { tot++; if (dir.wounds.some((x) => x.pressure)) on++; }
  }
  world.dispose();
  return { reachT: reached >= 0 && start >= 0 ? (reached - start) * DT : Infinity, held: tot > 0 ? on / tot : 0, unreachable };
}

async function freeArmDuringHunch(seed: number): Promise<{ lateralMax: number; speedMean: number; tiltMax: number }> {
  const world = await createWorld({ seed });
  const c = spawnOnTerrain(world, flatTerrain(world), { heading: 0 });
  c.behaviours.start(bodyBalanceB);
  c.behaviours.start(armsCounterbalance, { style: 'natural' } as never, { priority: PRIORITY.upperBody });
  holdSpawnPose(c);
  const dir = new InjuryDirector(c, {});
  const rig = c.rig, st = c.sensors.states, pel = rig.pelvis, hl = rig.partIndex('hand_l');
  const HIT = 60;
  let lateralMax = 0, speedSum = 0, n = 0, tiltMax = 0;
  for (let k = 0; k < HIT + 6 / DT; k++) {
    if (k === HIT) {
      const p = 13 * rig.partIndex('thigh_r');
      dir.applyHit({ part: 'thigh_r', point: [st[p]!, st[p + 1]!, st[p + 2]! + 0.07], direction: [0, 0, -1], impulse: 40, kind: 'blunt' });
    }
    world.step(); dir.update(DT);
    if (k < HIT + 2.5 / DT) continue;
    const fx = c.sensors.chestForward[0]!, fz = c.sensors.chestForward[2]!, fl = Math.hypot(fx, fz) || 1;
    const dx = st[13 * hl]! - st[13 * pel]!, dz = st[13 * hl + 2]! - st[13 * pel + 2]!;
    lateralMax = Math.max(lateralMax, Math.abs((dx * fz - dz * fx) / fl));
    speedSum += Math.hypot(st[13 * hl + 7]! - st[13 * pel + 7]!, st[13 * hl + 8]! - st[13 * pel + 8]!, st[13 * hl + 9]! - st[13 * pel + 9]!); n++;
    tiltMax = Math.max(tiltMax, c.sensors.tilt);
  }
  world.dispose();
  return { lateralMax, speedMean: speedSum / n, tiltMax };
}

describe('wound reach posture (balanced standing, natural arms)', () => {
  for (const site of ['abdomen', 'chest_center', 'chest_l', 'thigh_front_r']) {
    it(`${site}: elbow low and close, shoulder not shrugged, no rise above the path`, async () => {
      const r = await reachPosture(site, 'right');
      console.log(`[posture] ${site}: reached ${r.reachedAt.toFixed(2)} s, rise ${(100 * r.rise).toFixed(1)} cm, upper arm ${r.elevHeld.toFixed(0)} deg, clavicle held ${r.clavHeld.toFixed(1)} peak ${r.clavPeak.toFixed(1)} deg`);
      expect(r.reachedAt).toBeGreaterThan(0);
      expect(r.reachedAt).toBeLessThan(1.2);
      expect(r.rise).toBeLessThan(0.03);
      expect(r.elevHeld).toBeLessThan(45);
      expect(r.clavHeld).toBeLessThan(10);
      expect(r.clavPeak).toBeLessThan(12);
    }, 120_000);
  }
});

describe('self-arm hold (bullet on the other arm, InjuryDirector)', () => {
  for (const site of ['upperarm_l', 'elbow_r', 'forearm_l', 'hand_r']) {
    it(`${site}: the other hand covers it within 1.5 s and keeps it covered`, async () => {
      for (const seed of [1, 2]) {
        const r = await armHold(site, seed);
        console.log(`[hold] ${site} seed ${seed}: reached ${r.reachT.toFixed(2)} s, held ${(100 * r.held).toFixed(0)} %, unreachable ${r.unreachable}`);
        expect(r.reachT).toBeLessThanOrEqual(1.5);
        expect(r.held).toBeGreaterThanOrEqual(0.9);
      }
    }, 240_000);
  }
});

describe('free arm during a held hunch (blunt thigh hit)', () => {
  it('hangs: no windmill out to the side, no sustained swing', async () => {
    const r = await freeArmDuringHunch(1);
    console.log(`[free arm] lateral max ${(100 * r.lateralMax).toFixed(1)} cm, mean speed ${r.speedMean.toFixed(2)} m/s, tilt ${r.tiltMax.toFixed(2)} rad`);
    expect(r.tiltMax).toBeGreaterThan(0.3); // it is a hunch
    expect(r.lateralMax).toBeLessThan(0.35); // hangs at ~0.25 m; it was 0.6-0.7 m
    expect(r.speedMean).toBeLessThan(0.1); // it was 0.4 m/s
  }, 120_000);
});
