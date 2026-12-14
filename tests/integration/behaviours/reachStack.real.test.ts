/**
 * Two hands stacked on one wound (armReach hand 'both', stack), on real physics (balanced standing, bodyBalanceB, natural
 * arms): the bottom hand on the wound, the top palm on the back of it.
 *  - both hands reached within 1.5 s and held over the hold window (bottom: palm on the skin within 4 cm of its place;
 *    top: palm on the back of the bottom hand within 4 cm of its place);
 *  - the hands do not go into each other (deepest overlap of the two hand capsules <= 2 mm) and the body keeps its balance;
 *  - releaseHand lets one go while the other holds: the top released, the bottom stays within 2 cm of its place; the
 *    bottom released (it slides out from under), the top comes down onto the wound along the normal (within 2 cm of
 *    that line all the way, within 2 cm of the wound at the end).
 * Measured (.scratch/stack.ts, 10 seeds, 10 s hold, commit message): chest 10/10, belly 10/10; hands 0.4-1.3 mm into
 * each other (side by side, the old 'both': 15-21 mm).
 */
import { describe, expect, it } from 'vitest';
import { createWorld } from '../../../src/world/index.js';
import { armReach, armsCounterbalance, BODY_SITES, PRIORITY, projectToSurface, partPointToWorld, partRestDirToWorld, surfaceDistance } from '../../../src/behaviours/index.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import { handContactPoint } from '../../../src/behaviours/ik/arm.js';

const DT = 1 / 60, R = 0.035, HOLD = 4;

interface StackResult { reached: number[]; held: number[]; overlap: number; balanceLost: number; afterRelease: number; top: number }

async function stackRun(site: string, seed: number, releaseTop: boolean): Promise<StackResult> {
  const world = await createWorld({ seed });
  world.addStatic({ name: 'floor', shape: { kind: 'box', halfExtents: [3, 0.5, 3] }, position: [0, -0.5, 0], friction: 1 });
  const ch = world.spawnCharacter({ position: [0, 0, 0] });
  ch.behaviours.start(bodyBalanceB, {} as never, { priority: PRIORITY.balance });
  ch.behaviours.start(armsCounterbalance, { style: 'natural' } as never, { priority: PRIORITY.upperBody });
  const rig = ch.rig, s = BODY_SITES[site]!, part = rig.partIndex(s.part);
  const hp = [rig.handL, rig.handR], hh = (rig.def.parts[rig.handL]!.shape as { halfHeight: number }).halfHeight;
  const sp = new Float64Array(3), sn = new Float64Array(3);
  projectToSurface(rig, part, s.offset, sp, sn);
  const w = new Float64Array(3), n = new Float64Array(3), a = new Float64Array(3), b = new Float64Array(3), hc = new Float64Array(3), sd = new Float64Array(4);
  // contact centre one hand radius off the wound (lay 0) or on the back of the bottom hand (lay 1)
  const place = (st: ArrayLike<number>, lay: number, o: Float64Array): void => {
    partPointToWorld(rig, st, part, sp, w); partRestDirToWorld(rig, st, part, sn, n);
    const k = R * (1 + 2 * lay); o[0] = w[0]! + k * n[0]!; o[1] = w[1]! + k * n[1]!; o[2] = w[2]! + k * n[2]!;
  };
  const axisPoint = (st: ArrayLike<number>, p: number, y: number, o: Float64Array): void => {
    const s0 = 13 * p, qx = st[s0 + 3]!, qy = st[s0 + 4]!, qz = st[s0 + 5]!, qw = st[s0 + 6]!;
    const tx = -2 * qz * y, tz = 2 * qx * y;
    o[0] = st[s0]! + qw * tx + qy * tz; o[1] = st[s0 + 1]! + y + (qz * tx - qx * tz); o[2] = st[s0 + 2]! + qw * tz - qy * tx;
  };
  const dist = (p: Float64Array, q: Float64Array): number => Math.hypot(p[0]! - q[0]!, p[1]! - q[1]!, p[2]! - q[2]!);
  const SETTLE = 90, total = SETTLE + Math.round((1.5 + HOLD + 2) / DT);
  let layer: { setParams(p: object): void } | null = null;
  const tr = [-1, -1], held = [0, 0];
  let top = -1, tot = 0, overlap = 0, balanceLost = 0, relK = -1, relH = -1, after = 0;
  for (let k = 0; k < total; k++) {
    if (k === SETTLE) layer = ch.behaviours.start(armReach, { target: 'part', site, hand: 'both', stack: true, press: 0.6, speed: 1.6 } as never, { priority: PRIORITY.upperBody + 5 }) as never;
    if (relK < 0 && top >= 0 && k === Math.max(tr[0]!, tr[1]!) + Math.round(HOLD / DT)) {
      relK = k; relH = releaseTop ? top : 1 - top;
      layer!.setParams({ releaseHand: relH === 0 ? 'left' : 'right' });
    }
    world.step();
    if (k < SETTLE) continue;
    for (const e of ch.behaviours.events) {
      if (e.behaviour === 'armReach' && e.type === 'reached') { const h = (e.data as { hand: string }).hand === 'left' ? 0 : 1; if (tr[h]! < 0) tr[h] = k; }
      if (e.behaviour === 'bodyBalanceB' && e.type === 'balanceLost') balanceLost++;
    }
    const st = ch.sensors.states;
    if (top < 0 && tr[0]! >= 0 && tr[1]! >= 0) {
      place(st, 1, a);
      handContactPoint(rig, 'left', st, 0, hc); const dl = dist(hc, a);
      handContactPoint(rig, 'right', st, 0, hc); const dr = dist(hc, a);
      top = dl < dr ? 0 : 1;
    }
    let gap = 1;
    for (let i = 0; i <= 8; i++) { axisPoint(st, hp[1]!, -hh + (2 * hh * i) / 8, a); surfaceDistance(rig, st, hp[0]!, a, sd); if (sd[0]! - R < gap) gap = sd[0]! - R; }
    if (-gap > overlap) overlap = -gap;
    if (top >= 0 && relK < 0) {
      tot++;
      for (let h = 0; h < 2; h++) {
        handContactPoint(rig, h ? 'right' : 'left', st, 0, hc);
        place(st, h === top ? 1 : 0, a);
        const d = dist(hc, a);
        if (h === top) { if (gap < 0.01 && d < 0.04) held[h] = held[h]! + 1; }
        else { surfaceDistance(rig, st, part, hc, sd); if (sd[0]! < R + 0.01 && d < 0.04) held[h] = held[h]! + 1; }
      }
    }
    if (relK >= 0 && k > relK + 1) {
      const o = 1 - relH;
      handContactPoint(rig, o ? 'right' : 'left', st, 0, hc);
      place(st, 0, a);
      let d = dist(hc, a);
      if (o === top) {
        // a top hand comes down along the normal: distance to the line wound place -> stacked place
        place(st, 1, b);
        const ux = b[0]! - a[0]!, uy = b[1]! - a[1]!, uz = b[2]! - a[2]!, uu = ux * ux + uy * uy + uz * uz;
        let q = ((hc[0]! - a[0]!) * ux + (hc[1]! - a[1]!) * uy + (hc[2]! - a[2]!) * uz) / uu;
        q = q < 0 ? 0 : q > 1 ? 1 : q;
        const dLine = Math.hypot(hc[0]! - a[0]! - q * ux, hc[1]! - a[1]! - q * uy, hc[2]! - a[2]! - q * uz);
        d = k === total - 1 ? Math.max(dLine, d) : dLine;
      }
      if (d > after) after = d;
    }
  }
  world.dispose();
  return { reached: tr.map((x) => (x >= 0 ? (x - SETTLE) * DT : Infinity)), held: held.map((x) => (tot ? x / tot : 0)), overlap, balanceLost, afterRelease: after, top };
}

describe('armReach: two hands stacked on one wound (real physics)', () => {
  for (const [site, seed, releaseTop] of [['chest_center', 1, true], ['chest_center', 2, false], ['abdomen', 1, true], ['abdomen', 2, false]] as const) {
    it(`${site} seed ${seed}: both reach and hold, no overlap, ${releaseTop ? 'top' : 'bottom'} released, the other holds`, async () => {
      const r = await stackRun(site, seed, releaseTop);
      expect(r.top).toBeGreaterThanOrEqual(0);
      for (const t of r.reached) expect(t).toBeLessThanOrEqual(1.5);
      for (const h of r.held) expect(h).toBeGreaterThanOrEqual(0.9);
      expect(r.overlap).toBeLessThanOrEqual(0.002);
      expect(r.balanceLost).toBe(0);
      expect(r.afterRelease).toBeLessThanOrEqual(0.02);
    }, 60000);
  }
});
