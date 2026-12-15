/**
 * The four-segment spine variant (21 parts, src/rig/variants.ts) on the real world (Jolt): it stands on bodyBalanceB
 * through a chest push, and a chest shot gets the two-hand stacked hold the 19-part body gets. The full judges run
 * with RAGDOM_SPINE=4 (phase2:decide --spine 4, phase3/phase4/locomotion reports with the variable set).
 */
import { describe, expect, it } from 'vitest';
import { createWorld } from '../../../src/world/index.js';
import type { Character, World } from '../../../src/world/types.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import { armsCounterbalance, PRIORITY } from '../../../src/behaviours/index.js';
import { InjuryDirector, type InjuryEvent } from '../../../src/behaviours/library/injury/index.js';
import { flatTerrain } from '../../../src/harness/scenarios/terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../../../src/harness/scenarios/terrainSpawn.js';
import { applyTrunkImpulse, createHumanoid } from '../../../src/rig/variants.js';

const S4 = createHumanoid({ spineSegments: 4 });

async function standing(seed: number, arms = false): Promise<{ world: World; c: Character }> {
  const world = await createWorld({ seed });
  const c = spawnOnTerrain(world, flatTerrain(world), { heading: 0, definition: S4 });
  c.behaviours.start(bodyBalanceB);
  if (arms) c.behaviours.start(armsCounterbalance, { style: 'natural' } as never, { priority: PRIORITY.upperBody });
  holdSpawnPose(c);
  return { world, c };
}

describe('spine4 variant (real world)', () => {
  it('stands 6 s on bodyBalanceB and recovers a 40 N·s chest push from the front', async () => {
    const { world, c } = await standing(1);
    expect(c.rig.partCount).toBe(21);
    let lost = false, minHead = Infinity;
    const head = 13 * c.rig.head;
    for (let k = 0; k < 360; k++) {
      if (k === 120) applyTrunkImpulse(c, 'spine_upper', [0, 0, -40]);
      world.step();
      for (const e of c.behaviours.events) if (e.type === 'balanceLost') lost = true;
      minHead = Math.min(minHead, c.sensors.states[head + 1]!);
    }
    expect(lost).toBe(false);
    expect(minHead).toBeGreaterThan(1.4);
    // upright and nearly still at the end, the four trunk bodies stacked (lumbar below thoracic below chest)
    const st = c.sensors.states, y = (n: string): number => st[13 * c.rig.partIndex(n) + 1]!;
    expect(y('spine_lumbar')).toBeLessThan(y('spine_lower'));
    expect(y('spine_lower')).toBeLessThan(y('spine_thoracic'));
    expect(y('spine_thoracic')).toBeLessThan(y('spine_upper'));
    expect(Math.hypot(c.sensors.comVel[0]!, c.sensors.comVel[2]!)).toBeLessThan(0.15);
  }, 60_000);

  it('a heavy chest shot: both hands go to the wound stacked and hold it', async () => {
    const { world, c } = await standing(2, true);
    const d = new InjuryDirector(c);
    for (let k = 0; k < 60; k++) { world.step(); d.update(); }
    const w = d.applyHit({ part: 'spine_upper', direction: [0, 0, -1], impulse: 25, kind: 'bullet', damage: 0.6 });
    expect(w.zone).toBe('chest');
    const types: string[] = d.events.map((e: InjuryEvent) => e.type);
    const hands: string[] = [];
    let held = 0, near = 0;
    const wp = new Float64Array(3);
    for (let k = 0; k < 300; k++) {
      world.step(); d.update();
      for (const e of d.events) { types.push(e.type); if (e.type === 'hand') hands.push(`${e.hand}:${e.state}`); }
      if (k < 180) continue;
      if (d.heldWound === w.id) held++;
      const p = d.woundWorldPoint(w, wp), st = c.sensors.states;
      let m = Infinity;
      for (const hand of ['hand_l', 'hand_r']) {
        const hi = 13 * c.rig.partIndex(hand);
        m = Math.min(m, Math.hypot(st[hi]! - p[0]!, st[hi + 1]! - p[1]!, st[hi + 2]! - p[2]!));
      }
      if (m < 0.12) near++;
    }
    expect(types.slice(0, 2)).toEqual(['hit', 'wound']);
    expect(hands, hands.join(',')).toContain('both:start');
    expect(held).toBe(120);
    expect(near).toBeGreaterThan(100);
    d.dispose();
  }, 60_000);
});
