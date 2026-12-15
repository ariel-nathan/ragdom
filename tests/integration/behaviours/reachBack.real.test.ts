/**
 * armReach behind the back, against what a person can do (armReach.ts BACK_MID, BACK_EXT; real physics).
 *
 * A person gets a palm onto the lower back, the kidneys and the buttocks from below, onto the nape over the shoulder; not
 * between the shoulder blades or up the mid-thoracic spine (from below the palm stops about T11, the thumb a little
 * higher). Points up there are declared out of reach at once ('unreachable', outOfReach) and not reached; the hand goes
 * to the nearest point a person gets to toward them. Reachable points are still reached. Either way no arm segment is
 * pushed into the trunk and no arm joint is taken past its limit.
 */
import { describe, expect, it } from 'vitest';
import { createWorld } from '../../../src/world/index.js';
import type { Character } from '../../../src/world/types.js';
import { armReach, PRIORITY } from '../../../src/behaviours/index.js';
import { partPointToWorld, partRestDirToWorld } from '../../../src/behaviours/bodyFrame.js';
import { BODY_SITES, projectToSurface, surfaceDistance } from '../../../src/behaviours/bodySurface.js';
import { handContactPoint } from '../../../src/behaviours/ik/arm.js';
import { createLimitFrames, limitViolation } from '../../../src/rig/limits.js';
import { spawnPosture, type Posture } from './reachTable.js';
import { HUMANOID } from '../../../src/rig/humanoid.js';
import { report } from './helpers.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import { InjuryDirector } from '../../../src/behaviours/library/injury/index.js';
import { flatTerrain } from '../../../src/harness/scenarios/terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../../../src/harness/scenarios/terrainSpawn.js';

const STEP = 1 / 60, HAND_R = 0.035, SECONDS = 4;
type Side = 'left' | 'right';
interface Target { name: string; part: string; offset: [number, number, number] }
const site = (s: string): Target => ({ name: s, part: BODY_SITES[s]!.part, offset: [...BODY_SITES[s]!.offset] as [number, number, number] });
/** A point on the back face of the trunk at rest height y (m; the shoulder joints are at 1.45, the lumbar joint at 1.07):
 *  on whichever trunk segment holds that height. */
const back = (name: string, x: number, y: number): Target => {
  for (const p of HUMANOID.parts) {
    if ((p.region !== 'spine' && p.region !== 'pelvis') || p.shape.kind !== 'box') continue;
    const c = p.position[1], h = p.shape.halfExtents[1];
    if (y >= c - h && y <= c + h) return { name, part: p.name, offset: [x, y - c, -p.shape.halfExtents[2]] };
  }
  throw new Error(`no trunk segment at y ${y}`);
};

/** Between the shoulder blades and up the mid-thoracic spine: no palm gets there. */
const OUT: Target[] = [site('upper_back'), back('T4 midline', 0, 1.39), back('T6 midline', 0, 1.33), back('T5 shoulder blade', 0.05, 1.36)];
/** Lower back, kidneys, buttocks from below; the nape over the top. */
const IN: Target[] = [site('lower_back'), site('kidney_l'), site('kidney_r'), site('buttock_l'), site('neck_back'), back('L2 midline', 0, 1.10)];

interface Run {
  ch: Character; posture: Posture; t: Target; hand: Side;
  events: { type: string; t: number; outOfReach?: boolean }[];
  pen: number; penAt: string; limit: number; limitAt: string; dist: number;
}

async function runAll(postures: readonly Posture[], targets: readonly Target[]): Promise<Run[]> {
  const out: Run[] = [];
  const cases: { posture: Posture; t: Target; hand: Side }[] = [];
  for (const posture of postures) for (const t of targets) for (const hand of ['left', 'right'] as const) cases.push({ posture, t, hand });
  const BATCH = 12;
  for (let b0 = 0; b0 < cases.length; b0 += BATCH) {
    const world = await createWorld({ seed: 21 });
    const runs: Run[] = cases.slice(b0, b0 + BATCH).map((c, i) => ({ ch: spawnPosture(world, c.posture, 3 * i), ...c, events: [], pen: 0, penAt: '', limit: 0, limitAt: '', dist: 0 }));
    const rig = runs[0]!.ch.rig, frames = createLimitFrames(rig);
    const trunk: number[] = [];
    for (let p = 0; p < rig.partCount; p++) if (['pelvis', 'spine', 'neck', 'head'].includes(rig.partRegion[p]!)) trunk.push(p);
    for (const r of runs) {
      r.ch.behaviours.start(armReach, { target: 'part', part: r.t.part, x: r.t.offset[0], y: r.t.offset[1], z: r.t.offset[2], hand: r.hand } as never, { fadeIn: 0.1, priority: PRIORITY.upperBodyHigh });
    }
    const pt = new Float64Array(3), sd = new Float64Array(4), sp = new Float64Array(3), sn = new Float64Array(3), sw = new Float64Array(3), nw = new Float64Array(3), hp = new Float64Array(3);
    const steps = Math.round(SECONDS / STEP);
    for (let k = 0; k < steps; k++) {
      world.step();
      for (const r of runs) {
        for (const e of r.ch.behaviours.events) {
          if (e.behaviour !== 'armReach') continue;
          if (e.type === 'reached' || e.type === 'unreachable' || e.type === 'lost') r.events.push({ type: e.type, t: k * STEP, outOfReach: (e.data as { outOfReach?: boolean } | undefined)?.outOfReach });
        }
        if (k * STEP < 0.3) continue;
        const st = r.ch.sensors.states, s = r.hand === 'left' ? '_l' : '_r';
        // arm capsules against the trunk (the hand against the part it reaches for is its contact, not a penetration)
        for (const pn of ['upperarm', 'forearm', 'hand']) {
          const a = rig.partIndex(pn + s), sh = rig.def.parts[a]!.shape;
          if (sh.kind !== 'capsule') continue;
          for (let i = 0; i <= 8; i++) {
            const ly = -sh.halfHeight + (2 * sh.halfHeight * i) / 8;
            capsulePoint(st, a, ly, pt);
            for (const p of trunk) {
              if (pn === 'hand' && p === rig.partIndex(r.t.part)) continue;
              surfaceDistance(rig, st, p, pt, sd);
              const d = sh.radius - sd[0]!;
              if (d > r.pen) { r.pen = d; r.penAt = `${pn + s} in ${rig.partNames[p]} @${(k * STEP).toFixed(2)}`; }
            }
          }
        }
        // measured joint-limit violation of the reaching arm
        for (const jn of ['clavicle', 'shoulder', 'elbow', 'wrist']) {
          const j = rig.jointIndex(jn + s), c = rig.jointChild[j]!, p = rig.partParent[c]!;
          const v = limitViolation(frames[j]!, relRot(st, p, c)) * 180 / Math.PI;
          if (v > r.limit) { r.limit = v; r.limitAt = `${jn + s} @${(k * STEP).toFixed(2)}`; }
        }
        if (k === steps - 1) {
          // final distance of the hand's contact centre from the point as given (one hand radius off the surface)
          const part = rig.partIndex(r.t.part);
          projectToSurface(rig, part, r.t.offset, sp, sn);
          partPointToWorld(rig, st, part, sp, sw);
          partRestDirToWorld(rig, st, part, sn, nw);
          handContactPoint(rig, r.hand, st, 0, hp);
          r.dist = Math.hypot(hp[0]! - sw[0]! - HAND_R * nw[0]!, hp[1]! - sw[1]! - HAND_R * nw[1]!, hp[2]! - sw[2]! - HAND_R * nw[2]!);
        }
      }
    }
    world.dispose();
    out.push(...runs);
  }
  return out;
}

/** World point at height `ly` along capsule part `a`'s axis (its body-frame Y). */
function capsulePoint(st: ArrayLike<number>, a: number, ly: number, out: Float64Array): void {
  const o = 13 * a, x = st[o + 3]!, y = st[o + 4]!, z = st[o + 5]!, w = st[o + 6]!;
  const tx = -2 * z * ly, tz = 2 * x * ly, ty = 0;
  out[0] = st[o]! + w * tx + y * tz - z * ty;
  out[1] = st[o + 1]! + ly + z * tx - x * tz;
  out[2] = st[o + 2]! + w * tz + x * ty - y * tx;
}

/** Child rotation relative to its parent (world states, quaternions [x y z w] at offset 3). */
function relRot(st: ArrayLike<number>, p: number, c: number): number[] {
  const a = 13 * p, b = 13 * c;
  const px = -st[a + 3]!, py = -st[a + 4]!, pz = -st[a + 5]!, pw = st[a + 6]!;
  const cx = st[b + 3]!, cy = st[b + 4]!, cz = st[b + 5]!, cw = st[b + 6]!;
  return [pw * cx + px * cw + py * cz - pz * cy, pw * cy - px * cz + py * cw + pz * cx, pw * cz + px * cy - py * cx + pz * cw, pw * cw - px * cx - py * cy - pz * cz];
}

const show = (r: Run): string => `${r.posture} ${r.t.name} ${r.hand}: ${r.events.map((e) => `${e.type}${e.outOfReach ? '(oor)' : ''}@${e.t.toFixed(2)}`).join(',') || 'no event'}, end ${(100 * r.dist).toFixed(1)} cm, pen ${(100 * r.pen).toFixed(1)} cm (${r.penAt}), limit ${r.limit.toFixed(1)}° (${r.limitAt})`;

/** Deepest an arm segment may sink into the trunk (m; collision slop, the soft hand pressed against the skin beside the target part). */
const PEN_MAX = 0.025;
/** Most a measured arm joint may sit past its limit (deg; the soft physics limit under the hold). */
const LIMIT_MAX = 6;

describe('armReach behind the back (real physics)', () => {
  it('between the shoulder blades and up the mid-thoracic spine: out of reach at once, not reached, no arm in the trunk', async () => {
    const runs = await runAll(['standing', 'prone', 'supine'], OUT);
    const bad: string[] = [];
    report('\narmReach behind the back, out of reach:');
    for (const r of runs) {
      report('  ' + show(r));
      const first = r.events[0];
      const ok = !!first && first.type === 'unreachable' && first.outOfReach === true && first.t <= 0.1
        && !r.events.some((e) => e.type === 'reached') && r.dist > 0.05 && r.pen <= PEN_MAX && r.limit <= LIMIT_MAX;
      if (!ok) bad.push(show(r));
    }
    expect(bad).toEqual([]);
  }, 600_000);

  it('the lower back, the kidneys, a buttock, the nape: still reached, no arm in the trunk, joints within their limits', async () => {
    const runs = await runAll(['standing', 'prone', 'supine'], IN);
    const bad: string[] = [];
    report('\narmReach behind the back, reachable:');
    for (const r of runs) {
      report('  ' + show(r));
      const ok = r.events.some((e) => e.type === 'reached') && !r.events.some((e) => e.outOfReach) && r.dist < 0.03 && r.pen <= PEN_MAX && r.limit <= LIMIT_MAX;
      if (!ok) bad.push(show(r));
    }
    expect(bad).toEqual([]);
  }, 600_000);

  it('the injury director: a wound between the shoulder blades is out of reach (no pressure, not tried again, let go); one on the lower back is held', async () => {
    const run = async (part: string): Promise<{ hand: string[]; pressure: boolean; again: number }> => {
      const world = await createWorld({ seed: 5 });
      const c = spawnOnTerrain(world, flatTerrain(world), { heading: 0 });
      c.behaviours.start(bodyBalanceB);
      holdSpawnPose(c);
      const d = new InjuryDirector(c);
      for (let k = 0; k < 60; k++) { world.step(); d.update(); }
      // shot from behind: the entry wound on the middle of the back of the part
      const w = d.applyHit({ part, direction: [0, 0, 1], impulse: 6, kind: 'bullet', damage: 0.35, arterial: false, lethal: false });
      const hand: string[] = [];
      let pressure = false, again = 0, letGo = false;
      for (let k = 0; k < 600; k++) {
        world.step(); d.update();
        for (const e of d.events) {
          if (e.type === 'hand' && e.woundId === w.id) { hand.push(`${e.state}@${(k / 60).toFixed(2)}`); if (letGo && e.state === 'start') again++; if (e.state === 'letGo') letGo = true; }
          if (e.type === 'pressure' && e.woundId === w.id && e.on) pressure = true;
        }
      }
      d.dispose(); world.dispose();
      return { hand, pressure, again };
    };
    const upper = await run('spine_upper'), lower = await run('spine_lower');
    report(`\ninjury director, wound between the shoulder blades: ${upper.hand.join(',')}; pressure ${upper.pressure}`);
    report(`injury director, wound on the lower back: ${lower.hand.join(',')}; pressure ${lower.pressure}`);
    expect(upper.hand[0]).toMatch(/^start@/);
    expect(upper.hand.some((h) => h.startsWith('unreachable@')), upper.hand.join(',')).toBe(true);
    expect(upper.hand.some((h) => h.startsWith('letGo@')), upper.hand.join(',')).toBe(true);
    expect(upper.hand.filter((h) => h.startsWith('start@')).length, upper.hand.join(',')).toBe(1);
    expect(upper.pressure).toBe(false);
    expect(upper.again).toBe(0);
    expect(lower.hand.some((h) => h.startsWith('reached@')), lower.hand.join(',')).toBe(true);
    expect(lower.pressure).toBe(true);
  }, 120_000);
});
