/**
 * armReach to named body sites on the real world (Jolt), for every site × hand ×
 * posture: the measurement behind the reach table (upperBody.real.test.ts and
 * scripts/upperbody-report.ts).
 *
 * Postures: standing (pelvis pinned upright at 1.3 m: the feet hang about 0.3 m above the
 * floor, so the legs bear no weight), supine / prone / side (the whole
 * character turned rigidly, then the pelvis pinned 1 m above the ground), and
 * ground (lying supine on the ground, not pinned, body relaxed by `relax`).
 * Metrics at the end of the run, from the measured part states:
 *  - dist: the hand's contact point (palm centre, or finger pads for sites touched with the
 *    fingers: BodySite.contact) to the contact centre (surface point + hand radius × normal);
 *  - palm: palm point (hand centre + hand radius along the palm normal) to the surface point;
 *  - contact: the hand's sphere touches the target part (surface gap ≤ 1 cm);
 *  - time: first time the hand stayed within 2 cm of the contact centre for 0.1 s;
 *  - events: reached / unreachable / assistNeeded (with the hip / knee flexion it suggests).
 */
import { createWorld } from '../../../src/world/index.js';
import type { Character, World } from '../../../src/world/types.js';
import { armReach, BODY_SITES, PRIORITY, relax } from '../../../src/behaviours/index.js';
import { partPointToWorld, partRestDirToWorld } from '../../../src/behaviours/bodyFrame.js';
import { projectToSurface, surfaceDistance } from '../../../src/behaviours/bodySurface.js';
import { fingerPadOffset, handContactPoint, palmNormal } from '../../../src/behaviours/ik/arm.js';
import { PELVIS_REST_Y, readStates } from './helpers.js';

export type Posture = 'standing' | 'supine' | 'prone' | 'side' | 'ground';
export const POSTURES: readonly Posture[] = ['standing', 'supine', 'prone', 'side', 'ground'];
export type Hand = 'left' | 'right' | 'auto';

const HAND_R = 0.035;
const STEP = 1 / 60;

/** Sites of the reach table (BODY_SITES names). */
export const TABLE_SITES: readonly string[] = [
  'head_front', 'head_side_l', 'head_side_r', 'head_top', 'head_back', 'face', 'throat', 'neck_side_l', 'neck_side_r',
  'chest_center', 'chest_l', 'chest_r', 'shoulder_l', 'shoulder_r',
  'upperarm_l', 'upperarm_r', 'elbow_l', 'elbow_r', 'forearm_l', 'forearm_r', 'hand_l', 'hand_r',
  'abdomen', 'flank_l', 'flank_r', 'lower_back', 'kidney_l', 'kidney_r',
  'pelvis_front', 'hip_l', 'hip_r', 'groin',
  'thigh_front_l', 'thigh_front_r', 'thigh_outer_l', 'thigh_outer_r', 'thigh_inner_l', 'thigh_inner_r',
  'knee_l', 'knee_r', 'shin_l', 'shin_r', 'foot_l', 'foot_r',
];

/** Hands that can anatomically reach a site: not the hand of the arm the site is on. */
export function handsFor(site: string): Hand[] {
  const s = BODY_SITES[site]!;
  if (s.part.endsWith('_l') && /upperarm|forearm|hand/.test(s.part)) return ['right'];
  if (s.part.endsWith('_r') && /upperarm|forearm|hand/.test(s.part)) return ['left'];
  return ['left', 'right'];
}

export interface ReachRow {
  site: string; hand: Hand; posture: Posture; used: 'left' | 'right';
  dist: number; palm: number; contact: boolean; time: number;
  events: string[]; assist: { hipFlexion: number; kneeFlexion: number; residual: number } | null;
  maxLimitViolationDeg: number;
  /** Peak relative angular speed (deg/s) of the shoulders / elbows over the run (both arms). */
  peakShoulder: number; peakElbow: number;
}

function rotQ(axis: [number, number, number], ang: number): [number, number, number, number] {
  const s = Math.sin(ang / 2);
  return [axis[0] * s, axis[1] * s, axis[2] * s, Math.cos(ang / 2)];
}
function qmul(a: number[], b: number[]): [number, number, number, number] {
  return [
    a[3]! * b[0]! + a[0]! * b[3]! + a[1]! * b[2]! - a[2]! * b[1]!,
    a[3]! * b[1]! - a[0]! * b[2]! + a[1]! * b[3]! + a[2]! * b[0]!,
    a[3]! * b[2]! + a[0]! * b[1]! - a[1]! * b[0]! + a[2]! * b[3]!,
    a[3]! * b[3]! - a[0]! * b[0]! - a[1]! * b[1]! - a[2]! * b[2]!,
  ];
}
function qrot(q: number[], v: number[]): [number, number, number] {
  const r = qmul(qmul(q, [v[0]!, v[1]!, v[2]!, 0]), [-q[0]!, -q[1]!, -q[2]!, q[3]!]);
  return [r[0], r[1], r[2]];
}

/** Turn a freshly spawned character rigidly by q about its pelvis, moving the pelvis to `to`. */
export function placeRigid(world: World, ch: Character, q: [number, number, number, number], to: [number, number, number]): void {
  const st = readStates(world, ch);
  const p = ch.rig.partIndex('pelvis');
  const pv = [st[13 * p]!, st[13 * p + 1]!, st[13 * p + 2]!];
  for (let i = 0; i < ch.rig.partCount; i++) {
    const s = 13 * i;
    const d = qrot(q, [st[s]! - pv[0]!, st[s + 1]! - pv[1]!, st[s + 2]! - pv[2]!]);
    const r = qmul(q, [st[s + 3]!, st[s + 4]!, st[s + 5]!, st[s + 6]!]);
    world.backend.setBodyPose(ch.bodies[i]!, [to[0] + d[0], to[1] + d[1], to[2] + d[2]], r);
    world.backend.setBodyVelocity(ch.bodies[i]!, [0, 0, 0], [0, 0, 0]);
  }
}

/**
 * Best hand per site × posture: the row with the smallest distance among those within 2 cm and
 * in contact (else the smallest distance). Keys 'site|posture'.
 */
export function bestHand(rows: readonly ReachRow[]): Map<string, ReachRow> {
  const m = new Map<string, ReachRow>();
  const ok = (r: ReachRow): boolean => r.dist <= 0.02 && r.contact;
  for (const r of rows) {
    const k = r.site + '|' + r.posture, b = m.get(k);
    if (!b || (ok(r) && !ok(b)) || (ok(r) === ok(b) && r.dist < b.dist)) m.set(k, r);
  }
  return m;
}

/** Spawn a character in a posture at x (along the world X axis, 3 m apart). */
export function spawnPosture(world: World, posture: Posture, x: number): Character {
  if (posture === 'standing') {
    const ch = world.spawnCharacter({ position: [x, 1.3 - PELVIS_REST_Y, 0] });
    ch.setPinned('pelvis', true);
    return ch;
  }
  const ch = world.spawnCharacter({ position: [x, 0, 0] });
  const X: [number, number, number] = [1, 0, 0], Z: [number, number, number] = [0, 0, 1];
  if (posture === 'supine') placeRigid(world, ch, rotQ(X, -Math.PI / 2), [x, 1.0, 0]);
  else if (posture === 'prone') placeRigid(world, ch, rotQ(X, Math.PI / 2), [x, 1.0, 0]);
  else if (posture === 'side') placeRigid(world, ch, rotQ(Z, Math.PI / 2), [x, 1.0, 0]); // lying on the right side
  else placeRigid(world, ch, rotQ(X, -Math.PI / 2), [x, 0.13, 0]); // ground: supine on the floor
  if (posture !== 'ground') ch.setPinned('pelvis', true);
  return ch;
}

interface Run { ch: Character; site: string; hand: Hand; posture: Posture; used: 'left' | 'right'; tIn: number; time: number; events: string[]; assist: ReachRow['assist']; peakShoulder: number; peakElbow: number }

/** Relative angular speed (deg/s) of joint j: |ω_child − ω_parent| (state stride 13, ω at 10..12). */
function jointSpeed(ch: Character, j: number): number {
  const st = ch.sensors.states, c = ch.rig.jointChild[j]!, p = ch.rig.partParent[c]!;
  return Math.hypot(st[13 * c + 10]! - st[13 * p + 10]!, st[13 * c + 11]! - st[13 * p + 11]!, st[13 * c + 12]! - st[13 * p + 12]!) * (180 / Math.PI);
}

/**
 * Run the table. `batch` characters share one world (the backend caps the body count).
 * Calls onRow for every finished case.
 */
export async function runReachTable(opts: {
  postures?: readonly Posture[]; sites?: readonly string[]; seconds?: number; seed?: number; batch?: number;
  hands?: (site: string) => Hand[]; params?: Record<string, unknown>;
}): Promise<ReachRow[]> {
  const postures = opts.postures ?? POSTURES, sites = opts.sites ?? TABLE_SITES, seconds = opts.seconds ?? 4;
  const cases: { site: string; hand: Hand; posture: Posture }[] = [];
  for (const posture of postures) for (const site of sites) for (const hand of (opts.hands ?? handsFor)(site)) cases.push({ site, hand, posture });
  const rows: ReachRow[] = [];
  const batch = opts.batch ?? 48;
  const SP = new Float64Array(3), SN = new Float64Array(3), sw = new Float64Array(3), nw = new Float64Array(3);
  const hp = new Float64Array(3), pn = new Float64Array(3), sd = new Float64Array(4);
  for (let b0 = 0; b0 < cases.length; b0 += batch) {
    const world = await createWorld({ seed: opts.seed ?? 21 });
    const runs: Run[] = cases.slice(b0, b0 + batch).map((c, i) => {
      const ch = spawnPosture(world, c.posture, 3 * i);
      if (c.posture === 'ground') ch.behaviours.start(relax, { relaxation: 0.6, persist: true }, { priority: PRIORITY.idle });
      ch.behaviours.start(armReach, { target: 'part', site: c.site, hand: c.hand, ...(opts.params ?? {}) } as never, { fadeIn: 0.1, priority: PRIORITY.upperBodyHigh });
      return { ch, ...c, used: 'left', tIn: 0, time: NaN, events: [], assist: null, peakShoulder: 0, peakElbow: 0 };
    });
    // let a lying body settle a moment before measuring the first-arrival time
    const steps = Math.round(seconds / STEP);
    for (let k = 0; k < steps; k++) {
      world.step();
      for (const r of runs) {
        for (const e of r.ch.behaviours.events) {
          if (e.behaviour !== 'armReach') continue;
          if (e.type === 'reached' || e.type === 'unreachable' || e.type === 'assistNeeded' || e.type === 'lost') r.events.push(`${e.type}@${(k * STEP).toFixed(2)}`);
          if (e.type === 'assistNeeded') {
            const d = e.data as { hipFlexion: number; kneeFlexion: number; residual: number };
            r.assist = { hipFlexion: d.hipFlexion, kneeFlexion: d.kneeFlexion, residual: d.residual };
          }
          if ((e.type === 'reached' || e.type === 'unreachable') && e.data && typeof e.data.hand === 'string') r.used = e.data.hand as 'left' | 'right';
        }
        if (r.hand !== 'auto') r.used = r.hand;
        const rg = r.ch.rig;
        r.peakShoulder = Math.max(r.peakShoulder, jointSpeed(r.ch, rg.jointIndex('shoulder_l')), jointSpeed(r.ch, rg.jointIndex('shoulder_r')));
        r.peakElbow = Math.max(r.peakElbow, jointSpeed(r.ch, rg.jointIndex('elbow_l')), jointSpeed(r.ch, rg.jointIndex('elbow_r')));
        const m = measure(r);
        if (m.dist < 0.02) { r.tIn += STEP; if (r.tIn >= 0.1 && Number.isNaN(r.time)) r.time = (k + 1) * STEP - 0.1; } else r.tIn = 0;
      }
    }
    for (const r of runs) {
      const m = measure(r);
      rows.push({ site: r.site, hand: r.hand, posture: r.posture, used: r.used, dist: m.dist, palm: m.palm, contact: m.contact, time: r.time, events: r.events, assist: r.assist, maxLimitViolationDeg: r.ch.diagnostics().maxLimitViolationDeg, peakShoulder: r.peakShoulder, peakElbow: r.peakElbow });
    }
    world.dispose();
  }
  return rows;

  function measure(r: Run): { dist: number; palm: number; contact: boolean } {
    const ch = r.ch, rig = ch.rig, st = ch.sensors.states;
    const site = BODY_SITES[r.site]!;
    const part = rig.partIndex(site.part);
    projectToSurface(rig, part, site.offset, SP, SN);
    partPointToWorld(rig, st, part, SP, sw);
    partRestDirToWorld(rig, st, part, SN, nw);
    // the hand's contact point: palm centre, or the finger pads for a site touched with the fingers
    handContactPoint(rig, r.used, st, site.contact === 'fingers' ? fingerPadOffset(rig, r.used) : 0, hp);
    const cx = sw[0]! + HAND_R * nw[0]!, cy = sw[1]! + HAND_R * nw[1]!, cz = sw[2]! + HAND_R * nw[2]!;
    const dist = Math.hypot(hp[0]! - cx, hp[1]! - cy, hp[2]! - cz);
    palmNormal(rig, r.used, st, pn);
    const palm = Math.hypot(hp[0]! + HAND_R * pn[0]! - sw[0]!, hp[1]! + HAND_R * pn[1]! - sw[1]!, hp[2]! + HAND_R * pn[2]! - sw[2]!);
    surfaceDistance(rig, st, part, hp, sd);
    return { dist, palm, contact: sd[0]! - HAND_R <= 0.01 };
  }
}
