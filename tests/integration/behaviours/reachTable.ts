/**
 * armReach to named body sites on the real world (Jolt), for every site × hand ×
 * posture: the measurement behind the reach table (upperBody.real.test.ts and
 * scripts/upperbody-report.ts).
 *
 * The 220-cell table's five postures: standing (pelvis pinned upright at 1.3 m: the feet hang
 * about 0.3 m above the floor, so the legs bear no weight), supine / prone / side (the whole
 * character turned rigidly, then the pelvis pinned 1 m up; side = lying on the RIGHT side, the
 * left side up), and ground (supine, not pinned, body relaxed by `relax`). NOTE: these worlds
 * have no floor (as since the first measurement), so 'ground' is a relaxed, unpinned body
 * floating free (falling with the whole world), not one lying on a floor.
 * Extra postures (not in the 220 cells): 'standing-balanced' (standing on a floor, balanced
 * by bodyBalanceB, armReach starting after a settle; balance metrics recorded), 'floor'
 * (supine, relaxed, lying on a real floor: the back, kidneys and the backs of the hips and
 * thighs are pressed against it) and 'side-left' (the mirror of 'side': lying on the left side).
 * The characters that need a floor get their own floor slab (the others stay in free space).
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
import { bodyBalanceB } from '../../../src/behaviours/library/index.js';
import { partPointToWorld, partRestDirToWorld, worldToPartRest } from '../../../src/behaviours/bodyFrame.js';
import { projectToSurface, siteFor, surfaceDistance } from '../../../src/behaviours/bodySurface.js';
import { fingerPadOffset, handContactPoint, palmNormal } from '../../../src/behaviours/ik/arm.js';
import { PELVIS_REST_Y, readStates } from './helpers.js';

export type Posture = 'standing' | 'supine' | 'prone' | 'side' | 'ground' | 'standing-balanced' | 'floor' | 'side-left';
/** The five postures of the 220-cell table. */
export const POSTURES: readonly Posture[] = ['standing', 'supine', 'prone', 'side', 'ground'];
/** Standing on the floor, balanced by bodyBalanceB (it owns the legs), armReach on top. */
export const BALANCED: Posture = 'standing-balanced';
/** Seconds bodyBalanceB settles before armReach starts in the balanced posture. */
export const BALANCE_SETTLE = 1.5;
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

/** The mirror image of a site / hand / posture (left ↔ right). */
export function mirrorSite(site: string): string {
  return site.endsWith('_l') ? site.slice(0, -2) + '_r' : site.endsWith('_r') ? site.slice(0, -2) + '_l' : site;
}
export function mirrorHand(hand: Hand): Hand {
  return hand === 'left' ? 'right' : hand === 'right' ? 'left' : 'auto';
}
export function mirrorPosture(p: Posture): Posture {
  return p === 'side' ? 'side-left' : p === 'side-left' ? 'side' : p;
}
/**
 * Mirror pairs among rows: for every row, the row of the mirrored site, hand and posture, and the
 * distance (m) between the two hands' end points, one mirrored ((−x, y, z) in the rest frame).
 * Each pair once; self-mirror rows (a central site reached with 'auto') are skipped.
 */
export function mirrorPairs(rows: readonly ReachRow[]): { a: ReachRow; b: ReachRow; d: number }[] {
  const key = (s: string, h: Hand, p: Posture): string => s + '|' + h + '|' + p;
  const m = new Map(rows.map((r) => [key(r.site, r.hand, r.posture), r]));
  const out: { a: ReachRow; b: ReachRow; d: number }[] = [];
  for (const a of rows) {
    const kb = key(mirrorSite(a.site), mirrorHand(a.hand), mirrorPosture(a.posture));
    if (kb === key(a.site, a.hand, a.posture) || kb < key(a.site, a.hand, a.posture)) continue;
    const b = m.get(kb);
    if (!b) continue;
    const d = Math.hypot(a.handRest[0] + b.handRest[0], a.handRest[1] - b.handRest[1], a.handRest[2] - b.handRest[2]);
    out.push({ a, b, d });
  }
  return out;
}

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
  /** Seconds the hand had been more than 2 cm off its contact point when the run ended (0 when within). */
  offFor: number;
  /** Balanced posture only (else 0 / false): bodyBalanceB steps, balanceLost, the smallest
   *  stability margin (m), the largest capture-point excursion from where it was when the
   *  reach started (m), and the largest trunk (chest) lean from vertical (deg). */
  steps: number; balanceLost: boolean; minMargin: number; cpExcursion: number; trunkLeanDeg: number;
  /** The hand's contact point at the end in the target part's rest frame (the shared rest-model
   *  coordinates, x = the body's left): mirrored cases end at (−x, y, z) of each other. */
  handRest: [number, number, number];
  /** Peak relative angular speed (deg/s) of the shoulders / elbows over the run (both arms). */
  peakShoulder: number; peakElbow: number;
  /** With releaseSeconds: after the reach, params.release; peak hand speed relative to the chest (m/s, either hand) and joint speeds (°/s)
   *  while the arm is let go, and the seconds until armReach finished (NaN = not within releaseSeconds). */
  relHandSpeed: number; relShoulder: number; relElbow: number; relTime: number;
  /** Hand speed relative to the chest (m/s, either hand) when the release starts acting: after the update that
   *  takes the request (it still outputs the reach's commands, the frame the release eases from). */
  relStartSpeed: number;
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
  if (posture === BALANCED) {
    const ch = world.spawnCharacter({ position: [x, 0, 0] });
    ch.behaviours.start(bodyBalanceB, {} as never, { priority: PRIORITY.balance });
    return ch;
  }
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
  else if (posture === 'side-left') placeRigid(world, ch, rotQ(Z, -Math.PI / 2), [x, 1.0, 0]); // the mirror of side
  else placeRigid(world, ch, rotQ(X, -Math.PI / 2), [x, 0.13, 0]); // ground / floor: supine, unpinned
  if (posture !== 'ground' && posture !== 'floor') ch.setPinned('pelvis', true);
  return ch;
}

interface Run { handle?: { setParams?(p: never): void }; row?: ReachRow; ch: Character; site: string; hand: Hand; posture: Posture; used: 'left' | 'right'; tIn: number; tOff: number; time: number; events: string[]; assist: ReachRow['assist']; peakShoulder: number; peakElbow: number;
  started: boolean; steps: number; balanceLost: boolean; minMargin: number; cpExcursion: number; trunkLeanDeg: number; cp0: number[] }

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
  /** Base solver velocity iterations per substep of these worlds (a host configuring fewer than the
   *  default); behaviours may still request more (ControlFrame.minVelocityIterations). */
  velIters?: number;
  /** After the reach (seconds), release it (params.release) and measure it for this long (0 = no release). */
  releaseSeconds?: number;
  /** Run only cases [from, to) of the full case list (batches still start at `from`): reproduces one batch of a larger table. */
  slice?: readonly [number, number];
}): Promise<ReachRow[]> {
  const postures = opts.postures ?? POSTURES, sites = opts.sites ?? TABLE_SITES, seconds = opts.seconds ?? 4;
  const cases: { site: string; hand: Hand; posture: Posture }[] = [];
  for (const posture of postures) for (const site of sites) for (const hand of (opts.hands ?? handsFor)(site)) cases.push({ site, hand, posture });
  if (opts.slice) cases.splice(0, cases.length, ...cases.slice(opts.slice[0], opts.slice[1]));
  const rows: ReachRow[] = [];
  const batch = opts.batch ?? 48;
  const SP = new Float64Array(3), SN = new Float64Array(3), sw = new Float64Array(3), nw = new Float64Array(3);
  const hp = new Float64Array(3), pn = new Float64Array(3), sd = new Float64Array(4), hr = new Float64Array(3);
  for (let b0 = 0; b0 < cases.length; b0 += batch) {
    const world = await createWorld({ seed: opts.seed ?? 21 });
    if (opts.velIters) world.backend.setVelocityIterations?.(opts.velIters);
    const runs: Run[] = cases.slice(b0, b0 + batch).map((c, i) => {
      // a floor slab under the characters that stand or lie on a floor (2.8 m wide: the 3 m
      // spacing keeps the others clear of it)
      if (c.posture === BALANCED || c.posture === 'floor') world.addStatic({ name: 'floor', shape: { kind: 'box', halfExtents: [1.4, 0.5, 1.4] }, position: [3 * i, -0.5, 0], friction: 1 });
      const ch = spawnPosture(world, c.posture, 3 * i);
      if (c.posture === 'ground' || c.posture === 'floor') ch.behaviours.start(relax, { relaxation: 0.6, persist: true }, { priority: PRIORITY.idle });
      return { ch, ...c, used: 'left', tIn: 0, tOff: 0, time: NaN, events: [], assist: null, peakShoulder: 0, peakElbow: 0, started: false, steps: 0, balanceLost: false, minMargin: 0, cpExcursion: 0, trunkLeanDeg: 0, cp0: [0, 0] };
    });
    const startReach = (r: Run): void => {
      r.started = true;
      r.handle = r.ch.behaviours.start(armReach, { target: 'part', site: r.site, hand: r.hand, ...(opts.params ?? {}) } as never, { fadeIn: 0.1, priority: PRIORITY.upperBodyHigh });
      const f = r.ch.sensors;
      r.cp0 = [f.capturePoint[0]!, f.capturePoint[2]!];
      r.minMargin = f.stabilityMargin;
    };
    const settle = runs.some((r) => r.posture === BALANCED) ? Math.round(BALANCE_SETTLE / STEP) : 0;
    for (const r of runs) if (r.posture !== BALANCED) startReach(r);
    const chestIdx = runs.length ? runs[0]!.ch.rig.partIndex('spine_upper') : -1;
    const steps = Math.round(seconds / STEP), relSteps = Math.round((opts.releaseSeconds ?? 0) / STEP);
    const handL = runs.length ? runs[0]!.ch.rig.partIndex('hand_l') : -1, handR = runs.length ? runs[0]!.ch.rig.partIndex('hand_r') : -1;
    for (let k0 = 0; k0 < settle + steps + relSteps; k0++) {
      world.step();
      if (k0 === settle - 1) for (const r of runs) if (!r.started) startReach(r);
      for (const r of runs) {
        // steps since this run's reach started: the balanced ones after the settle, the others at 0
        const k = r.posture === BALANCED ? k0 - settle : k0;
        if (r.posture === BALANCED && r.started) {
          for (const e of r.ch.behaviours.events) {
            if (e.behaviour !== 'bodyBalanceB') continue;
            if (e.type === 'step') r.steps++;
            if (e.type === 'balanceLost') r.balanceLost = true;
          }
          const f = r.ch.sensors, st = f.states, c = 13 * chestIdx;
          r.minMargin = Math.min(r.minMargin, f.stabilityMargin);
          r.cpExcursion = Math.max(r.cpExcursion, Math.hypot(f.capturePoint[0]! - r.cp0[0]!, f.capturePoint[2]! - r.cp0[1]!));
          // chest up axis (rotate +Y by the chest quaternion) vs world up
          const qx = st[c + 3]!, qy = st[c + 4]!, qz = st[c + 5]!, qw = st[c + 6]!;
          const upY = 1 - 2 * (qx * qx + qz * qz);
          r.trunkLeanDeg = Math.max(r.trunkLeanDeg, Math.acos(Math.max(-1, Math.min(1, upY))) * 180 / Math.PI);
        }
        if (r.started && k >= steps && r.row) {
          // release phase
          if (k === steps) r.handle!.setParams?.({ release: true } as never);
          const row = r.row, st = r.ch.sensors.states, rg = r.ch.rig;
          const c = 13 * chestIdx; // relative to the chest (the 'ground' bodies are falling)
          // the release starts in the next update, which still outputs the reach's commands (they are what it
          // eases from): its first own commands act from the step after, so the speed at the start is taken here
          if (k === steps + 1) for (const p of [handL, handR]) row.relStartSpeed = Math.max(row.relStartSpeed, Math.hypot(st[13 * p + 7]! - st[c + 7]!, st[13 * p + 8]! - st[c + 8]!, st[13 * p + 9]! - st[c + 9]!));
          for (const p of [handL, handR]) row.relHandSpeed = Math.max(row.relHandSpeed, Math.hypot(st[13 * p + 7]! - st[c + 7]!, st[13 * p + 8]! - st[c + 8]!, st[13 * p + 9]! - st[c + 9]!));
          row.relShoulder = Math.max(row.relShoulder, jointSpeed(r.ch, rg.jointIndex('shoulder_l')), jointSpeed(r.ch, rg.jointIndex('shoulder_r')));
          row.relElbow = Math.max(row.relElbow, jointSpeed(r.ch, rg.jointIndex('elbow_l')), jointSpeed(r.ch, rg.jointIndex('elbow_r')));
          for (const e of r.ch.behaviours.events) if (e.behaviour === 'armReach' && e.type === 'finished' && Number.isNaN(row.relTime)) row.relTime = (k - steps + 1) * STEP;
          continue;
        }
        if (!r.started || k < 0 || k >= steps) continue;
        for (const e of r.ch.behaviours.events) {
          if (e.behaviour !== 'armReach') continue;
          if (e.type === 'reached' || e.type === 'unreachable' || e.type === 'assistNeeded' || e.type === 'lost') r.events.push(`${e.type}@${(k * STEP).toFixed(2)}`);
          if (e.type === 'error') r.events.push(`error@${(k * STEP).toFixed(2)}: ${(e.data as { message: string }).message}`);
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
        if (m.dist < 0.02) { r.tIn += STEP; r.tOff = 0; if (r.tIn >= 0.1 && Number.isNaN(r.time)) r.time = (k + 1) * STEP - 0.1; } else { r.tIn = 0; r.tOff += STEP; }
        if (k === steps - 1) finish(r, m);
      }
    }
    world.dispose();
  }
  return rows;

  function finish(r: Run, m: { dist: number; palm: number; contact: boolean; handRest: [number, number, number] }): void {
      rows.push({ site: r.site, hand: r.hand, posture: r.posture, used: r.used, dist: m.dist, palm: m.palm, contact: m.contact, time: r.time, events: r.events, assist: r.assist, maxLimitViolationDeg: r.ch.diagnostics().maxLimitViolationDeg, offFor: r.tOff, steps: r.steps, balanceLost: r.balanceLost, minMargin: r.posture === BALANCED ? r.minMargin : 0, cpExcursion: r.cpExcursion, trunkLeanDeg: r.trunkLeanDeg, peakShoulder: r.peakShoulder, peakElbow: r.peakElbow, handRest: m.handRest, relHandSpeed: 0, relShoulder: 0, relElbow: 0, relTime: NaN, relStartSpeed: 0 });
      r.row = rows[rows.length - 1];
  }

  function measure(r: Run): { dist: number; palm: number; contact: boolean; handRest: [number, number, number] } {
    const ch = r.ch, rig = ch.rig, st = ch.sensors.states;
    const site = siteFor(rig, r.site)!; // today's rig: BODY_SITES[r.site]; spine4 variant: the remapped site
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
    worldToPartRest(rig, st, part, hp, hr);
    return { dist, palm, contact: sd[0]! - HAND_R <= 0.01, handRest: [hr[0]!, hr[1]!, hr[2]!] };
  }
}
