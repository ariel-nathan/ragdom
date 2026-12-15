/**
 * Survey of armReach to the back of the trunk: named back sites and a grid of points across the upper, middle and lower
 * back, each hand, in several postures, on the real world (Jolt).
 *   npx tsx scripts/dev/reach-back-survey.ts [--postures standing,supine,...] [--seconds 4] [--out file.json] [--filter s]
 * Per case: the events, the hand's contact point to the contact centre at the end (cm) and contact, the arm's deepest
 * penetration into the trunk / head (cm, the reaching arm's three segments sampled along their axes; the hand against
 * the part it presses on is listed apart), the largest measured joint-limit violation of the reaching arm (deg, the
 * physics limit model), the shoulder's box parameters at the end against their bounds (deg to the nearest bound), the
 * shoulder's anatomical angles (flexion / abduction / rotation, + = internal), the elbow flexion, and the contact
 * point's height and side in the chest's rest frame (m; the shoulder joints are at y 1.456).
 */
import { parseArgs } from 'node:util';
import { writeFileSync } from 'node:fs';
import { createWorld } from '../../src/world/index.js';
import type { Character } from '../../src/world/types.js';
import { armReach, PRIORITY, relax } from '../../src/behaviours/index.js';
import { partPointToWorld, partRestDirToWorld, partRestRotationDelta, worldToPartRest } from '../../src/behaviours/bodyFrame.js';
import { BODY_SITES, projectToSurface, surfaceDistance } from '../../src/behaviours/bodySurface.js';
import { fingerPadOffset, handContactPoint } from '../../src/behaviours/ik/arm.js';
import { getJointAngles } from '../../src/behaviours/anatomy.js';
import { conjInto, mulInto } from '../../src/behaviours/quat.js';
import { createLimitFrames, limitViolation } from '../../src/rig/limits.js';
import { rigCache } from '../../src/behaviours/rigCache.js';
import { HUMANOID } from '../../src/rig/humanoid.js';
import { BALANCED, spawnPosture, type Posture } from '../../tests/integration/behaviours/reachTable.js';

const { values } = parseArgs({ options: {
  postures: { type: 'string', default: 'standing,standing-balanced,supine,prone,ground,floor' },
  seconds: { type: 'string', default: '5' }, out: { type: 'string' }, filter: { type: 'string' }, batch: { type: 'string', default: '12' },
  hands: { type: 'string', default: 'left,right' }, trace: { type: 'boolean', default: false }, vel: { type: 'string' }, sites: { type: 'string' },
}, strict: true });
const postures = values.postures!.split(',') as Posture[];
const seconds = Number(values.seconds);
const STEP = 1 / 60, HAND_R = 0.035, DEG = 180 / Math.PI;

interface Target { name: string; part: string; offset: [number, number, number]; fingers?: boolean }
const targets: Target[] = [];
for (const s of values.sites ? values.sites.split(',') : ['neck_back', 'upper_back', 'lower_back', 'kidney_l', 'kidney_r', 'buttock_l', 'buttock_r', 'head_back']) {
  const b = BODY_SITES[s]!;
  targets.push({ name: s, part: b.part, offset: [...b.offset], fingers: b.contact === 'fingers' });
}
// the back faces of the trunk boxes at rest heights y (the shoulder joints at 1.45, the lumbar joint at 1.07): on whichever
// trunk segment holds that height
const backAt = (name: string, x: number, y: number): Target => {
  for (const p of HUMANOID.parts) {
    if ((p.region !== 'spine' && p.region !== 'pelvis') || p.shape.kind !== 'box') continue;
    const c = p.position[1], h = p.shape.halfExtents[1];
    if (y >= c - h && y <= c + h) return { name, part: p.name, offset: [x, y - c, -p.shape.halfExtents[2]] };
  }
  throw new Error(`no trunk segment at y ${y}`);
};
for (const y of [1.44, 1.39, 1.33, 1.28]) for (const x of [0.1, 0.05, 0, -0.05, -0.1]) targets.push(backAt(`U y${y.toFixed(2)} x${x >= 0 ? '+' : ''}${x.toFixed(2)}`, x, y));
for (const y of [1.22, 1.16, 1.10]) for (const x of [0.1, 0, -0.1]) targets.push(backAt(`L y${y.toFixed(2)} x${x >= 0 ? '+' : ''}${x.toFixed(2)}`, x, y));
const sel = values.filter ? targets.filter((t) => values.filter!.split(',').some((f) => t.name.includes(f))) : targets;
const hands = values.hands!.split(',') as ('left' | 'right' | 'auto')[];

export interface SurveyRow {
  posture: string; target: string; hand: string; used: string;
  dist: number; contact: boolean; events: string[];
  pen: number; penPart: string; handSink: number; limitDeg: number; limitJoint: string;
  shMargin: number; shParam: string; shFlex: number; shAbd: number; shRot: number; elbow: number;
  cy: number; cx: number; handAboveShoulder: boolean; elbowY: number;
  /** Upper arm: elevation from straight down (deg) and its plane (deg: 0 out to the side, 90 straight back, -90 forward); forearm: elevation from down (deg). */
  humElev: number; humPlane: number; foreElev: number;
}

interface Run { ch: Character; posture: Posture; t: Target; hand: 'left' | 'right' | 'auto'; events: string[]; pen: number; penPart: string; handSink: number; limitDeg: number; limitJoint: string; used: 'left' | 'right' }

const rows: SurveyRow[] = [];
const cases: { posture: Posture; t: Target; hand: 'left' | 'right' | 'auto' }[] = [];
for (const posture of postures) for (const t of sel) for (const hand of hands) cases.push({ posture, t, hand });
const batch = Number(values.batch);
const SP = new Float64Array(3), SN = new Float64Array(3), sw = new Float64Array(3), nw = new Float64Array(3), hp = new Float64Array(3), sd = new Float64Array(4), hr = new Float64Array(3);
const QM = new Float64Array(12), pt = new Float64Array(3), pose = new Float32Array(4 * 64);
for (let b0 = 0; b0 < cases.length; b0 += batch) {
  const world = await createWorld({ seed: 21 });
  if (values.vel) world.backend.setVelocityIterations?.(Number(values.vel));
  const runs: Run[] = cases.slice(b0, b0 + batch).map((c, i) => {
    if (c.posture === BALANCED || c.posture === 'floor') world.addStatic({ name: 'floor', shape: { kind: 'box', halfExtents: [1.4, 0.5, 1.4] }, position: [3 * i, -0.5, 0], friction: 1 });
    const ch = spawnPosture(world, c.posture, 3 * i);
    if (c.posture === 'ground' || c.posture === 'floor') ch.behaviours.start(relax, { relaxation: 0.6, persist: true }, { priority: PRIORITY.idle });
    return { ch, ...c, events: [], pen: 0, penPart: '', handSink: 0, limitDeg: 0, limitJoint: '', used: c.hand === 'auto' ? 'left' : c.hand };
  });
  const rig = runs[0]!.ch.rig, cache = rigCache(rig), frames = createLimitFrames(rig);
  const trunk: number[] = [];
  for (let p = 0; p < rig.partCount; p++) if (['pelvis', 'spine', 'neck', 'head'].includes(rig.partRegion[p]!)) trunk.push(p);
  const settle = runs.some((r) => r.posture === BALANCED) ? 90 : 0;
  for (const r of runs) if (r.posture !== BALANCED) start(r);
  const steps = Math.round(seconds / STEP);
  for (let k0 = 0; k0 < settle + steps; k0++) {
    world.step();
    if (k0 === settle - 1) for (const r of runs) if (r.posture === BALANCED) start(r);
    for (const r of runs) {
      const k = r.posture === BALANCED ? k0 - settle : k0;
      if (k < 0) continue;
      for (const e of r.ch.behaviours.events) {
        if (e.behaviour !== 'armReach') continue;
        if (e.type === 'reached' || e.type === 'unreachable' || e.type === 'lost' || e.type === 'assistNeeded') r.events.push(`${e.type}@${(k * STEP).toFixed(2)}`);
        if ((e.type === 'reached' || e.type === 'unreachable') && e.data && typeof (e.data as { hand?: string }).hand === 'string') r.used = (e.data as { hand: string }).hand as 'left' | 'right';
      }
      if (k * STEP >= 0.3) sample(r, k);
      if (k === steps - 1) finish(r);
    }
  }
  world.dispose();

  function start(r: Run): void {
    r.ch.behaviours.start(armReach, { target: 'part', part: r.t.part, x: r.t.offset[0], y: r.t.offset[1], z: r.t.offset[2], hand: r.hand, ...(r.t.fingers ? { contact: 'fingers' } : {}) } as never, { fadeIn: 0.1, priority: PRIORITY.upperBodyHigh });
  }
  function armParts(side: 'left' | 'right'): number[] {
    const s = side === 'left' ? '_l' : '_r';
    return ['upperarm' + s, 'forearm' + s, 'hand' + s].map((n) => rig.partIndex(n));
  }
  function sample(r: Run, k: number): void {
    const st = r.ch.sensors.states, target = rig.partIndex(r.t.part);
    if (values.trace && k % 3 === 0) {
      // per arm segment: nearest trunk part and signed gap (cm)
      const parts: string[] = [];
      for (const a of armParts(r.used)) {
        const sh = rig.def.parts[a]!.shape;
        if (sh.kind !== 'capsule') continue;
        let best = Infinity, bp = '';
        for (let i = 0; i <= 8; i++) {
          hr[0] = 0; hr[1] = -sh.halfHeight + (2 * sh.halfHeight * i) / 8; hr[2] = 0;
          partPointToWorldLocal(st, a, hr, pt);
          for (const p of trunk) { surfaceDistance(rig, st, p, pt, sd); const d = sd[0]! - sh.radius; if (d < best) { best = d; bp = `${rig.partNames[p]}#${i}`; } }
        }
        parts.push(`${rig.partNames[a]} ${(100 * best).toFixed(1)} ${bp}`);
      }
      console.log('TRACE', (k * STEP).toFixed(2), parts.join(' | '));
    }
    for (const a of armParts(r.used)) {
      const sh = rig.def.parts[a]!.shape;
      if (sh.kind !== 'capsule') continue;
      for (let i = 0; i <= 8; i++) {
        hr[0] = 0; hr[1] = -sh.halfHeight + (2 * sh.halfHeight * i) / 8; hr[2] = 0;
        partPointToWorldLocal(st, a, hr, pt);
        for (const p of trunk) {
          surfaceDistance(rig, st, p, pt, sd);
          const d = sd[0]! - sh.radius;
          if (a === rig.partIndex(r.used === 'left' ? 'hand_l' : 'hand_r') && p === target) { if (-d > r.handSink) r.handSink = -d; continue; }
          if (-d > r.pen) { r.pen = -d; r.penPart = `${rig.partNames[a]} in ${rig.partNames[p]}`; }
        }
      }
    }
    // measured joint-limit violation of the reaching arm
    const s = r.used === 'left' ? '_l' : '_r';
    for (const jn of ['clavicle' + s, 'shoulder' + s, 'elbow' + s, 'wrist' + s]) {
      const j = rig.jointIndex(jn), c = rig.jointChild[j]!, p = rig.partParent[c]!;
      const q = qRel(st, p, c);
      const v = limitViolation(frames[j]!, q) * DEG;
      if (v > r.limitDeg) { r.limitDeg = v; r.limitJoint = jn; }
    }
  }
  function qRel(st: ArrayLike<number>, p: number, c: number): number[] {
    const a = 13 * p, b = 13 * c;
    const pq = [-st[a + 3]!, -st[a + 4]!, -st[a + 5]!, st[a + 6]!], cq = [st[b + 3]!, st[b + 4]!, st[b + 5]!, st[b + 6]!];
    return [
      pq[3]! * cq[0]! + pq[0]! * cq[3]! + pq[1]! * cq[2]! - pq[2]! * cq[1]!,
      pq[3]! * cq[1]! - pq[0]! * cq[2]! + pq[1]! * cq[3]! + pq[2]! * cq[0]!,
      pq[3]! * cq[2]! + pq[0]! * cq[1]! - pq[1]! * cq[0]! + pq[2]! * cq[3]!,
      pq[3]! * cq[3]! - pq[0]! * cq[0]! - pq[1]! * cq[1]! - pq[2]! * cq[2]!,
    ];
  }
  function partPointToWorldLocal(st: ArrayLike<number>, part: number, local: Float64Array, out: Float64Array): void {
    // local = point in the part's own body frame (the capsule axis is its local Y)
    const o = 13 * part, x = st[o + 3]!, y = st[o + 4]!, z = st[o + 5]!, w = st[o + 6]!;
    const vx = local[0]!, vy = local[1]!, vz = local[2]!;
    const tx = 2 * (y * vz - z * vy), ty = 2 * (z * vx - x * vz), tz = 2 * (x * vy - y * vx);
    out[0] = st[o]! + vx + w * tx + y * tz - z * ty;
    out[1] = st[o + 1]! + vy + w * ty + z * tx - x * tz;
    out[2] = st[o + 2]! + vz + w * tz + x * ty - y * tx;
  }
  function measuredPose(st: ArrayLike<number>, j: number): void {
    const c = rig.jointChild[j]!, p = rig.partParent[c]!;
    partRestRotationDelta(rig, st, p, QM, 0);
    partRestRotationDelta(rig, st, c, QM, 4);
    conjInto(QM, 0, QM, 0);
    mulInto(pose, 4 * j, QM, 0, QM, 4);
  }
  function finish(r: Run): void {
    const st = r.ch.sensors.states, part = rig.partIndex(r.t.part);
    projectToSurface(rig, part, r.t.offset, SP, SN);
    partPointToWorld(rig, st, part, SP, sw);
    partRestDirToWorld(rig, st, part, SN, nw);
    handContactPoint(rig, r.used, st, r.t.fingers ? fingerPadOffset(rig, r.used) : 0, hp);
    const cx = sw[0]! + HAND_R * nw[0]!, cy = sw[1]! + HAND_R * nw[1]!, cz = sw[2]! + HAND_R * nw[2]!;
    const dist = Math.hypot(hp[0]! - cx, hp[1]! - cy, hp[2]! - cz);
    surfaceDistance(rig, st, part, hp, sd);
    const s = r.used === 'left' ? '_l' : '_r';
    const js = rig.jointIndex('shoulder' + s), je = rig.jointIndex('elbow' + s);
    measuredPose(st, js); measuredPose(st, je);
    const a = getJointAngles(rig, pose, js) as { flexion: number; abduction: number; rotation: number };
    const e = getJointAngles(rig, pose, je) as { flexion: number };
    // shoulder box parameters (unclamped) against their bounds
    const b = 4 * js, tq = new Float64Array(8);
    conjInto(tq, 0, cache.cs1, b); mulInto(tq, 4, tq, 0, pose, b); mulInto(tq, 0, tq, 4, cache.cs2, b);
    const qx = tq[0]!, qy = tq[1]!, qz = tq[2]!, qw = tq[3]!;
    let tx = qx, tw = qw; const tl = Math.hypot(tx, tw); tx /= tl; tw /= tl;
    let sy = qy * tw - qz * tx, sz = qy * tx + qz * tw, swq = qw * tw + qx * tx;
    if (swq < 0) { sy = -sy; sz = -sz; swq = -swq; tx = -tx; tw = -tw; }
    let tw2 = 2 * Math.atan2(tx, tw);
    if (tw2 > Math.PI) tw2 -= 2 * Math.PI; else if (tw2 < -Math.PI) tw2 += 2 * Math.PI;
    const pa = [2 * Math.atan2(sy, swq), 2 * Math.atan2(sz, swq), tw2];
    const bounds = [[-cache.halfP[js]!, cache.halfP[js]!], [-cache.halfN[js]!, cache.halfN[js]!], [cache.lim[6 * js + 4]!, cache.lim[6 * js + 5]!]];
    let m = Infinity, mp = '';
    for (let i = 0; i < 3; i++) { const d = Math.min(pa[i]! - bounds[i]![0]!, bounds[i]![1]! - pa[i]!); if (d < m) { m = d; mp = ['swingP', 'swingN', 'twist'][i]!; } }
    // contact point and elbow in the chest rest frame
    const chest = rig.partIndex('spine_upper');
    worldToPartRest(rig, st, chest, hp, hr);
    const hy = hr[1]!, hx = hr[0]!;
    const ue = rig.partIndex('forearm' + s);
    const fs = rig.def.parts[ue]!.shape as { halfHeight: number };
    const el = new Float64Array([0, fs.halfHeight, 0]), ew = new Float64Array(3);
    partPointToWorldLocal(st, ue, el, ew);
    worldToPartRest(rig, st, chest, ew, hr);
    const ua = rig.partIndex('upperarm' + s), us = rig.def.parts[ua]!.shape as { halfHeight: number; radius: number };
    const sh0 = new Float64Array([0, us.halfHeight + us.radius, 0]), el0 = new Float64Array([0, -(us.halfHeight + us.radius), 0]);
    const shw = new Float64Array(3), elw = new Float64Array(3), shr = new Float64Array(3), elr = new Float64Array(3);
    partPointToWorldLocal(st, ua, sh0, shw); partPointToWorldLocal(st, ua, el0, elw);
    worldToPartRest(rig, st, chest, shw, shr); worldToPartRest(rig, st, chest, elw, elr);
    const fs2 = fs as unknown as { halfHeight: number; radius: number };
    const wr0 = new Float64Array([0, -(fs2.halfHeight + fs2.radius), 0]), wrw = new Float64Array(3), wrr = new Float64Array(3);
    partPointToWorldLocal(st, ue, wr0, wrw); worldToPartRest(rig, st, chest, wrw, wrr);
    const ux = elr[0]! - shr[0]!, uy = elr[1]! - shr[1]!, uz = elr[2]! - shr[2]!, ul = Math.hypot(ux, uy, uz);
    const fx = wrr[0]! - elr[0]!, fy = wrr[1]! - elr[1]!, fz = wrr[2]! - elr[2]!, fl = Math.hypot(fx, fy, fz);
    const side = r.used === 'left' ? 1 : -1;
    rows.push({
      humElev: Math.acos(-uy / ul) * DEG, humPlane: Math.atan2(-uz, side * ux) * DEG, foreElev: Math.acos(-fy / fl) * DEG,
      posture: r.posture, target: r.t.name, hand: r.hand, used: r.used, dist, contact: sd[0]! - HAND_R <= 0.01, events: r.events,
      pen: r.pen, penPart: r.penPart, handSink: r.handSink, limitDeg: r.limitDeg, limitJoint: r.limitJoint,
      shMargin: m * DEG, shParam: mp, shFlex: a.flexion * DEG, shAbd: a.abduction * DEG, shRot: a.rotation * DEG, elbow: e.flexion * DEG,
      cy: hy, cx: hx, handAboveShoulder: hy > 1.456, elbowY: hr[1]!,
    });
  }
}

const f1 = (v: number): string => v.toFixed(1).padStart(5);
console.log('posture           target            hand  | end cm | cont | pen cm (where)                | sink | lim° (joint)     | sh margin° | sh flex abd rot | elbow | contact y / x | elbow y | hum elev/plane | fore elev | events');
for (const r of rows) {
  console.log(`${r.posture.padEnd(17)} ${r.target.padEnd(17)} ${r.hand.padEnd(5)} | ${f1(100 * r.dist)} | ${r.contact ? 'yes ' : 'no  '} | ${f1(100 * r.pen)} ${r.penPart.padEnd(24)} | ${(100 * r.handSink).toFixed(1).padStart(4)} | ${r.limitDeg.toFixed(1).padStart(4)} ${r.limitJoint.padEnd(11)} | ${f1(r.shMargin)} ${r.shParam.padEnd(6)} | ${f1(r.shFlex)} ${f1(r.shAbd)} ${f1(r.shRot)} | ${f1(r.elbow)} | ${r.cy.toFixed(2)} ${r.cx.toFixed(2).padStart(5)} | ${r.elbowY.toFixed(2)} | ${f1(r.humElev)} ${f1(r.humPlane)} | ${f1(r.foreElev)} | ${r.events.join(',')}`);
}
if (values.out) writeFileSync(values.out, JSON.stringify(rows, null, 1));
