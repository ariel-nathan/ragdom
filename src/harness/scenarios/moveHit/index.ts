/**
 * Reactions-while-moving scenarios (npm run -s movehit:report; docs/MOVING-REACTIONS-NOTES.md): a character walking /
 * running on AnimatedLocomotion (procedural or clip source) with an InjuryDirector is shot (bullet, from the front) in a
 * zone with an impulse of a given grade; or (bleed) shot in an artery and left walking until it collapses. One run = one
 * (source, speed, zone, grade, seed); everything is measured from the physics states read after every step.
 */
import type { Vec3 } from '../../../core/types.js';
import { STATE_STRIDE } from '../../../core/types.js';
import { createWorld } from '../../../world/index.js';
import { flatTerrain } from '../terrain.js';
import { spawnOnTerrain } from '../terrainSpawn.js';
import { bodyBalanceB } from '../../../behaviours/library/balance2/index.js';
import { InjuryDirector } from '../../../behaviours/library/injury/index.js';
import { AnimatedLocomotion, createClipGait } from '../../../behaviours/library/locomotion/animated/index.js';
import { handContactPoint } from '../../../behaviours/ik/arm.js';
import { partPointToWorld, partRestDirToWorld } from '../../../behaviours/bodyFrame.js';
import { hitDirection, hitPoint, MOVE_HIT_ZONES } from './zones.js';

export type MoveGrade = 'light' | 'medium' | 'heavy';
export const MOVE_GRADES: readonly MoveGrade[] = ['light', 'medium', 'heavy'];
export const MOVE_SPEEDS = [1.0, 1.4, 2.0, 3.0] as const;

export interface MoveHitSpec {
  readonly source: 'procedural' | 'clip';
  /** Commanded speed (m/s); 0 with physical = the standing physical reference (no animation). */
  readonly speed: number;
  readonly zone: string;
  readonly grade: MoveGrade | 'bleed' | 'none';
  readonly seed: number;
  /** Standing physical reference (the animation never enabled). */
  readonly physical?: boolean;
  /** Control runs ('none'): the command drops to this speed at the hit time (the slow-down a limp's speed cap makes,
   *  without a wound: the source's own run-to-walk transition). */
  readonly slowTo?: number;
  /** AnimatedLocomotion params (e.g. a comparison). */
  readonly params?: Record<string, unknown>;
}

export interface MoveHitRun {
  readonly source: string; readonly speed: number; readonly slowTo: number; readonly zone: string; readonly grade: string; readonly seed: number; readonly physical: boolean;
  readonly impulse: number;
  /** Grade AnimatedLocomotion gave the hit ('' none / physical reference). */
  readonly gotGrade: string;
  readonly tookOver: boolean;
  readonly takeoverReason: string;
  /** The legs left the animation at any time after the hit (mode not 'animated'). */
  readonly leftAnimation: boolean;
  readonly fell: boolean;
  readonly fallReason: string;
  readonly returned: boolean;
  readonly staggers: number;
  /** Medium: seconds from the hit until the 1 s mean pelvis speed is back to 0.95 × min(command, speed cap); NaN never. */
  readonly recoverTime: number;
  /** Lowest 1 s mean pelvis speed after the hit / the target (the dip). */
  readonly dipRatio: number;
  /** Hand on the wound (phase 4 criteria): seconds from the hit to within 7 cm (NaN never), share of frames within 7 cm
   *  after that, and whether a hand was sent at all (director 'hand' start). */
  readonly reachTime: number;
  readonly holdShare: number;
  readonly handSent: boolean;
  /** Deepest the holding hand's contact point went inside the wound's surface (m, along the wound normal; p95 over the
   *  held frames): the kinematic arm is not stopped by the body as a muscle-driven one would be. */
  readonly handDepth: number;
  readonly handUnreachable: boolean;
  /** Mean stance duration per foot (s, solver planted; whole stances only) ending before the hit and starting 1 s after it
   *  or later: wounded / other. */
  readonly stanceRatioPre: number;
  readonly stanceRatioPost: number;
  /** Speed cap after the hit (m/s; Infinity none). */
  readonly capAfter: number;
  /** Largest per-step pelvis velocity change (m/s) in walking before the hit, and from hit + 0.1 s on while animated. */
  readonly jumpPre: number;
  readonly jumpPost: number;
  /** Heavy returned: the same over the blend back + 0.5 s. */
  readonly returnJump: number;
  /** Supporting-foot slip (m/s, the anim report's measure): mean in 3 s before the hit and in 3 s after it (animated). */
  readonly slipPre: number;
  readonly slipPost: number;
  readonly maxPenetration: number;
  readonly maxLimitDeg: number;
  readonly hasNaN: boolean;
  // bleed
  readonly bleedStaggers: number;
  readonly speedAt: readonly number[];
  readonly weakAt: number;
  readonly collapseAt: number;
  readonly deadAt: number;
  readonly hash: string;
}

const T0 = 1;

/** Impulse (N·s) of a grade on a part: light 0.6 × the light boundary, medium the band's middle, heavy 1.2 × the heavy
 *  boundary (AnimatedLocomotion's gradeLightOf / gradeHeavyOf). */
export function gradeImpulse(anim: AnimatedLocomotion, part: number, grade: MoveGrade): number {
  const lo = anim.gradeLightOf(part), hi = anim.gradeHeavyOf(part);
  return grade === 'light' ? 0.6 * lo : grade === 'medium' ? 0.5 * (lo + hi) : 1.2 * hi;
}

export async function runMoveHit(spec: MoveHitSpec): Promise<MoveHitRun> {
  const { seed } = spec;
  const world = await createWorld({ seed });
  const terrain = flatTerrain(world);
  const c = spawnOnTerrain(world, terrain, { heading: 0 });
  c.behaviours.start(bodyBalanceB);
  // bleed: no hand on the wound (a hand pressing slows the bleed 60 %: the walk outlasts the run; the hold is judged
  // on the graded hits), so the run shows the whole bleed-out
  const injury = new InjuryDirector(c, spec.grade === 'bleed' ? { reach: false } : {});
  const anim = new AnimatedLocomotion(world, c, { ...(spec.source === 'clip' ? { source: createClipGait(c.rig) } : {}), seed, ...(spec.params ? { params: spec.params } : {}) });
  injury.setLocomotion(anim);
  const rig = c.rig, P = rig.partCount;
  const zoneDef = MOVE_HIT_ZONES.find((z) => z.label === spec.zone);
  const part = zoneDef ? zoneDef.part : spec.zone;
  const pi = rig.partIndex(part);
  const bleed = spec.grade === 'bleed';
  const none = spec.grade === 'none';
  const J = bleed ? 12 : none ? 0 : gradeImpulse(anim, pi, spec.grade as MoveGrade);
  let rs = (seed * 2654435761) >>> 0;
  const rnd = (): number => { rs = (Math.imul(rs, 1664525) + 1013904223) >>> 0; return rs / 4294967296; };
  const tOff = 0.7 * rnd(), vScale = 1 + 0.06 * (rnd() - 0.5);
  const v = spec.speed * vScale;
  const dt = 1 / 60, hitStep = Math.round((T0 + 3 + tOff) / dt), tHit = hitStep * dt;
  const duration = bleed ? 60 : T0 + 3 + 0.7 + 6.5;
  const n = Math.round(duration / dt);
  const st = new Float32Array(P * STATE_STRIDE), prev = new Float32Array(P * STATE_STRIDE);
  const pel = rig.pelvis * STATE_STRIDE;
  // wounded leg for the limp (0 left, 1 right, -1 none)
  const reg = rig.partRegion[pi];
  const legSide = spec.grade === 'none' ? 0 : reg === 'leg_l' ? 0 : reg === 'leg_r' ? 1 : -1; // control: left / right
  const win = 60, px = new Float64Array(win), pz = new Float64Array(win);
  let gotGrade = '', tookOver = false, reason = '', left = false, fell = false, fallReason = '', returned = false, staggers = 0;
  let recoverTime = Number.NaN, dipMin = Infinity;
  let reachTime = Number.NaN, holdN = 0, holdIn = 0, handSent = false, unreach = false;
  const stPre = [0, 0], stPost = [0, 0], nPre = [0, 0], nPost = [0, 0], stStart = [-1, -1], wasPl = [0, 0];
  let capAfter = Infinity, jumpPre = 0, jumpPost = 0, retJump = Number.NaN, retUntil = -1;
  const slipPre: number[] = [], slipPost: number[] = [];
  let maxPen = 0, maxLim = 0, nan = false;
  let bleedSt = 0, weakAt = Number.NaN, collapseAt = Number.NaN, deadAt = Number.NaN;
  const speedAt: number[] = [];
  const pv = [Number.NaN, 0, 0];
  const wp = new Float64Array(3), hl = new Float64Array(3), hr = new Float64Array(3), wn = new Float64Array(3);
  const depths: number[] = [];
  let h = 2166136261 >>> 0;
  const mix = (x: number): void => { const q = Math.round(x * 1e5) | 0; h = Math.imul(h ^ (q & 0xffff), 16777619) >>> 0; h = Math.imul(h ^ (q >>> 16), 16777619) >>> 0; };
  let wound: ReturnType<InjuryDirector['applyHit']> | null = null;
  for (let i = 0; i < n; i++) {
    const t = i * dt;
    if (i === Math.round(T0 / dt) && !spec.physical) anim.enable();
    anim.setCommand(t >= T0 + 0.2 ? (spec.slowTo !== undefined && i >= hitStep ? Math.min(v, spec.slowTo) : v) : 0, bleed && i >= hitStep ? 0.4 : 0); // bleed: a circle (stays on the ground)
    if (i === hitStep && !none) {
      world.backend.readStates(c.bodies, st);
      const d: [number, number, number] = [0, 0, 0], p: [number, number, number] = [0, 0, 0];
      hitDirection(180, spec.physical ? 0 : anim.heading, d);
      hitPoint(c, st, pi, d, p);
      wound = injury.applyHit({ part, point: p as Vec3, direction: d as Vec3, impulse: J, kind: 'bullet', ...(bleed ? { arterial: true, lethal: false } : {}) });
      if (!spec.physical && anim.lastHit.time >= tHit - 1e-9) gotGrade = anim.lastHit.grade;
    }
    world.backend.readStates(c.bodies, prev);
    world.step();
    injury.update();
    anim.update();
    world.backend.readStates(c.bodies, st);
    const after = i >= hitStep;
    for (const e of anim.events) {
      if (e.type === 'takeover' && after) { if (!tookOver) reason = e.reason; tookOver = true; if (bleed && e.reason === 'weak' && !(weakAt === weakAt)) weakAt = t - tHit; }
      else if (e.type === 'fallen' && after) { if (!fell) fallReason = e.reason; fell = true; }
      else if (e.type === 'animated' && tookOver) returned = true;
      else if (e.type === 'blendStart' && tookOver && !returned) retUntil = i + Math.round((anim.params.returnBlend + 0.5) / dt);
      else if (e.type === 'stagger') staggers++;
    }
    for (const e of injury.events) {
      if (e.type === 'hand' && e.state === 'start') handSent = true;
      if (e.type === 'hand' && e.state === 'unreachable') unreach = true;
      if (e.type === 'stageChanged' && (e.to === 'downed' || e.to === 'unconscious') && !(collapseAt === collapseAt)) collapseAt = t - tHit;
      if (e.type === 'dead' && !(deadAt === deadAt)) deadAt = t - tHit;
    }
    if (after && !spec.physical && anim.mode !== 'animated') left = true;
    if (after && spec.physical) left = true;
    // 1 s mean pelvis speed
    const k = i % win;
    const ox = px[k]!, oz = pz[k]!;
    px[k] = st[pel]!; pz[k] = st[pel + 2]!;
    const sp1 = i >= win ? Math.hypot(st[pel]! - ox, st[pel + 2]! - oz) / (win * dt) : Number.NaN;
    if (after && !spec.physical) {
      if (i === hitStep + 1) capAfter = anim.speedCap;
      const target = 0.95 * Math.min(v, anim.speedCap);
      if (i > hitStep + win && anim.mode === 'animated') {
        dipMin = Math.min(dipMin, sp1 / Math.max(1e-6, Math.min(v, anim.speedCap)));
        if (!(recoverTime === recoverTime) && sp1 >= target) recoverTime = t - tHit;
      } else if (i > hitStep + 6 && i <= hitStep + win && anim.mode === 'animated') {
        // within the first second the window still holds pre-hit walking: the dip shows from the second half on
      }
    }
    if (bleed && i > hitStep && (i - hitStep) % 300 === 0) speedAt.push(Number.isFinite(sp1) ? Math.round(sp1 * 100) / 100 : 0);
    // hand on the wound (light / medium; phase 4 criteria from the hit)
    // (as phase 4: only while a hand is held on it; a wound the director lets go of, e.g. no longer bleeding, ends it)
    if (wound && after && !bleed && injury.heldHand !== '') {
      // the wound's point from the same (current) states as the hands (director.woundWorldPoint reads the sensor frame,
      // one step older: on a moving body that alone is v·dt); which hand, as phase 4 (scenarios.ts handWound)
      partPointToWorld(rig, st, wound.partIndex, wound.local, wp);
      handContactPoint(rig, 'left', st, 0, hl); handContactPoint(rig, 'right', st, 0, hr);
      const dl = Math.hypot(hl[0]! - wp[0]!, hl[1]! - wp[1]!, hl[2]! - wp[2]!), dr = Math.hypot(hr[0]! - wp[0]!, hr[1]! - wp[1]!, hr[2]! - wp[2]!);
      const dm = Math.hypot(0.5 * (hl[0]! + hr[0]!) - wp[0]!, 0.5 * (hl[1]! + hr[1]!) - wp[1]!, 0.5 * (hl[2]! + hr[2]!) - wp[2]!);
      const hh = injury.heldHand;
      const d = hh === 'left' ? dl : hh === 'right' ? dr : hh === 'both' && !injury.heldStacked ? dm : Math.min(dl, dr);
      if (reachTime === reachTime) {
        holdN++; if (d <= 0.07) holdIn++;
        if (d <= 0.07 && hh !== 'both') {
          partRestDirToWorld(rig, st, wound.partIndex, wound.normal, wn);
          const hp = hh === 'left' || (hh !== 'right' && dl <= dr) ? hl : hr;
          depths.push(-((hp[0]! - wp[0]!) * wn[0]! + (hp[1]! - wp[1]!) * wn[1]! + (hp[2]! - wp[2]!) * wn[2]!));
        }
      }
      else if (d <= 0.07) { reachTime = t - tHit; holdN = 1; holdIn = 1; }
    }
    // stance times
    if (!spec.physical) {
      for (let s = 0; s < 2; s++) {
        const pl = anim.mode === 'animated' && anim.solver.planted[s] === 1 ? 1 : 0;
        if (pl && !wasPl[s]) stStart[s] = i;
        else if (!pl && wasPl[s] && stStart[s]! >= 0 && anim.mode === 'animated' && t > T0 + 1.5) {
          const d = (i - stStart[s]!) * dt;
          if (i <= hitStep) { stPre[s] = stPre[s]! + d; nPre[s]!++; } else if (stStart[s]! > hitStep + 60) { stPost[s] = stPost[s]! + d; nPost[s]!++; }
        }
        if (anim.mode !== 'animated') stStart[s] = -1;
        wasPl[s] = pl;
      }
    }
    // pelvis per-step velocity change
    const vx = (st[pel]! - prev[pel]!) / dt, vy = (st[pel + 1]! - prev[pel + 1]!) / dt, vz = (st[pel + 2]! - prev[pel + 2]!) / dt;
    if (pv[0] === pv[0]) {
      const jump = Math.hypot(vx - pv[0]!, vy - pv[1]!, vz - pv[2]!);
      if (!spec.physical && anim.mode === 'animated' && i < hitStep && t > T0 + 1.5) jumpPre = Math.max(jumpPre, jump);
      if (!spec.physical && anim.mode === 'animated' && !tookOver && i > hitStep + 6) jumpPost = Math.max(jumpPost, jump);
      if (retUntil >= 0 && i <= retUntil && (anim.mode === 'blending' || anim.mode === 'animated')) retJump = Math.max(retJump === retJump ? retJump : 0, jump);
    }
    pv[0] = vx; pv[1] = vy; pv[2] = vz;
    // slip (as the anim report: lowest sole corner of a supporting foot)
    const s = c.sensors;
    if (!spec.physical && anim.mode === 'animated' && t > T0 + 1 && (i < hitStep ? i >= hitStep - 180 : i <= hitStep + 180)) {
      for (let q = 0; q < 2; q++) {
        const f = q === 0 ? s.footL : s.footR, b = (q === 0 ? rig.footL : rig.footR) * STATE_STRIDE, cr = f.corners;
        if (!cr || !(f.contact && f.load > 0.5)) continue;
        let lo = 0;
        for (let m = 0; m < 4; m++) if (cr[3 * m + 1]! < cr[3 * lo + 1]!) lo = m;
        const ss = s.states;
        const rx = cr[3 * lo]! - ss[b]!, ry = cr[3 * lo + 1]! - ss[b + 1]!, rz = cr[3 * lo + 2]! - ss[b + 2]!;
        const wx = ss[b + 10]!, wy = ss[b + 11]!, wz = ss[b + 12]!;
        const sv = Math.hypot(ss[b + 7]! + wy * rz - wz * ry, ss[b + 9]! + wx * ry - wy * rx);
        (i < hitStep ? slipPre : slipPost).push(sv);
      }
    }
    const dg = c.diagnostics();
    if (dg.maxPenetration > maxPen) maxPen = dg.maxPenetration;
    if (dg.maxLimitViolationDeg > maxLim) maxLim = dg.maxLimitViolationDeg;
    if (dg.hasNaN) nan = true;
    for (let q = 0; q < 7; q++) mix(st[pel + q]!);
    if (bleed && deadAt === deadAt && t - tHit > deadAt + 3) break;
  }
  bleedSt = anim.react.bleedStaggers;
  const ratio = (a: number[], c: number[]): number => (legSide < 0 || !c[0] || !c[1] ? Number.NaN : (a[legSide]! / c[legSide]!) / (a[1 - legSide]! / c[1 - legSide]!));
  const mean = (a: number[]): number => (a.length ? a.reduce((x, y) => x + y, 0) / a.length : Number.NaN);
  anim.dispose();
  world.dispose();
  return {
    source: spec.source, speed: spec.speed, slowTo: spec.slowTo ?? Number.NaN, zone: spec.zone, grade: spec.grade, seed, physical: !!spec.physical, impulse: J, gotGrade,
    tookOver, takeoverReason: reason, leftAnimation: left, fell, fallReason, returned, staggers,
    recoverTime, dipRatio: dipMin, reachTime, holdShare: holdN > 0 ? holdIn / holdN : 0, handSent, handUnreachable: unreach,
    handDepth: depths.length ? [...depths].sort((a, b) => a - b)[Math.floor(0.95 * (depths.length - 1))]! : Number.NaN,
    stanceRatioPre: ratio(stPre, nPre), stanceRatioPost: ratio(stPost, nPost), capAfter, jumpPre, jumpPost, returnJump: retJump,
    slipPre: mean(slipPre), slipPost: mean(slipPost), maxPenetration: maxPen, maxLimitDeg: maxLim, hasNaN: nan,
    bleedStaggers: bleedSt, speedAt, weakAt, collapseAt, deadAt, hash: h.toString(16).padStart(8, '0'),
  };
}
