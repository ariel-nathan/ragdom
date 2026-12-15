/**
 * Free-fall judge: measures a run from the recording alone (standard tracks, poses, posture, events and the free-fall probe
 * tracks). It never looks at which mode or behaviour ran. Times are measured from the release marker and the first ground
 * contact after it (the landing).
 */
import { expectAtLeast, expectAtMost, expectTrue } from '../../checks.js';
import { countNonFinite, countNonFinitePoses } from '../../metrics.js';
import type { Check, Recording } from '../../types.js';
import { posesHash } from '../phase3/judge.js';
import { FF } from './targets.js';

export interface FreefallAnalysis {
  /** Release and landing (first contact after the release) times (s); NaN when missing. */
  readonly tRelease: number;
  readonly tLand: number;
  /** First part to touch after the release, its group (foot / leg / hand / arm / pelvis / trunk / head) and approach speed. */
  readonly firstPart: string;
  readonly firstGroup: string;
  readonly landSpeed: number;
  /** COM fell below FF.fellComHeight after the release. */
  readonly fell: boolean;
  /** Ended standing: posture upright or crouched and COM above FF.standComHeight over the whole last rest window. */
  readonly stood: boolean;
  /** The host handed over to a fall layer (fallStart marker) and how many times in all. */
  readonly handovers: number;
  readonly headImpactSpeed: number;
  readonly headImpulse: number;
  readonly headContact: boolean;
  /** Feet / hands / knees / pelvis took load before the head and the trunk touched (or they never touched). */
  readonly protectedFirst: boolean;
  readonly limitViolationDeg: number;
  /** From the landing until every part stays below FF.restSpeed (s); Infinity when never. */
  readonly timeToRest: number;
  readonly residualSpeed: number;
  readonly finalPosture: string;
  /** Largest net external assist force while a fall layer ran, from the release until 0.5 s after the landing (N). */
  readonly netAssist: number;
  readonly maxJointSeparation: number;
  readonly maxPartSpeed: number;
  readonly lowestAboveSurface: number;
  readonly nonFinite: number;
  readonly hash: string;
}

const extra = (rec: Recording, n: string): Float32Array | undefined => rec.tracks.extra[n];

function maxIn(a: ArrayLike<number> | undefined, i0: number, i1: number): number {
  if (!a) return Number.NaN;
  let m = -Infinity;
  for (let i = i0; i < i1; i++) if (a[i]! > m) m = a[i]!;
  return m;
}

function firstAt(a: ArrayLike<number> | undefined, i0: number, i1: number, thr: number): number {
  if (!a) return -1;
  for (let i = i0; i < i1; i++) if (a[i]! >= thr) return i;
  return -1;
}

export function analyseFreefall(rec: Recording, heightAt: (x: number, z: number) => number = () => 0): FreefallAnalysis {
  const N = rec.steps, dt = rec.dt;
  const rel = rec.events.find((e) => e.type === 'release');
  const fc = rec.events.find((e) => e.type === 'firstContact');
  const iR = rel ? rel.step : N;
  const iL = fc ? fc.step : N;
  const ch = rec.tracks.comHeight;
  let minCom = Infinity;
  for (let i = iR; i < N; i++) if (ch[i]! < minCom) minCom = ch[i]!;
  const fell = minCom < FF.fellComHeight;
  const rw = Math.max(1, Math.round(FF.restWindow / dt));
  const r0 = Math.max(iR, N - rw);
  let stood = N > 0 && !fell;
  for (let i = r0; i < N && stood; i++) {
    const p = rec.posture[i];
    if (!(p === 'upright' || p === 'crouched') || ch[i]! < FF.standComHeight) stood = false;
  }
  // head impulse: as phase 3 (per head-contact onset, the force above 100 N over 0.1 s; max over onsets)
  const headF = extra(rec, 'headForce'), trunkF = extra(rec, 'trunkForce');
  const W = Math.max(1, Math.round(0.1 / dt));
  let imp = 0;
  if (headF) {
    let last = -Infinity;
    for (let i = iR; i < N; i++) {
      if (headF[i]! <= 0) continue;
      const onset = i - last > W;
      last = i;
      if (!onset) continue;
      let sum = 0;
      for (let k = i; k < Math.min(N, i + W); k++) sum += Math.max(0, headF[k]! - 100);
      if (sum * dt > imp) imp = sum * dt;
    }
  }
  const iHead = firstAt(headF, iR, N, 1e-4), iTrunk = firstAt(trunkF, iR, N, 1e-4);
  const prot = [firstAt(extra(rec, 'footForce'), iR, N, FF.loadN), firstAt(extra(rec, 'handForce'), iR, N, FF.loadN), firstAt(extra(rec, 'kneeForce'), iR, N, FF.loadN), firstAt(extra(rec, 'pelvisForce'), iR, N, FF.loadN)]
    .filter((i) => i >= 0).reduce((m, i) => Math.min(m, i), Infinity);
  const bad = [iHead, iTrunk].filter((i) => i >= 0).reduce((m, i) => Math.min(m, i), Infinity);
  const mps = rec.tracks.maxPartSpeed;
  let last = -1;
  for (let i = N - 1; i >= iL; i--) if (mps[i]! > FF.restSpeed) { last = i; break; }
  const timeToRest = iL >= N ? Infinity : last < 0 ? 0 : last >= N - 1 ? Infinity : (last + 1 - iL) * dt;
  const na = extra(rec, 'netAssist'), fl = extra(rec, 'fallLayer');
  let netAssist = 0;
  if (na && fl) for (let i = iR; i < Math.min(N, iL + Math.round(0.5 / dt)); i++) if (fl[i]! > 0 && na[i]! > netAssist) netAssist = na[i]!;
  let lowest = Infinity;
  const B = rec.bodies.length;
  if (rec.poses.length > 0) {
    for (let k = 0; k < B; k++) {
      if (rec.bodies[k]!.role !== 'character') continue;
      for (let i = iR; i < N; i++) {
        const o = (i * B + k) * 7;
        lowest = Math.min(lowest, rec.poses[o + 1]! - heightAt(rec.poses[o]!, rec.poses[o + 2]!));
      }
    }
  }
  return {
    tRelease: rel ? iR * dt : Number.NaN,
    tLand: fc ? iL * dt : Number.NaN,
    firstPart: fc && typeof fc.data?.part === 'string' ? fc.data.part : '',
    firstGroup: fc && typeof fc.data?.group === 'string' ? fc.data.group : '',
    landSpeed: fc && typeof fc.data?.speed === 'number' ? fc.data.speed : Number.NaN,
    fell,
    stood,
    handovers: rec.events.filter((e) => e.type === 'fallStart' || e.type === 'fallAgain').length,
    headImpactSpeed: Math.max(0, maxIn(extra(rec, 'headImpact'), iR, N)),
    headImpulse: imp,
    headContact: iHead >= 0,
    protectedFirst: prot < bad || bad === Infinity,
    limitViolationDeg: maxIn(rec.tracks.maxLimitViolationDeg, iR, N),
    timeToRest,
    residualSpeed: maxIn(mps, r0, N),
    finalPosture: rec.posture[N - 1] ?? 'other',
    netAssist,
    maxJointSeparation: maxIn(rec.tracks.maxJointSeparation, 0, N),
    maxPartSpeed: maxIn(mps, 0, N),
    lowestAboveSurface: lowest,
    nonFinite: countNonFinitePoses(rec) + countNonFinite(rec, 'maxPartSpeed'),
    hash: posesHash(rec),
  };
}

export interface FfSpecLike { readonly family: string; readonly h: number; readonly spin?: unknown; readonly vel?: unknown }

/** The free-fall checks of one run. */
export function freefallChecks(_rec: Recording, a: FreefallAnalysis, spec: FfSpecLike): Check[] {
  const out: Check[] = [
    expectAtMost('sanity: non-finite values', a.nonFinite, 0, 'values'),
    expectAtMost('sanity: max joint separation', a.maxJointSeparation, FF.maxJointSeparation, 'm'),
    expectAtMost('sanity: max part speed', a.maxPartSpeed, FF.maxPartSpeed, 'm/s'),
    expectAtLeast('sanity: lowest body origin above local surface', a.lowestAboveSurface, FF.floorY, 'm'),
    expectTrue('landed (a part touched the ground after the release)', Number.isFinite(a.tLand)),
    expectAtMost('head impact speed (max contact approach speed)', a.headImpactSpeed, FF.headImpactSpeed, 'm/s'),
    expectAtMost('head impact impulse (max over 0.1 s)', a.headImpulse, FF.headImpulse, 'N·s'),
    expectTrue(`feet/hands/knees/pelvis took load (>= ${FF.loadN} N) before head and trunk touched`, a.protectedFirst),
    expectAtMost('peak joint-limit violation after the release', a.limitViolationDeg, FF.limitViolationDeg, 'deg'),
    expectAtMost('time to rest from the landing (all parts < 0.1 m/s)', a.timeToRest, FF.timeToRest, 's'),
    expectAtMost('residual motion (max part speed, last 1 s)', a.residualSpeed, FF.residualSpeed, 'm/s'),
    expectAtMost('no external assist force during flight and landing (net, while a fall layer runs)', a.netAssist, FF.maxNetAssistN, 'N'),
  ];
  const plainDrop = (spec.family === 'drop' || spec.family === 'dropSlope') && !spec.spin && !spec.vel;
  if (plainDrop && spec.h <= FF.feetFirstMaxH + 1e-9) out.push(expectTrue(`feet-first landing (first contact: ${a.firstPart || 'none'})`, a.firstGroup === 'foot'));
  if (plainDrop && spec.h <= FF.standMaxH + 1e-9) out.push(expectTrue(`stands after the landing (final posture ${a.finalPosture})`, a.stood));
  return out;
}
