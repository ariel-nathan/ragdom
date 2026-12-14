/**
 * Phase 3 judge: measures a fall from the recording alone (standard tracks, poses, posture, events and the phase 3 probe
 * tracks). It never looks at which mode or behaviour ran.
 *
 * Fall start t0: the `fallStart` marker (balanceLost seen by the scenario, or the direct start); no marker = no fall (the
 * balance recovered): such runs are reported as `noFall` and not judged as falls.
 */
import { expectAtLeast, expectAtMost, expectTrue } from '../../checks.js';
import { countNonFinitePoses, countNonFinite } from '../../metrics.js';
import type { Check, Recording } from '../../types.js';
import { FALL, KO, LYING, WOUND } from './targets.js';

export interface FallAnalysis {
  readonly fell: boolean;
  /** Fall start (s), NaN without a fall. */
  readonly t0: number;
  readonly cause: string;
  /** Max head contact approach speed after t0 (m/s); 0 when the head never touched. */
  readonly headImpactSpeed: number;
  /** Head COM speed in the frames just before its first contact (m/s); NaN without head contact. */
  readonly headSpeedAtContact: number;
  /** Largest head contact impulse over any FALL.impulseWindow (N·s), and the peak head contact force (N). */
  readonly headImpulse: number;
  readonly headPeakForce: number;
  readonly headContact: boolean;
  /** Information: max over 0.5 s windows of the minimum head contact force (N): a stall on the head. */
  readonly headSustainedN: number;
  /** Information: peak pelvis / head speed after the hand-over (m/s, from the recorded poses). */
  readonly pelvisPeakSpeed: number;
  readonly headPeakSpeed: number;
  /** Max trunk (spine) contact approach speed (m/s). */
  readonly trunkImpactSpeed: number;
  /** First time (s, from t0) each group took >= FALL.loadN, or touched (head/trunk: any contact). Infinity = never. */
  readonly firstHand: number;
  readonly firstKnee: number;
  readonly firstPelvis: number;
  readonly firstHead: number;
  readonly firstTrunk: number;
  /** Did hands/forearms, knees/thighs or the pelvis take load strictly before the head and the trunk touched? */
  readonly protectedFirst: boolean;
  /** Elbow flexion (deg) of the loaded side(s) at the first hand load (min over loaded sides); NaN without hand load. */
  readonly elbowAtLoad: number;
  readonly limitViolationDeg: number;
  /** Seconds from t0 until every part stays below FALL.restSpeed to the end; Infinity when never. */
  readonly timeToRest: number;
  /** A staged (controlled) descent: the recording has descentStage events. Its time to rest is judged from the touchdown. */
  readonly stagedDescent: boolean;
  /** Staged descent: time from the first pelvis / knee / trunk contact until every part stays below restSpeed, s (NaN otherwise). */
  readonly timeToRestFromTouchdown: number;
  readonly residualSpeed: number;
  readonly finalPosture: string;
  /** Lying class from the chest axes ('' when not lying by that rule); used by the lying check alongside the sensor posture. */
  readonly chestLying: string;
  /** The final posture held for the whole rest window. */
  readonly postureStable: boolean;
  readonly maxJointSeparation: number;
  readonly maxPartSpeed: number;
  readonly lowestAboveSurface: number;
  readonly nonFinite: number;
  /** FNV-1a hash of the recorded poses (determinism). */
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

export function posesHash(rec: Recording): string {
  const b = new Uint8Array(rec.poses.buffer, rec.poses.byteOffset, rec.poses.byteLength);
  let h = 0x811c9dc5;
  for (let i = 0; i < b.length; i++) {
    h ^= b[i]!;
    h = Math.imul(h, 0x01000193) >>> 0;
  }
  return h.toString(16).padStart(8, '0');
}

function lowestAbove(rec: Recording, heightAt: (x: number, z: number) => number, i0: number): number {
  if (rec.poses.length === 0) return Number.NaN;
  const B = rec.bodies.length;
  let m = Infinity;
  for (let k = 0; k < B; k++) {
    if (rec.bodies[k]!.role !== 'character') continue;
    for (let i = i0; i < rec.steps; i++) {
      const o = (i * B + k) * 7;
      m = Math.min(m, rec.poses[o + 1]! - heightAt(rec.poses[o]!, rec.poses[o + 2]!));
    }
  }
  return m;
}

export function analyseFall(rec: Recording, heightAt: (x: number, z: number) => number = () => 0): FallAnalysis {
  const N = rec.steps;
  const dt = rec.dt;
  const ev = rec.events.find((e) => e.type === 'fallStart');
  const s0 = ev ? ev.step : -1;
  // a fall: the hand-over marker, and the COM then drops below FALL.fellComHeight above the ground under it (a direct start
  // whose body stays standing, e.g. a collapse in rigid or today mode, is not a fall)
  let minCom = Infinity;
  if (s0 >= 0) {
    const ch = rec.tracks.comHeight;
    for (let i = s0; i < N; i++) if (ch[i]! < minCom) minCom = ch[i]!;
  }
  const fell = s0 >= 0 && minCom < FALL.fellComHeight;
  const i0 = fell ? s0 : N;
  const headF = extra(rec, 'headForce');
  const headImp = extra(rec, 'headImpact');
  const headSpd = extra(rec, 'headSpeed');
  const trunkF = extra(rec, 'trunkForce');
  const iHead = firstAt(headF, i0, N, 1e-4);
  const iTrunk = firstAt(trunkF, i0, N, 1e-4);
  const iHand = firstAt(extra(rec, 'handForce'), i0, N, FALL.loadN);
  const iKnee = firstAt(extra(rec, 'kneeForce'), i0, N, FALL.loadN);
  const iPelvis = firstAt(extra(rec, 'pelvisForce'), i0, N, FALL.loadN);
  const rel = (i: number): number => (i < 0 ? Infinity : (i - i0) * dt);
  // head impact impulse: for every head-contact onset (contact after >= impulseGap without one), the impulse of the force above
  // headRestN in the impulseWindow that starts there; the max over onsets. A head that stays loaded (lying head-down on
  // stairs) is not an impact: only the first impulseWindow after landing counts.
  const W = Math.max(1, Math.round(FALL.impulseWindow / dt));
  const G = Math.max(1, Math.round(FALL.impulseGap / dt));
  let imp = 0;
  if (headF) {
    let last = -Infinity;
    for (let i = i0; i < N; i++) {
      if (headF[i]! <= 0) continue;
      const onset = i - last > G;
      last = i;
      if (!onset) continue;
      let sum = 0;
      for (let k = i; k < Math.min(N, i + W); k++) sum += Math.max(0, headF[k]! - FALL.headRestN);
      if (sum * dt > imp) imp = sum * dt;
    }
  }
  // information: the head carrying load for long (a stall on the head and shoulders): max over 0.5 s windows of the
  // window's minimum head force
  let headSustained = 0;
  if (headF) {
    const W5 = Math.max(1, Math.round(0.5 / dt));
    for (let i = i0; i + W5 <= N; i++) {
      let m = Infinity;
      for (let k = i; k < i + W5; k++) if (headF[k]! < m) m = headF[k]!;
      if (m > headSustained) headSustained = m;
    }
  }
  // information: peak pelvis and head speeds after the hand-over (the injury director's descent limits: 1.2 / 1.8 m/s)
  const peakSpeed = (name: string): number => {
    const B = rec.bodies.length, k = rec.bodies.findIndex((b) => b.role === 'character' && b.name.endsWith('.' + name));
    if (k < 0) return Number.NaN;
    let m = 0;
    for (let i = Math.max(1, i0); i < N; i++) {
      const o = (i * B + k) * 7, q = ((i - 1) * B + k) * 7;
      const v = Math.hypot(rec.poses[o]! - rec.poses[q]!, rec.poses[o + 1]! - rec.poses[q + 1]!, rec.poses[o + 2]! - rec.poses[q + 2]!) / dt;
      if (v > m) m = v;
    }
    return m;
  };
  let spdAt = Number.NaN;
  if (iHead >= 0 && headSpd) spdAt = maxIn(headSpd, Math.max(i0, iHead - 3), iHead + 1);
  const firstProt = Math.min(rel(iHand), rel(iKnee), rel(iPelvis));
  const firstBad = Math.min(rel(iHead), rel(iTrunk));
  // elbow at the first hand load
  let elbow = Number.NaN;
  if (iHand >= 0) {
    // per side: the elbow angle at that side's first load (>= loadN), sides that load within 0.2 s of the first hand load
    const vals: number[] = [];
    const lim = Math.min(N, iHand + Math.round(0.2 / dt));
    for (const [e, h] of [[extra(rec, 'elbowL'), extra(rec, 'handForceL')], [extra(rec, 'elbowR'), extra(rec, 'handForceR')]] as const) {
      const k = firstAt(h, iHand, lim, FALL.loadN);
      if (e && k >= 0) vals.push(e[k]!);
    }
    elbow = vals.length ? Math.min(...vals) : Number.NaN;
  }
  // time to rest
  const mps = rec.tracks.maxPartSpeed;
  let last = -1;
  for (let i = N - 1; i >= i0; i--) if (mps[i]! > FALL.restSpeed) { last = i; break; }
  const timeToRest = !fell ? Number.NaN : last < 0 ? 0 : last >= N - 1 ? Infinity : (last + 1 - i0) * dt;
  const stagedDescent = rec.events.some((e) => e.type === 'descentStage');
  const iTouch = [iPelvis, iKnee, iTrunk].filter((i) => i >= 0).reduce((m, i) => Math.min(m, i), Infinity);
  const timeToRestFromTouchdown = !fell || !stagedDescent ? Number.NaN : !Number.isFinite(iTouch) || last >= N - 1 ? Infinity : last < 0 ? 0 : Math.max(0, (last + 1 - iTouch) * dt);
  const rw = Math.max(1, Math.round(FALL.restWindow / dt));
  const r0 = Math.max(i0, N - rw);
  const residual = maxIn(mps, r0, N);
  const fp = rec.posture[N - 1] ?? 'other';
  // lying by the chest axes (the bodyFall rest class): the sensor's posture classifier calls a body lying along stairs or
  // a slope "seated" (reported to the sensors owner). Lying: the chest's up axis at least ~40 deg from vertical and the
  // COM within FALL.lyingComHeight of the ground; the class is the chest axis that points most down.
  let chestLying = '';
  {
    const B = rec.bodies.length, k = rec.bodies.findIndex((b) => b.role === 'character' && b.name.endsWith('.spine_upper'));
    if (k >= 0 && N > 0) {
      const o = ((N - 1) * B + k) * 7;
      const x = rec.poses[o + 3]!, y = rec.poses[o + 4]!, z = rec.poses[o + 5]!, w = rec.poses[o + 6]!;
      // world y components of the chest's up (0,1,0), forward (0,0,1) and left (1,0,0) axes (rest rotation identity)
      const upY = 1 - 2 * (x * x + z * z), fwY = 2 * (y * z - w * x), lfY = 2 * (x * y + w * z);
      if (upY < FALL.lyingUpY && rec.tracks.comHeight[N - 1]! < FALL.lyingComHeight) {
        chestLying = Math.abs(fwY) >= Math.abs(lfY) ? (fwY < 0 ? 'prone' : 'supine') : (lfY < 0 ? 'side_l' : 'side_r');
      }
    }
  }
  let stable = N > 0;
  for (let i = r0; i < N; i++) if (rec.posture[i] !== fp) { stable = false; break; }
  return {
    fell,
    t0: fell ? s0 * dt : Number.NaN,
    cause: ev?.data && typeof ev.data.cause === 'string' ? ev.data.cause : '',
    headImpactSpeed: fell ? Math.max(0, maxIn(headImp, i0, N)) : Number.NaN,
    headSpeedAtContact: spdAt,
    headImpulse: fell ? imp : Number.NaN,
    headPeakForce: fell ? Math.max(0, maxIn(headF, i0, N)) : Number.NaN,
    headContact: iHead >= 0,
    headSustainedN: fell ? headSustained : Number.NaN,
    pelvisPeakSpeed: fell ? peakSpeed('pelvis') : Number.NaN,
    headPeakSpeed: fell ? peakSpeed('head') : Number.NaN,
    trunkImpactSpeed: fell ? Math.max(0, maxIn(extra(rec, 'trunkImpact'), i0, N)) : Number.NaN,
    firstHand: rel(iHand), firstKnee: rel(iKnee), firstPelvis: rel(iPelvis), firstHead: rel(iHead), firstTrunk: rel(iTrunk),
    protectedFirst: firstProt < firstBad,
    elbowAtLoad: elbow,
    limitViolationDeg: maxIn(rec.tracks.maxLimitViolationDeg, i0, N),
    timeToRest,
    stagedDescent,
    timeToRestFromTouchdown,
    residualSpeed: residual,
    finalPosture: fp,
    chestLying,
    postureStable: stable,
    maxJointSeparation: maxIn(rec.tracks.maxJointSeparation, 0, N),
    maxPartSpeed: maxIn(mps, 0, N),
    lowestAboveSurface: lowestAbove(rec, heightAt, 0),
    nonFinite: countNonFinitePoses(rec) + countNonFinite(rec, 'maxPartSpeed'),
    hash: posesHash(rec),
  };
}

/** The phase 3 checks of one run. A run without a fall gets only the sanity checks and an informational outcome line. */
export function fallChecks(_rec: Recording, a: FallAnalysis): Check[] {
  const out: Check[] = [
    expectAtMost('sanity: non-finite values', a.nonFinite, 0, 'values'),
    expectAtMost('sanity: max joint separation', a.maxJointSeparation, FALL.maxJointSeparation, 'm'),
    expectAtMost('sanity: max part speed', a.maxPartSpeed, FALL.maxPartSpeed, 'm/s'),
    expectAtLeast('sanity: lowest body origin above local surface', a.lowestAboveSurface, FALL.floorY, 'm'),
  ];
  if (!a.fell && a.stagedDescent) {
    // a staged (voluntary) descent that never reaches the ground has stalled; it is not a recovered balance
    out.push(expectTrue('staged descent reached the ground', false));
    return out;
  }
  if (!a.fell) {
    out.push({ name: 'outcome: no fall (balance recovered) - not judged as a fall', pass: true, value: 0, limit: 0, unit: '', op: '==' });
    return out;
  }
  out.push(
    expectAtMost('head impact speed (max contact approach speed)', a.headImpactSpeed, FALL.headImpactSpeed, 'm/s'),
    expectAtMost(`head impact impulse (max over ${FALL.impulseWindow} s)`, a.headImpulse, FALL.headImpulse, 'N·s'),
    expectTrue(`hands/knees/pelvis took load (>= ${FALL.loadN} N) before head and trunk touched`, a.protectedFirst),
    expectAtMost('peak joint-limit violation during the fall', a.limitViolationDeg, FALL.limitViolationDeg, 'deg'),
    ...(a.stagedDescent
      ? [
          expectAtMost('time to rest after touchdown (staged descent: from the first pelvis/knee/trunk contact)', a.timeToRestFromTouchdown, FALL.timeToRest, 's'),
          expectAtMost('staged descent duration (call to rest)', a.timeToRest, FALL.descentDuration, 's'),
        ]
      : [expectAtMost('time to rest (all parts < 0.1 m/s)', a.timeToRest, FALL.timeToRest, 's')]),
    expectAtMost('residual motion (max part speed, last 1 s)', a.residualSpeed, FALL.residualSpeed, 'm/s'),
    expectTrue(`final posture lying (${a.finalPosture}${a.chestLying && !(LYING as readonly string[]).includes(a.finalPosture) ? `, chest axes: ${a.chestLying}` : ''})`, (LYING as readonly string[]).includes(a.finalPosture) || a.chestLying !== ''),
    expectTrue('final posture stable over the last 1 s', a.postureStable),
  );
  if (Number.isFinite(a.elbowAtLoad)) out.push(expectAtLeast('elbow not locked when the hands take load (min flexion)', a.elbowAtLoad, FALL.elbowMinDeg, 'deg'));
  return out;
}

/** Wounded-leg measures from the woundProbe tracks (injKnee, injKneeDrive, jointRelSpeed), from the hand-over marker on. */
export interface WoundAnalysis {
  readonly takenOver: boolean;
  /** Max estimated active extension drive of the injured knee (N·m). */
  readonly maxDrive: number;
  /** Max injured-knee extension speed (deg/s); extension (deg: knee at hand-over minus its minimum within
   * WOUND.extensionWindow after); drift (deg: knee at hand-over minus its minimum over the whole remaining recording). */
  readonly maxExtensionSpeed: number;
  readonly extension: number;
  readonly drift: number;
  readonly kneeAtHandover: number;
  /** Max relative joint angular speed in the snap window after the hand-over (rad/s) and in the same window before it. */
  readonly snap: number;
  readonly snapBefore: number;
}

export function analyseWound(rec: Recording): WoundAnalysis {
  const N = rec.steps, dt = rec.dt, x = rec.tracks.extra;
  const s0 = rec.events.find((e) => e.type === 'fallStart')?.step ?? -1;
  const k = x.injKnee, d = x.injKneeDrive, js = x.jointRelSpeed;
  if (s0 < 0 || !k || !d || !js) return { takenOver: false, maxDrive: 0, maxExtensionSpeed: 0, extension: 0, drift: 0, kneeAtHandover: Number.NaN, snap: 0, snapBefore: 0 };
  let maxDrive = 0, maxV = 0, minK = Infinity, minW = Infinity;
  const iW = s0 + Math.round(WOUND.extensionWindow / dt);
  for (let i = s0 + 1; i < N; i++) {
    if (d[i]! > maxDrive) maxDrive = d[i]!;
    const v = (k[i - 1]! - k[i]!) / dt;
    if (v > maxV) maxV = v;
    if (k[i]! < minK) minK = k[i]!;
    if (i <= iW && k[i]! < minW) minW = k[i]!;
  }
  const W = Math.round(WOUND.snapWindow / dt);
  return {
    takenOver: true, maxDrive, maxExtensionSpeed: maxV, extension: Math.max(0, k[s0]! - minW), drift: Math.max(0, k[s0]! - minK), kneeAtHandover: k[s0]!,
    snap: maxIn(js, s0 + 1, Math.min(N, s0 + 1 + W)), snapBefore: maxIn(js, Math.max(0, s0 - W), s0),
  };
}

export function woundChecks(rec: Recording): Check[] {
  const a = analyseWound(rec);
  return [
    expectTrue('wounded leg: the fall was taken over at balanceLost', a.takenOver),
    expectAtMost('wounded leg: injured knee active extension drive (max, from hand-over)', a.maxDrive, WOUND.maxExtensionDrive, 'N·m'),
    expectAtMost(`wounded leg: injured knee extension past its hand-over angle within ${WOUND.extensionWindow} s (${a.kneeAtHandover.toFixed(0)} deg)`, a.extension, WOUND.maxExtension, 'deg'),
    expectAtMost(`wounded leg: injured knee passive drift past its hand-over angle, whole recording (${a.kneeAtHandover.toFixed(0)} deg)`, a.drift, WOUND.maxPassiveDrift, 'deg'),
    expectAtMost('wounded leg: injured knee extension speed (max, from hand-over)', a.maxExtensionSpeed, WOUND.maxExtensionSpeed, 'deg/s'),
    expectAtMost(`wounded leg: no snap at the take-over (max leg/spine/neck joint relative speed in ${WOUND.snapWindow} s; ${a.snapBefore.toFixed(1)} before)`, a.snap, WOUND.maxSnap, 'rad/s'),
  ];
}

export interface KnockoutAnalysis {
  /** A knockout marker was recorded (scenario: `knockout`). */
  readonly knockedOut: boolean;
  /** Knockout time (s), NaN without one. */
  readonly tKO: number;
  /** Largest commanded tone (tone · toneScale, any joint) and assist count from KO.releaseAfter after the knockout on. */
  readonly maxTone: number;
  readonly maxAssists: number;
  /** Time (s) from the knockout until every part stayed below KO.restSpeed / KO.restAngSpeed for KO.restHold; Infinity = never. */
  readonly restAfter: number;
  /** Largest part speed (m/s) and angular speed (rad/s) over the last KO.quietWindow of the run. */
  readonly quietSpeed: number;
  readonly quietAngSpeed: number;
  /** Chest height at the end (m). */
  readonly chestY: number;
  readonly nonFinite: number;
}

/** Knockout family: measured from the `knockout` marker and the knockout probe tracks (koTone, koAssists, koAngSpeed, koChestY). */
export function analyseKnockout(rec: Recording): KnockoutAnalysis {
  const N = rec.steps, dt = rec.dt, x = rec.tracks.extra, v = rec.tracks.maxPartSpeed;
  const sK = rec.events.find((e) => e.type === 'knockout')?.step ?? -1;
  const tone = x.koTone, as = x.koAssists, w = x.koAngSpeed, cy = x.koChestY;
  const nonFinite = countNonFinitePoses(rec) + countNonFinite(rec, 'maxPartSpeed');
  if (sK < 0 || !tone || !as || !w || !cy) return { knockedOut: false, tKO: Number.NaN, maxTone: Number.NaN, maxAssists: Number.NaN, restAfter: Infinity, quietSpeed: Number.NaN, quietAngSpeed: Number.NaN, chestY: Number.NaN, nonFinite };
  const i0 = Math.min(N, sK + Math.round(KO.releaseAfter / dt));
  const hold = Math.round(KO.restHold / dt);
  let restAfter = Infinity, run = 0;
  for (let i = sK; i < N; i++) {
    run = v[i]! < KO.restSpeed && w[i]! < KO.restAngSpeed ? run + 1 : 0;
    if (run >= hold) { restAfter = (i - hold + 1 - sK) * dt; break; }
  }
  const q0 = Math.max(sK, N - Math.round(KO.quietWindow / dt));
  return {
    knockedOut: true, tKO: sK * dt, maxTone: maxIn(tone, i0, N), maxAssists: maxIn(as, i0, N), restAfter,
    quietSpeed: maxIn(v, q0, N), quietAngSpeed: maxIn(w, q0, N), chestY: cy[N - 1]!, nonFinite,
  };
}

export function koChecks(rec: Recording): Check[] {
  const a = analyseKnockout(rec);
  return [
    expectTrue('knockout: consciousness went to 0 during the run', a.knockedOut),
    expectAtMost(`knockout: no joint commanded any tone from ${KO.releaseAfter} s after the knockout (max tone x toneScale)`, a.maxTone, 0),
    expectAtMost(`knockout: no assist from ${KO.releaseAfter} s after the knockout`, a.maxAssists, 0),
    expectAtMost(`knockout: at rest (every part < ${KO.restSpeed} m/s and < ${KO.restAngSpeed} rad/s for ${KO.restHold} s) within`, a.restAfter, KO.restWithin, 's'),
    expectAtMost(`knockout: no jitter, max part speed over the last ${KO.quietWindow} s`, a.quietSpeed, KO.quietSpeed, 'm/s'),
    expectAtMost(`knockout: no jitter, max part angular speed over the last ${KO.quietWindow} s`, a.quietAngSpeed, KO.quietAngSpeed, 'rad/s'),
    expectAtMost('knockout: slumped, chest height at the end', a.chestY, KO.maxChestY, 'm'),
    expectAtMost('knockout: finite poses and speeds', a.nonFinite, 0),
  ];
}
