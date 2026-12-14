/**
 * Phase 4 judge: per-run checks from the recording (tracks + events) against targets.ts. Cross-run checks
 * (impulse scaling, distinct signatures per zone) are made by the report from the `info:` values emitted here
 * (info checks always pass; they carry a measured number).
 */
import { legacyPartName } from '../../../rig/variants.js';
import { FIXED_DT } from '../../../core/types.js';
import { INJURY_DEFAULTS, INJURY_STAGES } from '../../../behaviours/library/injury/model.js';
import { ZONE_SPECS, KIND_SPECS } from '../../../behaviours/library/injury/zones.js';
import { expectAtLeast, expectAtMost, expectEqual, expectTrue } from '../../checks.js';
import { countNonFinite, countNonFinitePoses } from '../../metrics.js';
import type { Check, RecordedEvent, Recording } from '../../types.js';
import { ARTERIAL, BLEED, CLUTCH, LEG_GONE, WALK_BLEED, TWO_HAND, HOLD_LONG, HOLD_STEP, REACT, travelOf } from './targets.js';
import type { Phase4Spec } from './scenarios.js';

const info = (name: string, value: number, unit = ''): Check => ({ name: `info: ${name}`, pass: true, value, limit: Number.NaN, unit, op: '==' });

function track(rec: Recording, name: string): Float32Array {
  const t = rec.tracks.extra[name];
  if (!t) throw new Error(`phase4 judge: missing track ${name}`);
  return t;
}
const stepOf = (t: number): number => Math.round(t / FIXED_DT);

/** max over [a, b) of f(i) (clamped to the recording). */
function maxOver(n: number, a: number, b: number, f: (i: number) => number): number {
  let m = -Infinity;
  for (let i = Math.max(0, a); i < Math.min(n, b); i++) { const v = f(i); if (v > m) m = v; }
  return m;
}

/** Joint tracks whose peak excursion in the reaction window forms a hit's signature (deg). */
export const SIG_TRACKS = ['lumF', 'lumR', 'thoF', 'thoR', 'thoL', 'neckF', 'neckL', 'kneeL', 'kneeR', 'hipFL', 'hipFR', 'ankL', 'ankR', 'shFL', 'shFR', 'shAL', 'shAR'];

const injEvents = (rec: Recording, type: string): RecordedEvent[] => rec.events.filter((e) => e.type === `inj:${type}`);

/** Expected zone of a scripted hit (the judge's own mapping, independent of zoneOf). */
function expectedZone(part: string, from: string): string {
  if (part === 'spine_upper') return from === 'back' ? 'upperBack' : 'chest';
  if (part === 'spine_lower') return from === 'back' ? 'lowerBack' : 'abdomen';
  if (part === 'spine_thoracic') return from === 'back' ? 'upperBack' : 'chest'; // spine4 variant bodies
  if (part === 'spine_lumbar') return from === 'back' ? 'lowerBack' : 'abdomen';
  if (part.startsWith('thigh')) return 'thigh';
  if (part.startsWith('upperarm')) return 'upperArm';
  if (part.startsWith('hand')) return 'hand';
  return part;
}

export function eventChecks(rec: Recording, spec: Phase4Spec): Check[] {
  const out: Check[] = [];
  const woundHits = spec.hits.filter((h) => !h.push);
  const hits = injEvents(rec, 'hit'), wounds = injEvents(rec, 'wound'), bleeds = injEvents(rec, 'bleedStart'), dead = injEvents(rec, 'dead');
  out.push(expectEqual('events: one hit event per hit', hits.length, woundHits.length, 'events'));
  out.push(expectEqual('events: one wound event per hit', wounds.length, woundHits.length, 'events'));
  // order: every wound right after its hit, every bleedStart after its wound, ids unique
  let orderBad = 0, payloadBad = 0;
  const idx = (e: RecordedEvent): number => rec.events.indexOf(e);
  hits.forEach((h, i) => {
    const w = wounds[i];
    if (!w || idx(w) < idx(h) || w.data?.['wound.id'] !== h.data?.woundId) orderBad++;
    const s = woundHits[i];
    // spine4 variant: a hit named on today's spine_lower / spine_upper lands on the half holding the entry point (same zone)
    const hp = h.data?.part, hpL = typeof hp === 'string' ? legacyPartName(hp) : hp;
    if (!s || (hp !== s.part && hpL !== s.part) || h.data?.zone !== (s.zone ?? expectedZone(s.part, s.from)) || h.data?.kind !== s.kind || Math.abs(Number(h.data?.impulse) - s.impulse) > 1e-9) payloadBad++;
  });
  const bleedIds = new Set<number>();
  for (const b of bleeds) {
    const id = Number(b.data?.woundId);
    const w = wounds.find((x) => x.data?.['wound.id'] === id);
    if (!w || idx(w) > idx(b)) orderBad++;
    if (bleedIds.has(id)) orderBad++;
    bleedIds.add(id);
  }
  out.push(expectEqual('events: order (wound after hit, bleedStart after wound, once per wound)', orderBad, 0, 'violations'));
  out.push(expectEqual('events: hit payload (part, zone, kind, impulse)', payloadBad, 0, 'violations'));
  out.push(expectAtMost('events: dead at most once', dead.length, 1, 'events'));
  // stage chain: each change starts where the previous ended; no stage entered twice without a 'conscious'
  const stages = injEvents(rec, 'stageChanged');
  let prev = 'healthy', chainBad = 0;
  const seen = new Set<string>(['healthy']);
  const reversals = injEvents(rec, 'conscious').length;
  for (const s of stages) {
    if (s.data?.from !== prev) chainBad++;
    const to = String(s.data?.to);
    if (seen.has(to) && reversals === 0) chainBad++;
    seen.add(to);
    prev = to;
  }
  out.push(expectEqual('events: stage chain consistent, each stage entered once', chainBad, 0, 'violations'));
  // hand events: every 'reached' / 'lost' / 'unreachable' / 'timeout' / 'released' follows a 'start' for that wound
  const started = new Set<number>();
  let handBad = 0;
  for (const e of injEvents(rec, 'hand')) {
    const id = Number(e.data?.woundId), st = String(e.data?.state);
    if (st === 'start') started.add(id); else if (!started.has(id)) handBad++;
  }
  out.push(expectEqual('events: hand events follow a start for their wound', handBad, 0, 'violations'));
  out.push(info('balance lost after the first hit (the body fell)', rec.events.filter((e) => e.type === 'balanceLost' && e.step >= stepOf(spec.hits[0]!.t)).length));
  out.push(info('hand timeouts (a reach with no reached / unreachable in time)', injEvents(rec, 'hand').filter((e) => e.data?.state === 'timeout').length));
  return out;
}

export function sanity(rec: Recording, spec: Phase4Spec): Check[] {
  const hitSteps = spec.hits.map((h) => stepOf(h.t));
  const ms = rec.tracks.maxPartSpeed;
  let peak = 0;
  for (let i = 0; i < ms.length; i++) {
    if (hitSteps.some((h) => i >= h && i < h + 12)) continue;
    if (ms[i]! > peak) peak = ms[i]!;
  }
  const knockdown = spec.kind === 'knockout' || spec.kind === 'instant';
  return [
    expectEqual('sanity: non-finite poses / tracks', countNonFinitePoses(rec) + countNonFinite(rec, 'maxPartSpeed') + countNonFinite(rec, 'comHeight'), 0, 'values'),
    expectAtMost('sanity: max joint separation', Math.max(...rec.tracks.maxJointSeparation), REACT.maxJointSeparation, 'm'),
    // a knocked-down body falls: its parts reach fall speeds (judged by the descent checks where it matters)
    ...(knockdown ? [info('peak part speed outside the hit windows', peak, 'm/s')] : [expectAtMost('sanity: peak part speed outside the 0.2 s after each hit', peak, REACT.maxPartSpeed, 'm/s')]),
  ];
}

function reactionChecks(rec: Recording, spec: Phase4Spec): Check[] {
  const out: Check[] = [];
  const h = spec.hits[0]!, H = stepOf(h.t), n = rec.steps, W = stepOf(REACT.window), b = H - 1;
  const d = travelOf(h.from);
  const T = (name: string): Float32Array => track(rec, name);
  const comX = T('comX'), comZ = T('comZ');
  const sX = T('struckX'), sZ = T('struckZ'), I0 = stepOf(REACT.initialWindow);
  const initial = (sX[H + I0]! - sX[b]!) * d[0] + (sZ[H + I0]! - sZ[b]!) * d[2];
  out.push(expectAtLeast(`reaction: struck part moves along the hit (${REACT.initialWindow} s)`, initial, REACT.initialMin, 'm'));
  out.push(info('struck part displacement along the hit', initial, 'm'));
  const along = (comX[H + 18]! - comX[b]!) * d[0] + (comZ[H + 18]! - comZ[b]!) * d[2];
  out.push(info('COM displacement along the hit at 0.3 s', along, 'm'));
  const delta = (name: string) => { const t = T(name), base = t[b]!; return (i: number): number => t[i]! - base; };
  const peakAbs = (name: string): number => { const f = delta(name); return maxOver(n, H, H + W, (i) => Math.abs(f(i))); };
  const sig = SIG_TRACKS;
  for (const s of sig) out.push(info(`signature ${s}`, peakAbs(s), 'deg'));
  const trunkF = (i: number): number => delta('lumF')(i) + delta('thoF')(i);
  const trunkR = (i: number): number => delta('lumR')(i) + delta('thoR')(i);
  const hitMark = rec.events.find((e) => e.type === 'p4hit');
  const zone = String(hitMark?.data?.zone ?? '');
  const label = spec.label ?? '';
  if (label === 'chest' || label === 'abdomen') {
    // moment of the impulse about the body's vertical axis (through the COM): sign of the expected turn
    const px = Number(hitMark?.data?.x) - comX[b]!, pz = Number(hitMark?.data?.z) - comZ[b]!;
    const my = pz * d[0] - px * d[2];
    if (Math.abs(my) >= 0.03 && (zone === 'chest' || zone === 'upperBack')) {
      const turn = maxOver(n, H, H + W, (i) => Math.sign(my) * trunkR(i));
      out.push(expectAtLeast('reaction: trunk turns with the moment of the hit (lumbar + thoracic rotation)', turn, REACT.trunkTurnMin, 'deg'));
    }
    if (zone === 'chest' && h.from === 'front') out.push(expectAtLeast('reaction: frontal chest hit extends the trunk', maxOver(n, H, H + W, (i) => -trunkF(i)), REACT.chestExtendMin, 'deg'));
    if (zone === 'upperBack' || zone === 'lowerBack') out.push(expectAtLeast('reaction: back hit arches the trunk', maxOver(n, H, H + W, (i) => -trunkF(i)), REACT.chestExtendMin, 'deg'));
    if (zone === 'abdomen' && h.from === 'front') out.push(expectAtLeast('reaction: abdomen hit folds forward (after the push-back)', maxOver(n, H, H + stepOf(1.2), trunkF), REACT.abdomenFoldMin, 'deg'));
  }
  const legLabel = label === 'thigh' || label === 'knee' || label === 'shin' || label === 'foot';
  if (legLabel) {
    // the struck leg (all scripted leg hits are on the left) gives and unloads
    const K = stepOf(REACT.kneeWindow), U = stepOf(REACT.unloadWindow);
    out.push(expectAtLeast('reaction: struck knee gives (its own flexion gain)', maxOver(n, H, H + K, delta('kneeL')), REACT.kneeGainMin, 'deg'));
    out.push(info('knee gain struck minus other', maxOver(n, H, H + K, delta('kneeL')) - maxOver(n, H, H + K, delta('kneeR')), 'deg'));
    const lL = T('loadL');
    let minShare = 1;
    for (let i = H; i < Math.min(n, H + U); i++) if (lL[i]! < minShare) minShare = lL[i]!;
    out.push(expectAtMost(`reaction: struck foot unloads (load share within ${REACT.unloadWindow} s)`, minShare, REACT.unloadMax, ''));
    if (label === 'thigh') {
      // settled standing: both feet down, from 1 s after the hit and 1 s after the last foot landing (a recovery step
      // landing on the spared foot loads it for seconds: the balance's drift back is slow by design)
      const cL = T('contactL'), cR = T('contactR');
      let last = H;
      for (const e of rec.events) if (e.type === 'footDown' && e.step > last) last = e.step;
      const from = Math.max(H, last) + stepOf(REACT.settleAfter);
      // judged over the last settleMinTime s of it: the share glides there (0.5 / s, and slower off a foot a step landed on)
      let k = 0;
      for (let i = from; i < n; i++) if (cL[i]! > 0 && cR[i]! > 0) k++;
      out.push(info('leg wound: settled standing frames', k));
      const want = stepOf(REACT.settleMinTime);
      let s = 0, m = 0;
      for (let i = n - 1; i >= from && m < want; i--) if (cL[i]! > 0 && cR[i]! > 0) { s += lL[i]!; m++; }
      if (k >= want) out.push(expectAtMost('leg wound: struck foot load share (settled standing, its last second)', s / m, REACT.legLoadMax, ''));
      else out.push(info('leg wound: not settled long enough to judge the load share (frames)', k));
    }
  }
  if (label === 'shoulder' || label === 'upperBack') {
    const px = Number(hitMark?.data?.x) - comX[b]!, pz = Number(hitMark?.data?.z) - comZ[b]!;
    const my = pz * d[0] - px * d[2];
    if (Math.abs(my) >= 0.03) out.push(expectAtLeast('reaction: trunk turns with the moment of the hit (lumbar + thoracic rotation)', maxOver(n, H, H + W, (i) => Math.sign(my) * trunkR(i)), REACT.trunkTurnMin, 'deg'));
  }
  if (label === 'shoulder') {
    const exc = (f: string, a: string): number => { const df = delta(f), da = delta(a); return maxOver(n, H, H + W, (i) => Math.hypot(df(i), da(i))); };
    out.push(expectAtLeast('reaction: struck shoulder thrown (excursion beyond the other shoulder)', exc('shFL', 'shAL') - exc('shFR', 'shAR'), REACT.shoulderDiffMin, 'deg'));
  }
  if (label === 'upperBack' || label === 'lowerBack') {
    out.push(expectAtLeast('reaction: back hit arches the trunk', maxOver(n, H, H + W, (i) => -trunkF(i)), REACT.chestExtendMin, 'deg'));
    const S6 = stepOf(0.6);
    out.push(expectAtLeast('reaction: back hit staggers forward (COM along the hit at 0.6 s)', (comX[H + S6]! - comX[b]!) * d[0] + (comZ[H + S6]! - comZ[b]!) * d[2], REACT.staggerMin, 'm'));
  }
  if (label === 'buttock') out.push(expectAtLeast('reaction: buttock hit extends the struck hip', maxOver(n, H, H + W, (i) => -delta('hipFL')(i)), REACT.hipExtendMin, 'deg'));
  if (label === 'pelvis') {
    out.push(expectAtLeast('reaction: pelvis hit folds forward', maxOver(n, H, H + stepOf(1.2), trunkF), REACT.pelvisFoldMin, 'deg'));
    out.push(expectAtLeast('reaction: pelvis hit bends both knees', Math.min(maxOver(n, H, H + W, delta('kneeL')), maxOver(n, H, H + W, delta('kneeR'))), REACT.pelvisKneeMin, 'deg'));
  }
  if (label === 'neck') out.push(expectAtLeast('reaction: neck hit tucks the chin (neck flexion)', maxOver(n, H + stepOf(0.15), H + W, delta('neckF')), REACT.neckTuckMin, 'deg'));
  if (label === 'arm') {
    const exc = (f: string, a: string): number => { const df = delta(f), da = delta(a); return maxOver(n, H, H + W, (i) => Math.hypot(df(i), da(i))); };
    out.push(expectAtLeast('reaction: struck shoulder thrown (excursion beyond the other shoulder)', exc('shFL', 'shAL') - exc('shFR', 'shAR'), REACT.shoulderDiffMin, 'deg'));
  }
  if (label === 'head') {
    const nk = Math.max(peakAbs('neckF'), peakAbs('neckL'));
    out.push(expectAtLeast('reaction: head hit snaps the neck (with the impulse)', nk, REACT.neckPerNs * h.impulse, 'deg'));
  }
  return out;
}

function reachChecks(rec: Recording, spec: Phase4Spec): Check[] {
  const h = spec.hits[0]!, H = stepOf(h.t);
  const w = injEvents(rec, 'wound')[0];
  const sev = Number(w?.data?.['wound.severity'] ?? 0);
  const stage = track(rec, 'stage');
  let unconscious = false;
  for (let i = H; i < rec.steps; i++) if (stage[i]! >= 5) unconscious = true;
  if (sev < 0.1 || unconscious) return [info('no hand to wound expected (severity < 0.1, or unconscious / dead)', sev)];
  const reach = rec.events.filter((e) => e.source.includes('armReach'));
  const reached = reach.find((e) => e.type === 'reached' && e.step >= H);
  const declined = reach.find((e) => (e.type === 'unreachable' || e.type === 'assistNeeded') && e.step >= H)
    ?? rec.events.find((e) => e.type === 'inj:hand' && e.data?.state === 'timeout' && e.step >= H)
    // the body fell (balanceLost → the falls module owns every joint): the director releases the hand and says so
    ?? rec.events.find((e) => e.type === 'inj:hand' && e.data?.state === 'released' && e.step >= H && rec.events.some((f) => f.type === 'balanceLost' && f.step >= H && f.step <= e.step));
  if (!reached) {
    const why = declined ? (declined.type === 'inj:hand' ? `hand ${String(declined.data?.state)}` : declined.type) : 'silent miss';
    return [expectTrue(`hand to wound: reached, or reported unreachable / timed out / released by a fall (${why})`, !!declined)];
  }
  const t = (reached.step - H) * FIXED_DT;
  // the first attempt reported unreachable / timed out, and a retry (back-off) got there later: the first attempt is
  // judged as declared (as before retries existed); the retry's time is reported
  const retried = !!declined && declined.step < reached.step;
  const hw = track(rec, 'handWound');
  let on = 0, k = 0;
  for (let i = reached.step; i < rec.steps; i++) { const v = hw[i]!; if (!Number.isFinite(v)) continue; k++; if (v <= REACT.holdDist) on++; }
  return [
    retried ? info('hand to wound: first attempt declared, reached on a retry at', t, 's') : expectAtMost('hand to wound: reached within', t, spec.label === 'knee' || spec.label === 'shin' || spec.label === 'foot' ? REACT.reachWithinLowerLeg : REACT.reachWithin, 's'),
    expectAtLeast(`hand to wound: share of frames within ${REACT.holdDist * 100} cm after reaching`, k > 0 ? on / k : 0, REACT.holdShare, ''),
  ];
}

function bleedChecks(rec: Recording, spec: Phase4Spec): Check[] {
  const out: Check[] = [];
  const h = spec.hits[0]!, H = stepOf(h.t);
  const cfg = { ...INJURY_DEFAULTS, ...(spec.config ?? {}) };
  const sev = h.damage ?? Math.min(1, h.impulse / KIND_SPECS[h.kind].refImpulse);
  const rate = ZONE_SPECS.thigh.bleed * KIND_SPECS[h.kind].bleed * sev * cfg.timeScale;
  const lossU = cfg.hypoFull + (1 - cfg.unconsciousAt) * (cfg.hypoZero - cfg.hypoFull);
  const expect: [string, number][] = [['weakening', cfg.weakLoss], ['sinking', cfg.sinkLoss], ['downed', cfg.downedLoss], ['unconscious', lossU], ['dead', cfg.deathLoss]];
  const stages = injEvents(rec, 'stageChanged');
  // the update after step i advances the model to (i + 1)·dt − hitTime after the hit (the hit is applied before step H)
  for (const [name, loss] of expect) {
    const tExp = (loss * cfg.bloodVolume) / rate;
    const e = stages.find((s) => s.data?.to === name);
    const tAct = e ? (e.step + 1 - H) * FIXED_DT : Number.NaN;
    out.push(expectEqual(`bleed-out: '${name}' at ${tExp.toFixed(2)} s after the hit`, tAct, tExp, 's', BLEED.stageTol));
  }
  const sink = stages.find((s) => s.data?.to === 'sinking');
  const S0 = sink ? sink.step : H;
  const ps = track(rec, 'pelvisSpd'), hs = track(rec, 'headSpd'), hy = track(rec, 'headY');
  const n = rec.steps;
  out.push(expectAtLeast('bleed-out: still standing when sinking begins (pelvis height)', track(rec, 'pelvisY')[S0]!, BLEED.standingPelvisMin, 'm'));
  out.push(expectAtMost('descent: peak pelvis speed from sinking on', maxOver(n, S0, n, (i) => ps[i]!), BLEED.pelvisSpeedMax, 'm/s'));
  out.push(expectAtMost('descent: peak head speed from sinking on', maxOver(n, S0, n, (i) => hs[i]!), BLEED.headSpeedMax, 'm/s'));
  let impact = Number.NaN;
  for (let i = S0; i < n; i++) if (hy[i]! < 0.15) { impact = hs[i]!; break; }
  out.push(expectAtMost('descent: head speed on reaching the ground (head below 0.15 m)', Number.isFinite(impact) ? impact : 0, BLEED.headImpactMax, 'm/s'));
  const py = track(rec, 'pelvisY');
  out.push(expectAtMost('bleed-out: on the ground at the end (pelvis height)', py[n - 1]!, BLEED.finalPelvisMax, 'm'));
  out.push(...heldUntilDown(rec, spec));
  out.push(...finalPassive(rec));
  return out;
}

/** Pressure held from the first contact until the body goes down (downed stage, the fall layer's start, or the end of the run). */
function heldUntilDown(rec: Recording, spec: Phase4Spec): Check[] {
  const H = stepOf(spec.hits[0]!.t);
  const first = rec.events.find((e) => e.type === 'inj:hand' && e.data?.state === 'reached' && e.step >= H);
  const down = rec.events.find((e) => e.step >= H && ((e.type === 'inj:stageChanged' && (e.data?.to === 'downed' || e.data?.to === 'unconscious' || e.data?.to === 'dead')) || e.type === 'fallStart'));
  // a voluntary let-go (the wound stopped bleeding: a clotted hand wound, a bruise) also ends the hold legitimately
  const letGo = rec.events.find((e) => e.type === 'inj:hand' && e.data?.state === 'letGo' && e.step >= H);
  const end = Math.min(down ? down.step : rec.steps, letGo ? letGo.step : rec.steps);
  const pr = track(rec, 'pressure');
  let on = 0, k = 0;
  if (first) for (let i = first.step; i < end; i++) { k++; if (pr[i]! > 0) on++; }
  const perWound = new Map<number, number>();
  for (const e of rec.events) if (e.type === 'inj:hand' && e.data?.state === 'reached' && e.step >= H && e.step < end) { const id = Number(e.data?.woundId); perWound.set(id, (perWound.get(id) ?? 0) + 1); }
  let maxReached = 0;
  for (const v of perWound.values()) maxReached = Math.max(maxReached, v);
  const offs = rec.events.filter((e) => e.type === 'inj:hand' && e.step >= H && e.step < end && (e.data?.state === 'lost' || e.data?.state === 'timeout' || e.data?.state === 'unreachable')).length;
  return [
    info('hold: seconds from first contact to going down', first ? (end - first.step) * FIXED_DT : 0, 's'),
    info('hold: hand lost / timed out / unreachable events before going down', offs),
    expectAtLeast('hold: share of frames pressing, from first contact until going down', k > 0 ? on / k : 0, spec.armHold ? HOLD_LONG.armPressureShareMin : HOLD_LONG.pressureShareMin, ''),
    expectAtMost('hold: most reached events on one wound before going down (no on/off cycling)', maxReached, HOLD_LONG.reachedPerWoundMax, ''),
  ];
}

function twoHandChecks(rec: Recording, spec: Phase4Spec): Check[] {
  const out: Check[] = [];
  const T = TWO_HAND, H = stepOf(spec.hits[0]!.t);
  const hand = rec.events.filter((e) => e.type === 'inj:hand' && e.step >= H);
  const share = (tr: string, a: number, b: number): number => { const v = track(rec, tr); let on = 0, k = 0; for (let i = a; i < b; i++) { k++; if (v[i]! > 0) on++; } return k > 0 ? on / k : 0; };
  const shareAt = (tr: string, a: number, b: number, min: number): number => { const v = track(rec, tr); let on = 0, k = 0; for (let i = a; i < b; i++) { k++; if (v[i]! >= min) on++; } return k > 0 ? on / k : 0; };
  const firstReach = hand.find((e) => e.data?.state === 'reached');
  switch (spec.expect) {
    case 'both': {
      const start = hand.find((e) => e.data?.state === 'start');
      out.push(expectEqual('two hands: the first hold is with both hands', start?.data?.hand === 'both' ? 1 : 0, 1, ''));
      const rl = hand.find((e) => e.data?.state === 'reached' && e.data?.hand === 'left'), rr = hand.find((e) => e.data?.state === 'reached' && e.data?.hand === 'right');
      const tBoth = rl && rr ? (Math.max(rl.step, rr.step) - H) * FIXED_DT : Number.NaN;
      out.push(info('two hands: both on the wound at', tBoth, 's'));
      out.push(expectAtMost('two hands: both hands reached within', Number.isFinite(tBoth) ? tBoth : 1e9, T.bothWithin, 's'));
      if (firstReach) {
        out.push(expectAtLeast('two hands: share of frames pressing, first contact to the end', share('pressure', firstReach.step, rec.steps), T.pressShareMin, ''));
        out.push(info('two hands: share of frames with both hands pressing', shareAt('pressHands', firstReach.step, rec.steps, 2)));
      }
      break;
    }
    case 'single': {
      out.push(expectEqual('one hand: no two-hand hold on a standing thigh wound', hand.some((e) => e.data?.hand === 'both') ? 1 : 0, 0, ''));
      if (firstReach) out.push(expectAtLeast('one hand: share of frames pressing, first contact to the end', share('pressure', firstReach.step, rec.steps), T.pressShareMin, ''));
      else out.push(expectTrue('one hand: reached', false));
      break;
    }
    case 'split': {
      const reached = hand.filter((e) => e.data?.state === 'reached');
      const byWound = new Map<number, RecordedEvent>();
      for (const e of reached) { const id = Number(e.data?.woundId); if (!byWound.has(id)) byWound.set(id, e); }
      const firsts = [...byWound.values()];
      const hands = new Set(firsts.map((e) => String(e.data?.hand)));
      const t2 = firsts.length >= 2 ? (Math.max(...firsts.map((e) => e.step)) - H) * FIXED_DT : Number.NaN;
      out.push(info('split: both wounds held at', t2, 's'));
      out.push(expectEqual('split: two wounds, one hand each (wounds reached by different hands)', firsts.length >= 2 && hands.size >= 2 ? 1 : 0, 1, ''));
      out.push(expectAtMost('split: both wounds reached within', Number.isFinite(t2) ? t2 : 1e9, T.splitWithin, 's'));
      if (firsts.length >= 2) {
        const a = Math.max(...firsts.map((e) => e.step));
        out.push(expectAtLeast('split: first wound pressed, from both held to the end', share('pressure', a, rec.steps), T.pressShareMin, ''));
        out.push(expectAtLeast('split: second wound pressed, from both held to the end', share('pressure2', a, rec.steps), T.pressShareMin, ''));
      }
      const maxR = Math.max(0, ...[...new Set(reached.map((e) => Number(e.data?.woundId)))].map((id) => reached.filter((e) => Number(e.data?.woundId) === id).length));
      out.push(expectAtMost('split: no flipping (most reached events on one wound)', maxR, HOLD_LONG.reachedPerWoundMax, ''));
      break;
    }
    case 'gut': {
      const start = hand.find((e) => e.data?.state === 'start');
      out.push(expectEqual('gut: doubled over (a both-hands guard, no reach)', start?.data?.hand === 'both' ? 1 : 0, 1, ''));
      out.push(expectEqual('gut: no reach layer started', rec.events.filter((e) => e.source.includes('armReach') && e.type === 'started').length, 0, 'layers'));
      const letGo = hand.find((e) => e.data?.state === 'letGo');
      out.push(expectTrue('gut: eases off (a letGo event)', !!letGo));
      for (const tr of ['shFL', 'shFR'] as const) {
        const v = track(rec, tr), base = v[H - 1]!;
        let peak = -1e9;
        for (let i = H + 30; i < Math.min(rec.steps, H + 240); i++) peak = Math.max(peak, v[i]! - base);
        out.push(expectAtLeast(`gut: ${tr === 'shFL' ? 'left' : 'right'} arm brought across the belly (shoulder flexion gain)`, peak, T.gutFlexMin, 'deg'));
      }
      break;
    }
    case 'busy': {
      const B = stepOf(spec.busy!.t);
      const leftAfter = hand.filter((e) => e.step > B + 1 && e.data?.hand === 'left' && (e.data?.state === 'reached' || e.data?.state === 'start')).length;
      out.push(expectEqual('busy: the busy (left) hand is not sent to the wound after it is needed', leftAfter, 0, 'events'));
      out.push(expectAtLeast('busy: pressure kept from the moment the hand is needed to the end', share('pressure', B, rec.steps), 0.9, ''));
      break;
    }
    case 'fall': {
      const lost = rec.events.find((e) => e.type === 'balanceLost' && e.step >= stepOf(spec.hits[1]!.t));
      out.push(info('fall: balance lost at', lost ? (lost.step - H) * FIXED_DT : Number.NaN, 's'));
      if (!lost) { out.push(info('fall: the shove did not take the balance (nothing to judge)', 0)); break; }
      const rel = hand.find((e) => e.data?.state === 'released' && e.step >= lost.step);
      out.push(expectAtMost('fall: hands released within 0.1 s of balanceLost', rel ? (rel.step - lost.step) * FIXED_DT : 1e9, 0.1, 's'));
      out.push(expectEqual('fall: no pressure after the release', rel ? share('pressure', rel.step + 1, rec.steps) : 1, 0, ''));
      break;
    }
  }
  return out;
}

function walkBleedChecks(rec: Recording, spec: Phase4Spec): Check[] {
  const out: Check[] = [];
  const H = stepOf(spec.hits[0]!.t), n = rec.steps;
  const spd = track(rec, 'locoSpeed'), moving = track(rec, 'locoMoving'), bal = track(rec, 'balRun'), stage = track(rec, 'stage'), py = track(rec, 'pelvisY');
  let s = 0; for (let i = H - 60; i < H; i++) s += spd[i]!;
  out.push(expectAtLeast('walk bleed: walking at the hit (mean speed, the second before)', s / 60, WALK_BLEED.walkingMin, 'm/s'));
  const wound = injEvents(rec, 'wound')[0];
  out.push(info('walk bleed: artery opened', typeof wound?.data?.['wound.arterial'] === 'string' ? 1 : 0));
  // stop: the first step after the hit where the balance runs and the walk does not
  let stop = -1; for (let i = H + 1; i < n; i++) if (bal[i]! > 0 && moving[i]! === 0) { stop = i; break; }
  const fs = rec.events.find((e) => e.type === 'fallStart' && e.step > H);
  const lost = rec.events.find((e) => e.type === 'balanceLost' && e.step > H);
  let sinking = -1; for (let i = H; i < n; i++) if (stage[i]! >= INJURY_STAGES.indexOf('sinking')) { sinking = i; break; }
  out.push(info('walk bleed: walk stopped, balance took over at', stop >= 0 ? (stop - H) * FIXED_DT : -1, 's'));
  out.push(info('walk bleed: sinking stage at', sinking >= 0 ? (sinking - H) * FIXED_DT : -1, 's'));
  out.push(info('walk bleed: fall layer started at', fs ? (fs.step - H) * FIXED_DT : -1, 's'));
  out.push(expectTrue('walk bleed: the walk stops and bodyBalanceB takes over', stop >= 0));
  out.push(expectAtMost('walk bleed: stopped (speed when the balance takes over)', stop >= 0 ? spd[stop]! : 1e9, WALK_BLEED.stoppedMax, 'm/s'));
  // slowing before the stop: the speed in the second before the stop below the walking speed
  if (stop >= 0) { let lo = 1e9; for (let i = Math.max(H, stop - 60); i <= stop; i++) lo = Math.min(lo, spd[i]!); out.push(expectAtMost('walk bleed: slowed before the stop (lowest speed, the second before)', lo, 0.85 * (spec.walk ?? 0.4), 'm/s')); }
  out.push(expectTrue('walk bleed: sinking reached', sinking >= 0));
  out.push(expectTrue('walk bleed: the descent comes after the stop (fallStart after the balance took over)', !!fs && stop >= 0 && fs.step > stop));
  out.push(expectEqual('walk bleed: the fall is the descent (start descend)', fs?.data?.start === 'descend' ? 1 : 0, 1, ''));
  out.push(expectTrue('walk bleed: no balanceLost before the descent', !lost || (!!fs && lost.step >= fs.step)));
  if (stop >= 0 && fs) {
    // sink: the pelvis lowered by the balance's half squat between the stop and the descent
    const p0 = py[stop]!; let pmin = p0; for (let i = stop; i < fs.step; i++) pmin = Math.min(pmin, py[i]!);
    out.push(expectAtLeast('walk bleed: sinks before the descent (pelvis drop, stop → descent)', p0 - pmin, 0.03, 'm'));
  }
  out.push(expectAtMost('walk bleed: down at the end (pelvis height)', py[n - 1]!, WALK_BLEED.downPelvisMax, 'm'));
  return out;
}

function legGoneChecks(rec: Recording, spec: Phase4Spec): Check[] {
  const out: Check[] = [];
  const H = stepOf(spec.hits[0]!.t);
  const leg = spec.hits[0]!.part.endsWith('_l') ? 'legL' : 'legR';
  const lg = injEvents(rec, 'legGone');
  const stagger = lg.find((e) => e.data?.phase === 'stagger');
  const descent = lg.find((e) => e.data?.phase === 'descent');
  const cancelled = lg.find((e) => e.data?.phase === 'cancelled');
  // the dead foot lifted once the hit's transient passed (InjuryDirector legGoneLift): the descent follows the lift's hold
  const lift = lg.find((e) => e.data?.phase === 'lift');
  const lost = rec.events.find((e) => e.type === 'balanceLost' && e.step >= H);
  out.push(expectAtMost('leg gone: stagger starts within 0.05 s of the hit', stagger ? (stagger.step - H) * FIXED_DT : 1e9, 0.05, 's'));
  out.push(expectEqual('leg gone: on the struck leg', stagger?.data?.limb === leg ? 1 : 0, 1, ''));
  const delay = Number(stagger?.data?.delay ?? Number.NaN);
  out.push(info('leg gone: seeded delay', delay, 's'));
  out.push(expectTrue('leg gone: delay within the range', delay >= LEG_GONE.delayMin && delay <= LEG_GONE.delayMax));
  out.push(info('leg gone: balance lost before the descent (startFall instead)', lost && (!descent || lost.step < descent.step) ? 1 : 0));
  out.push(expectTrue('leg gone: controlled descent (not cut short by balanceLost)', !!descent && !cancelled));
  if (stagger && descent) {
    const due = lift ? (lift.step - stagger.step) * FIXED_DT + Number(lift.data?.delay ?? Number.NaN) : delay;
    if (spec.label === 'lift') {
      out.push(expectTrue('leg gone: the dead foot is lifted (light hit)', !!lift));
      // foot up: the dead foot's load share under liftLoadMax, from the lift to the descent
      const ld = track(rec, leg === 'legL' ? 'loadL' : 'loadR');
      let up = 0;
      if (lift) for (let i = lift.step; i < descent.step; i++) if (ld[i]! < LEG_GONE.liftLoadMax) up++;
      out.push(expectAtLeast('leg gone: dead foot off the ground while lifted', up * FIXED_DT, LEG_GONE.liftUpMin, 's'));
    } else out.push(info('leg gone: dead foot lifted', lift ? 1 : 0));
    out.push(expectAtMost('leg gone: descent after the delay (error)', Math.abs((descent.step - stagger.step) * FIXED_DT - due), LEG_GONE.tol, 's'));
    const fs = rec.events.find((e) => e.type === 'fallStart' && e.step >= descent.step - 1);
    out.push(expectTrue('leg gone: the fall layer starts with the descent (fallStart)', !!fs && fs.step - descent.step <= 2));
    // weight on the good leg over the second half of the stagger
    const lL = track(rec, 'loadL'), lR = track(rec, 'loadR');
    let good = 0, all = 0;
    for (let i = Math.round((stagger.step + descent.step) / 2); i < descent.step; i++) { const l = lL[i]!, r = lR[i]!; all += l + r; good += leg === 'legL' ? r : l; }
    out.push(expectAtLeast('leg gone: good leg\'s share of the foot load, second half of the stagger', all > 0 ? good / all : 0, LEG_GONE.goodLoadMin, ''));
    const starts = injEvents(rec, 'hand').filter((e) => e.data?.state === 'start' && e.step > stagger.step && e.step < descent.step).length;
    out.push(expectEqual('leg gone: no hand sets off during the stagger', starts, 0, 'starts'));
  }
  const py = track(rec, 'pelvisY');
  out.push(expectAtMost('leg gone: down at the end (pelvis height)', py[rec.steps - 1]!, LEG_GONE.downPelvisMax, 'm'));
  out.push(info('leg gone: peak head speed after the stagger', maxOver(rec.steps, stagger ? stagger.step : H, rec.steps, (i) => track(rec, 'headSpd')[i]!), 'm/s'));
  return out;
}

function finalPassive(rec: Recording): Check[] {
  const n = rec.steps, a = n - 60;
  const tone = track(rec, 'maxTone'), bs = track(rec, 'bodySpeed');
  return [
    expectAtMost('final 1 s: passive (max effective tone)', maxOver(n, a, n, (i) => tone[i]!), BLEED.finalToneMax, ''),
    expectAtMost('final 1 s: at rest (max part speed)', maxOver(n, a, n, (i) => bs[i]!), BLEED.finalSpeedMax, 'm/s'),
  ];
}

export function judge(rec: Recording, spec: Phase4Spec): Check[] {
  const out: Check[] = [...sanity(rec, spec), ...eventChecks(rec, spec)];
  const H = stepOf(spec.hits[0]!.t);
  const stage = track(rec, 'stage'), consc = track(rec, 'consc');
  switch (spec.kind) {
    case 'react':
    case 'zone':
      out.push(...reactionChecks(rec, spec), ...reachChecks(rec, spec));
      break;
    case 'holdStep': {
      out.push(...reachChecks(rec, spec));
      const P = stepOf(spec.hits[1]!.t);
      const steps = rec.events.filter((e) => e.type === 'step' && e.step >= P).length;
      out.push(expectAtLeast('hold while stepping: the shove makes the body step', steps, 1, 'steps'));
      const reached = rec.events.find((e) => e.type === 'inj:hand' && e.data?.state === 'reached');
      const pr = track(rec, 'pressure');
      let on = 0, k = 0;
      if (reached && reached.step < P) for (let i = P; i < rec.steps; i++) { k++; if (pr[i]! > 0) on++; }
      out.push(expectAtLeast('hold while stepping: share of frames pressing, from the shove to the end', k > 0 ? on / k : 0, HOLD_STEP.pressureShareMin, ''));
      break;
    }
    case 'twoHand':
      out.push(...twoHandChecks(rec, spec));
      break;
    case 'legGone':
      out.push(...legGoneChecks(rec, spec));
      break;
    case 'walkBleed':
      out.push(...walkBleedChecks(rec, spec));
      break;
    case 'arterial': {
      const H = stepOf(spec.hits[0]!.t);
      const wound = injEvents(rec, 'wound')[0];
      const art = wound?.data?.['wound.arterial'];
      const cls = String(wound?.data?.['wound.bleedClass'] ?? 'none');
      out.push(info('arterial: vessel', typeof art === 'string' ? 1 : 0), info(`arterial: class at the hit (${cls})`, 0));
      out.push(expectEqual('arterial: the hit point decides (artery opened)', typeof art === 'string' ? 1 : 0, spec.expectArterial ? 1 : 0, ''));
      if (spec.expectArterial) {
        out.push(expectEqual('arterial: class at the hit is arterial', cls === 'arterial' ? 1 : 0, 1, ''));
        out.push(expectEqual('arterial: never clots (bleedStop events)', rec.events.filter((e) => e.type === 'inj:bleedStop').length, 0, 'events'));
        const start = rec.events.find((e) => e.type === 'inj:hand' && e.data?.state === 'start' && e.step >= H);
        out.push(expectAtMost('arterial: urgent clamp, the hand sets off within', start ? (start.step - H) * FIXED_DT : 1e9, ARTERIAL.clampStartMax, 's'));
        const pressed = rec.events.find((e) => e.type === 'inj:bleedClass' && e.step >= H);
        out.push(info(`arterial: first class change (${pressed ? `${String(pressed.data?.from)} → ${String(pressed.data?.to)}` : 'none'})`, pressed ? (pressed.step - H) * FIXED_DT : Number.NaN, 's'));
      } else out.push(expectEqual('arterial: not arterial class at the hit', cls === 'arterial' ? 1 : 0, 0, ''));
      if (spec.label === 'neck') {
        const down = rec.events.find((e) => e.type === 'inj:stageChanged' && (e.data?.to === 'downed' || e.data?.to === 'unconscious' || e.data?.to === 'dead'));
        const t = down ? (down.step - H) * FIXED_DT : Number.POSITIVE_INFINITY;
        out.push(info('neck: time from the hit to downed', Number.isFinite(t) ? t : -1, 's'));
        if (spec.expectArterial) out.push(expectAtMost(`neck carotid: downed within (timeScale ${ARTERIAL.timeScale}, hand pressing)`, Number.isFinite(t) ? t : 1e9, ARTERIAL.neckDownedMax, 's'));
        else out.push(expectTrue('neck back: not downed within the run', !down));
      }
      out.push(...reachChecks(rec, spec));
      break;
    }
    case 'clutch': {
      out.push(...reachChecks(rec, spec));
      const bleeds = rec.events.filter((e) => e.type === 'inj:bleedStart').length;
      out.push(expectEqual('clutch: a bruise does not bleed (bleedStart events)', bleeds, 0, 'events'));
      const reached = rec.events.find((e) => e.type === 'inj:hand' && e.data?.state === 'reached');
      const letGo = rec.events.find((e) => e.type === 'inj:hand' && e.data?.state === 'letGo');
      const hit = rec.events.find((e) => e.type === 'inj:hit');
      const sev = Number(hit?.data?.severity ?? 0);
      // the rule, with the pain at contact (the model's pain then: track 'pain' is not recorded; use its bounds)
      const lo = Math.max(CLUTCH.clutchMin, Math.min(CLUTCH.clutchMax, 2 + CLUTCH.clutchGain * sev * 0.5));
      const hi = Math.max(CLUTCH.clutchMin, Math.min(CLUTCH.clutchMax, 2 + CLUTCH.clutchGain * sev));
      const held = reached && letGo ? (letGo.step - reached.step) * FIXED_DT : Number.NaN;
      out.push(info('clutch: severity', sev), info('clutch: held from contact to letGo', held, 's'));
      out.push(expectAtLeast('clutch: held at least the rule\'s low bound (pain 0)', Number.isFinite(held) ? held : 0, lo - CLUTCH.tol, 's'));
      out.push(expectAtMost('clutch: let go by the rule\'s high bound (pain 1)', Number.isFinite(held) ? held : 1e9, hi + CLUTCH.tol, 's'));
      const pr = track(rec, 'pressure');
      let back = 0;
      if (letGo) for (let i = letGo.step + 1; i < rec.steps; i++) if (pr[i]! > 0) back++;
      const starts = letGo ? rec.events.filter((e) => e.type === 'inj:hand' && e.data?.state === 'start' && e.step > letGo.step).length : 0;
      out.push(expectEqual('clutch: no hand back on it after letting go (frames pressing)', back, 0, 'frames'));
      out.push(expectEqual('clutch: no new reach after letting go', starts, 0, 'starts'));
      break;
    }
    case 'holdLong':
      out.push(...reachChecks(rec, spec), ...heldUntilDown(rec, spec));
      break;
    case 'repeat': {
      const lr = track(rec, 'lumR'), tr = track(rec, 'thoR'), b = H - 1, base = lr[b]! + tr[b]!;
      const f = (i: number): number => lr[i]! + tr[i]! - base;
      const first = maxOver(rec.steps, H, H + 15, f);
      const third = maxOver(rec.steps, stepOf(spec.hits[2]!.t), stepOf(spec.hits[2]!.t) + 24, f);
      out.push(info('trunk rotation peak after hit 1', first, 'deg'), info('trunk rotation peak after hit 3', third, 'deg'));
      out.push(expectAtLeast('repeat: the third hit builds on the first (trunk rotation peak ratio)', first > 0 ? third / first : 0, 1.2, 'x'));
      out.push(...reachChecks(rec, spec));
      break;
    }
    case 'bleed':
      out.push(...bleedChecks(rec, spec));
      break;
    case 'knockout': {
      const unc = injEvents(rec, 'unconscious')[0];
      out.push(expectAtMost('knockout: unconscious from the hit step (steps after the hit)', unc ? unc.step - H : Infinity, 0, 'steps'));
      out.push(expectAtMost('knockout: consciousness right after the hit', consc[H]!, INJURY_DEFAULTS.unconsciousAt, ''));
      out.push(...finalPassive(rec));
      break;
    }
    case 'instant': {
      const d = injEvents(rec, 'dead')[0];
      out.push(expectTrue('instant kill: dead on the hit step, cause instant', !!d && d.step === H && d.data?.cause === 'instant'));
      out.push(expectEqual('instant kill: stage dead', stage[rec.steps - 1]!, INJURY_STAGES.indexOf('dead'), ''));
      out.push(...finalPassive(rec));
      break;
    }
    case 'flesh':
      out.push(expectAtMost('flesh wound: never past wounded', Math.max(...stage), INJURY_STAGES.indexOf('wounded'), 'stage'));
      out.push(...reachChecks(rec, spec));
      break;
  }
  return out;
}
