/**
 * Sensor signal quality in the real simulation (Jolt + humanoid rig + muscles + behaviour
 * stack, no balancer). Runs the scenarios of tests/integration/sensors/scenarios.ts and
 * writes reports/sensors-real.json plus a console summary.
 *   Run: npx tsx scripts/sensors-report.ts
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import * as S from '../tests/integration/sensors/scenarios.js';
import * as TS from '../tests/integration/sensors/terrainScenarios.js';
import * as GR from '../tests/integration/sensors/grfScenarios.js';
import * as F from '../tests/sensors/fixtures.js';
import { createSensorSystem } from '../src/sensors/index.js';
import type { Posture } from '../src/sensors/types.js';

const DT = S.DT;
const r3 = (x: number): number => (Number.isFinite(x) ? Math.round(x * 1000) / 1000 : x);
const f = (x: number, d = 2): string => (Number.isNaN(x) ? 'n/a' : !Number.isFinite(x) ? String(x) : x.toFixed(d));
const pad = (s: string, n: number): string => (s.length >= n ? s : s + ' '.repeat(n - s.length));
function table(title: string, headers: string[], rows: (string | number)[][]): void {
  console.log(`\n${title}`);
  const cells = rows.map((r) => r.map(String));
  const w = headers.map((h, i) => Math.max(h.length, ...cells.map((r) => (r[i] ?? '').length)));
  console.log('  ' + headers.map((h, i) => pad(h, w[i]!)).join('  '));
  console.log('  ' + w.map((x) => '-'.repeat(x)).join('  '));
  for (const r of cells) console.log('  ' + r.map((c, i) => pad(c, w[i]!)).join('  '));
}

const t0 = Date.now();
const report: Record<string, any> = { generated: new Date().toISOString(), node: process.version, dt: DT };

// ---- standing ----------------------------------------------------------------------------------
const headings = [0, 0.7, -1.9, Math.PI];
const stand = [];
for (const h of headings) stand.push(await S.standing(h, 2, 0.5));
const long = await S.standing(0.7, 10, 0.5);
const standRows = stand.map((s) => ({
  heading: r3(s.heading),
  marginMeanMm: r3(s.marginMean * 1000),
  marginStdMm: r3(s.marginStd * 1000),
  marginStepNoiseMm: r3(s.marginHf * 1000),
  capturePointSwayStdMm: r3(s.cpStdMm),
  capturePointNoiseMm: r3(s.cpNoiseMm),
  comAccRms: r3(s.comAccRms),
  comAccNoise: r3(s.comAccHf),
  comHeight: r3(s.comHeightMean),
  expectedComHeight: r3(s.expectedComHeight),
  supportArea: r3(s.supportAreaMean),
  minSupportVertices: s.supportCountMin,
  headingDriftDeg: r3(s.headingDriftDeg),
  restTimeEnd: r3(s.restTimeEnd),
  sensorsMsPerChar: r3(s.sensorsMsPerChar),
}));
report.standing = {
  note: 'After 0.5 s settle, 2 s window. Step noise = RMS of (signal − centred 5-sample mean): sensor noise separated from the slow sway of the unbalanced rest pose.',
  runs: standRows,
  long10s: {
    heading: r3(long.heading),
    headingDriftDeg: r3(long.headingDriftDeg),
    marginMeanMm: r3(long.marginMean * 1000),
    marginStdMm: r3(long.marginStd * 1000),
    capturePointNoiseMm: r3(long.cpNoiseMm),
    comAccRms: r3(long.comAccRms),
    uprightAll: long.samples.every((s) => s.posture === 'upright'),
    bothFeetAll: long.samples.every((s) => s.footL && s.footR),
  },
};
table('Standing at rest (2 s after 0.5 s settle)', ['heading', 'margin mean/std mm', 'margin step-noise mm', 'CP sway/noise mm', 'comAcc rms/noise', 'comH / expected', 'area m²', 'heading drift°', 'sensors ms/char'],
  stand.map((s) => [f(s.heading), `${f(s.marginMean * 1000, 1)} / ${f(s.marginStd * 1000, 1)}`, f(s.marginHf * 1000, 4), `${f(s.cpStdMm, 1)} / ${f(s.cpNoiseMm, 3)}`, `${f(s.comAccRms, 3)} / ${f(s.comAccHf, 4)}`, `${f(s.comHeightMean, 3)} / ${f(s.expectedComHeight, 3)}`, f(s.supportAreaMean, 3), f(s.headingDriftDeg, 3), f(s.sensorsMsPerChar, 4)]));
console.log(`  10 s run: heading drift ${f(long.headingDriftDeg, 3)}°, margin ${f(long.marginMean * 1000, 1)} ± ${f(long.marginStd * 1000, 1)} mm, upright & both feet every step: ${long.samples.every((s) => s.posture === 'upright' && s.footL && s.footR)}`);

// ---- pinned ------------------------------------------------------------------------------------
const pin = await S.pinnedHigh();
report.pinned = {
  airborneAll: pin.samples.every((s) => s.airborne),
  marginsMinusInfinity: pin.samples.every((s) => s.margin === -Infinity && s.comMargin === -Infinity),
  ttiFirstUpdate: pin.samples[0]!.tti.map(r3),
  ttiInfinityAfterFirst: pin.samples.slice(1).every((s) => s.tti.every((t) => t === Infinity)),
  comAccMax: r3(pin.comAccMax),
  posture: pin.samples.at(-1)!.posture,
};

// ---- drops -------------------------------------------------------------------------------------
const drops = [];
for (const h of [0.3, 0.5, 1.0]) {
  drops.push(await S.dropFeet(h));
  drops.push(await S.dropFlat(h, true));
  drops.push(await S.dropFlat(h, false));
}
const dropRows = drops.map((d, i) => ({
  kind: d.kind === 'feet' ? 'feet' : i % 3 === 1 ? 'flat face-down' : 'flat face-up',
  height: r3(d.height),
  firstContactT: r3(d.firstContactT),
  analyticT: r3(d.analyticT),
  firstContactErrMs: r3((d.firstContactT - d.analyticT) * 1000),
  ttiErrMs: d.kind === 'flat' ? d.ttiPred.map((p, k) => r3((p - d.ttiActual[k]!) * 1000)) : null,
  impactSpeed: r3(d.impactSpeed),
  impactSpeedAllParts: r3(d.impactSpeedAllParts),
  analyticSpeed: r3(d.analyticSpeed),
  airborneUntilContact: d.airborneAll,
}));
const ttiErrs = dropRows.flatMap((d) => d.ttiErrMs ?? []);
report.drops = {
  note: 'Limp drops. TTI predicted 3 steps after release (elapsed + timeToImpact) vs the step during which the part first touched (contacts are reported one step late; the touch step is used). ttiErrMs per part head/chest/pelvis. impactSpeed = approach speed of the landing parts; impactSpeedAllParts = frame.impactSpeed, which also sees limbs whipped down by the joints after the trunk lands.',
  runs: dropRows,
  ttiErrorMs: { mean: r3(S.mean(ttiErrs)), maxAbs: r3(S.maxAbs(ttiErrs)), oneStepMs: r3(DT * 1000) },
};
table('Drops (limp)', ['kind', 'h m', 'contact t / analytic', 'TTI err ms (head/chest/pelvis)', 'impact m/s (landing / all parts) vs sqrt(2gh)'],
  dropRows.map((d) => [d.kind, f(d.height), `${f(d.firstContactT, 3)} / ${f(d.analyticT, 3)}`, d.ttiErrMs ? d.ttiErrMs.map((x) => f(x, 1)).join(' / ') : '-', `${f(d.impactSpeed)} / ${f(d.impactSpeedAllParts)} vs ${f(d.analyticSpeed)}`]));

// ---- pushes ------------------------------------------------------------------------------------
const pushHeadings = [0.4, -2.0];
const dirs = ['front', 'back', 'left', 'right'] as const;
const impulses = [30, 45, 60];
const pushes: S.FallResult[] = [];
for (const h of pushHeadings) for (const d of dirs) for (const imp of impulses) pushes.push(await S.pushFall(h, d, imp));
const pushRows = pushes.map((p) => ({
  label: p.label,
  cpOutStep: p.cpOutIdx,
  cpOutAlongPush: p.cpOutAlongPush,
  fellAlongPush: p.actualVsPushDeg < 45,
  fallDirVsPushDeg: r3(p.fallDirErrDeg),
  actualVsPushDeg: r3(p.actualVsPushDeg),
  fallDirVsActualDeg: r3(p.fallDirVsActualDeg),
  leadTimeS: r3(p.leadTime),
  final: p.finalPosture,
  truth: p.truth,
}));
const perDir = dirs.map((d) => {
  const ps = pushes.filter((p) => p.label.startsWith(`push ${d} `));
  const along = ps.filter((p) => p.actualVsPushDeg < 45);
  return {
    dir: d,
    falls: ps.length,
    fellAlongPush: along.length,
    fallDirVsPushDegMean: r3(S.mean(along.map((p) => p.fallDirErrDeg))),
    fallDirVsPushDegMax: r3(Math.max(...along.map((p) => p.fallDirErrDeg))),
    fallDirVsActualDegMean: r3(S.mean(ps.map((p) => p.fallDirVsActualDeg))),
    fallDirVsActualDegMax: r3(Math.max(...ps.map((p) => p.fallDirVsActualDeg))),
    actualVsPushDegMean: r3(S.mean(along.map((p) => p.actualVsPushDeg))),
    leadTimeSMin: r3(Math.min(...ps.map((p) => p.leadTime))),
    leadTimeSMean: r3(S.mean(ps.map((p) => p.leadTime))),
  };
});
report.pushes = {
  note: 'Impulse at the chest centre, after 0.5 s standing. fallDirection sampled 3 steps after the capture point left the polygon. "actual" = horizontal COM displacement from before the push to the 10 % COM-height drop. leadTime = margin < 0 → COM height −10 %. Pushes whose actual fall is > 45° from the push (front 30 N·s: rocks forward, recovers, falls backward) are excluded from the vs-push statistics.',
  perDirection: perDir,
  runs: pushRows,
};
table('Pushes at the chest (no balancer)', ['dir', 'fell along push', 'fallDir vs push° mean/max', 'fallDir vs actual° mean/max', 'actual vs push° mean', 'lead time s min/mean'],
  perDir.map((d) => [d.dir, `${d.fellAlongPush}/${d.falls}`, `${f(d.fallDirVsPushDegMean, 1)} / ${f(d.fallDirVsPushDegMax, 1)}`, `${f(d.fallDirVsActualDegMean, 1)} / ${f(d.fallDirVsActualDegMax, 1)}`, f(d.actualVsPushDegMean, 1), `${f(d.leadTimeSMin)} / ${f(d.leadTimeSMean)}`]));

// ---- limp collapses ------------------------------------------------------------------------------
const limps: S.FallResult[] = [];
for (let a = 0; a < 360; a += 30) limps.push(await S.limpCollapse(1, (a * Math.PI) / 180, 8, 0.3));
for (let a = 15; a < 360; a += 90) limps.push(await S.limpCollapse(1, (a * Math.PI) / 180, 15, -1.2));

// ---- posture confusion ------------------------------------------------------------------------
const falls = [...pushes, ...limps];
const classes: string[] = ['prone', 'supine', 'side_l', 'side_r', 'seated', 'ambiguous', 'notLying'];
const confusion: Record<string, Record<string, number>> = {};
for (const fl of falls) {
  confusion[fl.truth] ??= {};
  confusion[fl.truth]![fl.finalPosture] = (confusion[fl.truth]![fl.finalPosture] ?? 0) + 1;
}
const decided = falls.filter((x) => x.truth !== 'ambiguous' && x.truth !== 'notLying');
const finalAgree = decided.filter((x) => x.finalPosture === x.truth).length;
// Per sample, wherever the truth has been stable for the dwell time + 3 steps.
const stableN = Math.round(0.2 / DT) + 3;
let sAgree = 0, sTotal = 0;
const sConf: Record<string, Record<string, number>> = {};
for (const fl of falls) {
  const sm = fl.samples;
  for (let i = stableN; i < sm.length; i++) {
    const t = sm[i]!.truth;
    if (t === 'ambiguous' || t === 'notLying') continue;
    let stable = true;
    for (let k = i - stableN; k < i; k++) if (sm[k]!.truth !== t) stable = false;
    if (!stable) continue;
    sTotal++;
    if (sm[i]!.posture === t) sAgree++;
    sConf[t] ??= {};
    sConf[t]![sm[i]!.posture] = (sConf[t]![sm[i]!.posture] ?? 0) + 1;
  }
}
const flickerTotal = falls.reduce((n, x) => n + x.flickerLastSecond, 0);
const lyingChanges = falls.reduce((n, x) => n + x.lyingFlicker, 0);
const truthLyingChanges = falls.reduce((n, x) => {
  const first = x.samples.findIndex((s) => ['prone', 'supine', 'side_l', 'side_r'].includes(s.posture));
  if (first < 0) return n;
  const ts = x.samples.slice(first).map((s) => s.truth).filter((t) => t !== 'ambiguous');
  return n + S.postureChanges(ts as unknown as Posture[]);
}, 0);
report.posture = {
  note: 'Ground truth computed in the test from raw body states (chest rest-relative axes, pelvis and COM heights; see lyingTruth in scenarios.ts). Final = posture 4 s after the perturbation.',
  falls: falls.length,
  finalConfusion_truthRows_classifiedColumns: confusion,
  finalAgreement: `${finalAgree}/${decided.length}`,
  ambiguousOrNotLying: falls.length - decided.length,
  perSampleStableTruth: { agreement: r3(sAgree / sTotal), samples: sTotal, confusion: sConf },
  flickerLastSecondTotal: flickerTotal,
  postureChangesAfterFirstLying: lyingChanges,
  truthChangesAfterFirstLying: truthLyingChanges,
  limpRuns: limps.map((x) => ({ label: x.label, final: x.finalPosture, truth: x.truth, seq: x.lyingSequence })),
};
const cols: string[] = ['prone', 'supine', 'side_l', 'side_r', 'seated', 'crouched', 'upright', 'other'];
table(`Final posture confusion over ${falls.length} falls (rows = ground truth, columns = classified)`, ['truth', ...cols],
  classes.filter((c) => confusion[c]).map((c) => [c, ...cols.map((k) => confusion[c]![k] ?? 0)]));
console.log(`  final agreement ${finalAgree}/${decided.length}; per-sample agreement where truth stable ≥ ${stableN} steps: ${f((100 * sAgree) / sTotal, 1)} % of ${sTotal}`);
console.log(`  flicker: ${flickerTotal} posture changes in the last second over all falls; ${lyingChanges} changes after first lying (truth changed ${truthLyingChanges} times: real rolls)`);

// ---- other cases -------------------------------------------------------------------------------
const crouchA = await S.crouchStanding();
const crouchB = await S.crouchPinned();
const oneFoot = await S.oneFootLifted();
const pair = await S.twoCharacters();
const above = await S.pinnedAboveLyingCharacter();
report.cases = {
  crouchStanding: { final: crouchA.finalPosture, pelvisHeight: r3(crouchA.pelvisHeight) },
  crouchPinned: { final: crouchB.finalPosture },
  oneFootLifted: { supportCount: oneFoot.supportCountEnd, footL: oneFoot.footLEnd, footR: oneFoot.footREnd, polygonUnderRightSole: oneFoot.polygonInsideRightSole, posture: oneFoot.samples.at(-1)!.posture },
  twoCharactersStanding: { maxComHeightDiff: pair.maxComHeightDiff, maxMarginDiff: pair.maxMarginDiff, maxHeadingDiffDeg: pair.maxHeadingDiffDeg, contactsBetween: pair.contactsBetween },
  pinnedAboveLyingCharacter: { footGround: above.footGroundA.map(r3), comHeight: r3(above.comHeightA), comY: r3(above.comYA), contactsBetween: above.contactsBetween },
};

// ---- cost ----------------------------------------------------------------------------------------
report.cost = {
  note: 'world.timings.sensors (ms per world step, summed over characters) divided by the character count; standing runs, after settle.',
  sensorsMsPerCharStanding: r3(S.mean(stand.map((s) => s.sensorsMsPerChar))),
  sensorsMsPerCharStanding10s: r3(long.sensorsMsPerChar),
};

// ---- terrain (phase 2) -----------------------------------------------------------------------------
const terr = await TS.allTerrain();
const mm = (x: number): string => f(x, 1);
const ttiStr = (s: TS.TerrainSummary): string =>
  s.tti.length ? s.tti.map((t) => `${f(t.meanAbs * 1000, 0)}/${f(t.maxAbs * 1000, 0)}`).join(' ') : '';
table('Terrain (real physics; errors vs analytic ground truth). gh/comH/pend in mm, normal/heading in deg, margins in mm, TTI mean/max ms (head chest pelvis)',
  ['scenario', 'n', 'gh', 'normal', 'tilt', 'comH', 'pend', 'pend-comH', 'upMin', 'head', 'air', 'margin mean/min', 'margin abs-vel', 'gv err', 'gBody', 'over air', 'fallDir', 'TTI', 'final/truth'],
  terr.map((s) => [s.label, String(s.frames), mm(s.footGhErrMm), f(s.footNormalErrDeg, 1), f(s.footTiltDeg, 1), mm(s.comHeightErrMm), mm(s.pendulumErrMm), mm(s.pendulumMinusComHMm), f(s.uprightMin, 3), f(s.headingErrDeg, 1), String(s.airborneFrames),
    `${mm(s.marginMean * 1000)}/${mm(s.marginMin * 1000)}`, mm(s.marginAbsVelMean * 1000), f(s.groundVelErr, 3), f(s.groundBodyOk, 2), mm(s.polygonOverAir * 1000), f(s.fallDirVsPushDeg, 1), ttiStr(s), `${s.finalPosture}/${s.finalTruth}`]));
for (const s of terr) if (s.notes.length) console.log(`  ${s.label}: ${s.notes.join('; ')}`);
report.terrain = terr;

// ---- ground reaction / CoP (phase 3) ------------------------------------------------------------------
{
  const st = [await GR.standing(), await GR.slope(10), await GR.platform(1), await GR.platform(2)];
  table('Ground reaction, standing cases (wf = groundForce / M·g; CoP errors in mm: vs COM, vs com − h·a/g, vs Newton–Euler incl. dL/dt and damping; raw = FootSensor.copRaw)',
    ['case', 'wf err mean/max', 'F noise N (std / step)', 'CoP−COM mean/max', 'CoP−LIPM mean/max', 'CoP−NE mean/max', 'raw−NE mean', 'CoP step noise', 'copMargin min'],
    st.map((x) => [x.label, `${f(x.wfErrMean * 100, 2)}% / ${f(x.wfErrMax * 100, 2)}%`, `${f(x.forceStd, 2)} / ${f(x.forceStepNoise, 2)}`, `${f(x.copComMeanMm, 1)} / ${f(x.copComMaxMm, 1)}`,
      `${f(x.copPredMeanMm, 1)} / ${f(x.copPredMaxMm, 1)}`, `${f(x.copNeMeanMm, 2)} / ${f(x.copNeMaxMm, 2)}`, f(x.copRawNeMeanMm, 2), f(x.copNoiseMm, 3), f(x.copMarginMin * 1000, 1)]));
  const leans = [await GR.lean('forward 8°', 8, 0), await GR.lean('back 4°', -4, 0), await GR.lean('left 5°', 0, 5), await GR.lean('right 5°', 0, -5)];
  table('Leans (spine bend, settled 2 s; shifts from neutral standing, mm x/z)', ['lean', 'COM shift', 'CoP shift', 'angle', 'CoP−LIPM', 'CoP−NE', 'wf err'],
    leans.map((x) => [x.label, `${f(x.comShift[0], 1)}/${f(x.comShift[1], 1)}`, `${f(x.copShift[0], 1)}/${f(x.copShift[1], 1)}`, f(x.angleDeg, 1), f(x.copPredMm, 1), f(x.copNeMm, 1), `${f(x.wfErr * 100, 2)}%`]));
  const one = await GR.oneFootLift();
  const dr = await GR.drop(0.3);
  const un = await GR.unweight(40);
  const rest = [await GR.resting('supine'), await GR.resting('prone'), await GR.resting('allFours')];
  console.log(`  one-foot (left leg lifted): ${one.frames} single-support frames, lifted foot max ${f(one.liftedForceMax, 1)} N, stance share min ${f(one.stanceShareMin, 4)}, stance CoP margin min ${f(one.stanceCopMarginMin * 1000, 1)} mm (copRaw ${f(one.stanceCopRawMarginMin * 1000, 1)} mm), CoP−NE mean ${f(one.copNeMeanMm, 1)} mm (copRaw ${f(one.copRawNeMeanMm, 1)} mm), |F − M(a_y+g) + D_y|/Mg mean ${f(one.wfDynErrMean * 100, 2)} %`);
  console.log(`  drop 0.3 m: first force at ${f(dr.firstForceT * 1000, 1)} ms (free fall ${f(dr.analyticT * 1000, 1)} ms), peak ${f(dr.peakWf, 2)}·M·g at ${f(dr.peakT * 1000, 1)} ms, landing ∫(F−Mg+D)dt ${f(dr.impulseNs, 1)} N·s vs M·Δv ${f(dr.momentumNs, 1)} N·s, whole-run residual ${f(dr.wholeRunRel * 100, 2)} % of M·g·T (no damping term ${f(dr.wholeRunRelNoDamping * 100, 2)} %, old bookkeeping ${f(dr.wholeRunRelOld * 100, 2)} %)`);
  console.log(`  unweighting (40 N·s up at the pelvis): wf before ${f(un.before, 3)}, frames after: ${un.profile.map((x) => f(x, 2)).join(' ')}; momentum residual ${f(un.residualNs, 3)} N·s (no damping term ${f(un.residualNoDampingNs, 3)}); airborne frames ${un.airborneFrames}`);
  for (const r of rest) console.log(`  resting ${r.label} (posture ${r.posture}): wf mean ${f(r.wfMean, 4)}, max |wf−1| ${f(r.wfErrMax * 100, 2)} %; shares ${Object.entries(r.shares).map(([k, v]) => `${k} ${f(v * 100, 1)}%`).join(', ')}`);
  report.groundReaction = { standing: st, leans, oneFoot: one, drop: dr, unweight: un, resting: rest };
}

// ---- synthetic update cost (fixture rig, three inputs incl. the phase-2 paths) ------------------------
{
  const sys = createSensorSystem(F.RIG);
  const a = F.restPose();
  const b = F.setRigidRotation(F.restPose(F.rotY(30), [0.2, 0.01, 0.1]), [0, 1, 0], [0.3, 0.5, -0.2], [0.4, -0.1, 0.2]);
  const flat = F.flatProbe(0);
  const probe: typeof flat = (x, z, y, out) => {
    if (!flat(x, z, y, out)) return false;
    out.body = 7;
    if (out.velocity) out.velocity[0] = 1;
    return true;
  };
  const ca = Object.assign(F.groundContacts(a), { other: new Int32Array(256).fill(7), otherVelocity: new Float32Array(768).fill(0.5) });
  const ins = [F.input(a, ca, probe), F.input(b, F.groundContacts(b, 0, { tol: 0.02 }), probe), F.input(F.translate(F.restPose(), [0, 0.004, 0]), F.makeContacts(), probe)];
  for (let i = 0; i < 30000; i++) sys.update(ins[i % 3]!);
  const N = 100000, t1 = performance.now();
  for (let i = 0; i < N; i++) sys.update(ins[i % 3]!);
  report.cost.syntheticUpdateUs = r3(((performance.now() - t1) / N) * 1000);
}

// ---- summary --------------------------------------------------------------------------------------
const summary = {
  standingMarginMm: `${f(S.mean(stand.map((s) => s.marginMean)) * 1000, 1)} ± ${f(S.mean(stand.map((s) => s.marginStd)) * 1000, 1)} (step noise ${f(S.mean(stand.map((s) => s.marginHf)) * 1000, 4)})`,
  capturePointNoiseMm: r3(S.mean(stand.map((s) => s.cpNoiseMm))),
  capturePointSwayStdMm: r3(S.mean(stand.map((s) => s.cpStdMm))),
  comAccRms: r3(S.mean(stand.map((s) => s.comAccRms))),
  comAccNoise: r3(S.mean(stand.map((s) => s.comAccHf))),
  headingDriftDeg: r3(Math.max(...stand.map((s) => s.headingDriftDeg), long.headingDriftDeg)),
  ttiErrorMs: `mean ${f(S.mean(ttiErrs), 1)}, max |${f(S.maxAbs(ttiErrs), 1)}| (1 step = ${f(DT * 1000, 1)})`,
  fallDirVsPushDeg: Object.fromEntries(perDir.map((d) => [d.dir, `mean ${f(d.fallDirVsPushDegMean, 1)} max ${f(d.fallDirVsPushDegMax, 1)}`])),
  fallDirVsActualDeg: Object.fromEntries(perDir.map((d) => [d.dir, `mean ${f(d.fallDirVsActualDegMean, 1)} max ${f(d.fallDirVsActualDegMax, 1)}`])),
  postureFinalAgreement: `${finalAgree}/${decided.length} (${falls.length} falls)`,
  postureFlickerLastSecond: flickerTotal,
  sensorsMsPerChar: r3(S.mean(stand.map((s) => s.sensorsMsPerChar))),
  syntheticUpdateUs: report.cost.syntheticUpdateUs,
};
report.summary = summary;
table('Summary', ['metric', 'value'], Object.entries(summary).map(([k, v]) => [k, typeof v === 'object' ? JSON.stringify(v) : String(v)]));

const out = resolve(dirname(fileURLToPath(import.meta.url)), '../reports/sensors-real.json');
mkdirSync(dirname(out), { recursive: true });
writeFileSync(out, JSON.stringify(report, (_k, v) => (typeof v === 'number' && !Number.isFinite(v) ? String(v) : v), 2));
console.log(`\nwrote ${out} (${((Date.now() - t0) / 1000).toFixed(1)} s)`);
