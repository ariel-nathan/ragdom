/**
 * Reactions while moving: the judge (docs/MOVING-REACTIONS-NOTES.md).
 *   npm run -s movehit:report -- --name <x> [--source procedural|clip|both] [--seeds 1-10] [--speeds 1,1.4,2,3]
 *     [--zones head,chest,...] [--grades light,medium,heavy] [--no-bleed] [--no-reference] [--no-determinism] [--jobs 3]
 * Runs every (source × speed × zone × grade × seed) as a bullet from the front while walking / running on
 * AnimatedLocomotion with an InjuryDirector, plus the standing physical reference (the same hits on the body standing on
 * bodyBalanceB: the hand-on-wound baseline) and a bleed-out walk, and checks:
 *  - light: graded light, no take-over, never leaves the animation (legs), never falls;
 *  - medium: graded medium, no take-over, back to 0.95 × min(command, speed cap) within RECOVER_S (in ≥ RECOVER_RATE of
 *    the seeds of every cell);
 *  - heavy: graded heavy and taken over (then the existing take-over outcome: recovered or a clean fall);
 *  - hand on the wound while walking (light / medium): phase 4's criteria (within 7 cm by 1.8 s, 3.0 s below the knee;
 *    held ≥ 80 % of the frames after), counted against the standing physical reference of the same hit;
 *  - limp (leg zones, light / medium): mean stance on the wounded leg / the other after the hit, relative to the same
 *    ratio of an unwounded walk at the speed walked after the hit, ≤ LIMP_RATIO;
 *  - every run: no part penetration > 5 cm, no NaN, no joint-limit violation > 10° (the anim report's unclean
 *    criteria); supporting-foot slip in the 3 s after the hit ≤ max(0.05 m/s, 1.25 × the worst of the controls: the same
 *    walk without a hit, all seeds, and for a leg wound's slow-down also the same walk slowed to 1 m/s); per-step pelvis
 *    velocity change while reacting ≤ the controls' (or the run's own plain walking's) largest + g·dt (no speed jump);
 *  - determinism: the seed-1 runs again (hash of the pelvis states).
 * Writes reports/<name>/report.md and summary.json.
 */
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';
import { isMainThread, parentPort, Worker } from 'node:worker_threads';
import { MOVE_GRADES, MOVE_SPEEDS, runMoveHit, type MoveHitRun, type MoveHitSpec } from '../src/harness/scenarios/moveHit/index.js';
import { MOVE_HIT_ZONES } from '../src/harness/scenarios/moveHit/zones.js';

const RECOVER_S = 3.0, RECOVER_RATE = 0.9, LIMP_RATIO = 0.95;
const REACH_S = (zone: string): number => (zone === 'shin' ? 3.0 : 1.8);

if (!isMainThread) {
  parentPort!.on('message', (m: { id: number; spec: MoveHitSpec }) => {
    runMoveHit(m.spec).then((r) => parentPort!.postMessage({ id: m.id, r }), (e: unknown) => parentPort!.postMessage({ id: m.id, error: String((e as Error)?.stack ?? e) }));
  });
  parentPort!.postMessage('ready');
} else {
  const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
  const { values } = parseArgs({
    options: {
      name: { type: 'string', default: 'movehit' }, source: { type: 'string', default: 'both' }, seeds: { type: 'string', default: '1-10' },
      speeds: { type: 'string' }, zones: { type: 'string' }, grades: { type: 'string' }, jobs: { type: 'string', default: '3' },
      'no-bleed': { type: 'boolean' }, 'no-reference': { type: 'boolean' }, 'no-determinism': { type: 'boolean' }, params: { type: 'string' },
    }, strict: true,
  });
  const seeds = values.seeds!.includes('-') ? (() => { const [a, b] = values.seeds!.split('-').map(Number); return Array.from({ length: b! - a! + 1 }, (_, i) => a! + i); })() : values.seeds!.split(',').map(Number);
  const sources = (values.source === 'both' ? ['procedural', 'clip'] : [values.source!]) as ('procedural' | 'clip')[];
  const speeds = values.speeds ? values.speeds.split(',').map(Number) : [...MOVE_SPEEDS];
  const zones = values.zones ? values.zones.split(',') : MOVE_HIT_ZONES.map((z) => z.label);
  const grades = (values.grades ? values.grades.split(',') : [...MOVE_GRADES]) as MoveHitSpec['grade'][];
  const params = values.params ? JSON.parse(values.params) as Record<string, unknown> : undefined;
  const jobs = Math.max(1, Math.min(3, Number(values.jobs)));
  const specs: MoveHitSpec[] = [];
  for (const source of sources) for (const speed of speeds) for (const zone of zones) for (const grade of grades) for (const seed of seeds) specs.push({ source, speed, zone, grade, seed, ...(params ? { params } : {}) });
  // controls: the same walks without a hit (slip / speed-jump baseline over the same window)
  for (const source of sources) for (const speed of speeds) for (const seed of seeds) {
    specs.push({ source, speed, zone: 'chest', grade: 'none', seed, ...(params ? { params } : {}) });
    // the slow-down of a leg wound's speed cap (to about 1 m/s) without the wound
    if (speed > 1.3 && zones.some((z) => z === 'thighL' || z === 'thighR' || z === 'shin')) specs.push({ source, speed, zone: 'chest', grade: 'none', seed, slowTo: 1.0, ...(params ? { params } : {}) });
  }
  if (!values['no-reference']) for (const zone of zones) for (const grade of grades.filter((g) => g !== 'heavy')) for (const seed of seeds) specs.push({ source: 'procedural', speed: 0, zone, grade, seed, physical: true });
  if (!values['no-bleed']) for (const source of sources) for (const speed of [1.4, 2.0]) for (const seed of seeds) specs.push({ source, speed, zone: 'thighR', grade: 'bleed', seed, ...(params ? { params } : {}) });
  const det = values['no-determinism'] ? [] : specs.filter((s) => s.seed === seeds[0] && !s.physical && s.grade !== 'bleed' && (s.speed === 1.4 || s.speed === 3.0));
  const all = [...specs, ...det];
  const t0 = performance.now();
  const res: (MoveHitRun | null)[] = new Array(all.length).fill(null);
  const errors: string[] = [];
  let next = 0, done = 0;
  const workers: Worker[] = [];
  await new Promise<void>((ok, fail) => {
    const give = (w: Worker): void => { if (next < all.length) { const id = next++; w.postMessage({ id, spec: all[id] }); } };
    for (let i = 0; i < Math.min(jobs, all.length); i++) {
      const w = new Worker(new URL(import.meta.url));
      workers.push(w);
      w.on('message', (m: 'ready' | { id: number; r?: MoveHitRun; error?: string }) => {
        if (m === 'ready') { give(w); return; }
        if (m.r) res[m.id] = m.r; else errors.push(`${JSON.stringify(all[m.id])}: ${m.error}`);
        done++;
        if (done % 100 === 0) console.error(`  ${done}/${all.length} (${((performance.now() - t0) / 1000).toFixed(0)} s)`);
        if (done >= all.length) ok(); else give(w);
      });
      w.on('error', fail);
    }
  });
  await Promise.all(workers.map((w) => w.terminate()));
  const runs = res.slice(0, specs.length).filter((r): r is MoveHitRun => r !== null);
  const again = res.slice(specs.length).filter((r): r is MoveHitRun => r !== null);
  const lines: string[] = [];
  const out = (s: string): void => { lines.push(s); console.log(s); };
  const f = (x: number, d = 2): string => (Number.isFinite(x) ? x.toFixed(d) : x === Infinity ? 'inf' : '-');
  const clean = (r: MoveHitRun): boolean => r.maxPenetration <= 0.05 && !r.hasNaN && r.maxLimitDeg <= 10;
  // the controls of a run: the same walk (source, speed) without a hit, all seeds (the source's own slip and per-step
  // changes depend on the gait phase, and the hit lands at a seeded phase); for a run slowed by a leg wound's speed cap
  // (to about 1 m/s) also the same walk slowed to 1 m/s at the hit time without a wound (the source's own deceleration
  // and run-to-walk switch): the window after the hit holds both, the run at its speed and the slowed walk
  const controls = (r: MoveHitRun): MoveHitRun[] => {
    const vAfter = Math.min(r.speed, r.capAfter);
    const slowed = r.speed > 1.3 && Math.abs(vAfter - 1.0) < Math.abs(vAfter - r.speed);
    return runs.filter((q) => q.grade === 'none' && q.source === r.source && q.speed === r.speed && (slowed || !(q.slowTo === q.slowTo)));
  };
  const cmax = (r: MoveHitRun, k: 'slipPost' | 'jumpPost'): number => Math.max(0, ...controls(r).map((q) => q[k]).filter((x) => x === x));
  // slip: within max(0.05 m/s (the clip test's walking limit), 1.25 × the controls' worst); per-step pelvis velocity change:
  // within the controls' (or its own plain walking's) worst + g·dt (a body part pulled down no faster than falling)
  const G_DT = 9.81 / 60;
  const slipOk = (r: MoveHitRun): boolean => !(r.slipPost === r.slipPost) || r.slipPost <= Math.max(0.05, 1.25 * cmax(r, 'slipPost'));
  const jumpOk = (r: MoveHitRun): boolean => r.jumpPost <= Math.max(r.jumpPre, cmax(r, 'jumpPost')) + G_DT + 1e-9;
  const isLeg = (z: string): boolean => z === 'thighL' || z === 'thighR' || z === 'shin';
  /** Wounded / other stance after the hit relative to the same ratio in an unwounded walk at the speed walked after the
   *  hit (the control of the same source and seed at the commanded speed nearest min(command, cap)): a run is not
   *  symmetric (the clip run's stance ratio is 0.78), the walk it slows to is. */
  const limpRel = (r: MoveHitRun): number => {
    const vAfter = Math.min(r.speed, r.capAfter);
    let best: MoveHitRun | undefined;
    for (const q of runs) if (q.grade === 'none' && !(q.slowTo === q.slowTo) && q.source === r.source && q.seed === r.seed && (!best || Math.abs(q.speed - vAfter) < Math.abs(best.speed - vAfter))) best = q;
    if (!best || !(best.stanceRatioPost > 0)) return Number.NaN;
    const base = r.zone === 'thighR' ? 1 / best.stanceRatioPost : best.stanceRatioPost;
    return r.stanceRatioPost / base;
  };
  const ref = runs.filter((r) => r.physical);
  const refHold = (r: MoveHitRun): boolean => r.reachTime === r.reachTime && r.reachTime <= REACH_S(r.zone) && r.holdShare >= 0.8;
  const hold = refHold;
  const moving = runs.filter((r) => !r.physical && r.grade !== 'bleed' && r.grade !== 'none');
  // a take-over for a leg that cannot carry the walk (the wound's capability < legGoneCap: the injury director's leg-gone
  // handling) is the wound's consequence, not the hit's grade: counted apart
  const legGone = (r: MoveHitRun): boolean => r.tookOver && r.takeoverReason === 'wound';
  // per-run verdicts
  const verdict = (r: MoveHitRun): string[] => {
    const bad: string[] = [];
    if (r.gotGrade !== r.grade) bad.push(`grade ${r.gotGrade || 'none'}`);
    if (!clean(r)) bad.push('unclean');
    if (r.grade === 'light') { if (r.tookOver) bad.push('took over'); if (r.leftAnimation) bad.push('left animation'); if (r.fell) bad.push('fell'); }
    if (r.grade === 'medium' && !legGone(r)) { if (r.tookOver) bad.push('took over'); if (r.fell) bad.push('fell'); }
    if (r.grade === 'medium' && legGone(r) && !clean(r)) bad.push('leg gone unclean');
    if (r.grade === 'heavy' && !r.tookOver) bad.push('no take-over');
    if (r.grade !== 'heavy') { if (!slipOk(r)) bad.push('slip'); if (!jumpOk(r)) bad.push('speed jump'); }
    if (r.grade !== 'heavy' && isLeg(r.zone) && !r.tookOver && !(limpRel(r) <= LIMP_RATIO)) bad.push('limp');
    return bad;
  };
  out(`# Reactions while moving (${new Date().toISOString().slice(0, 10)}): ${runs.length} runs + ${again.length} determinism reruns, seeds ${seeds[0]}..${seeds[seeds.length - 1]}, ${((performance.now() - t0) / 1000).toFixed(0)} s`);
  out(`Hits: bullet from the front; light 0.6 × gradeLight, medium (gradeLight + gradeHeavy) / 2, heavy 1.2 × gradeHeavy of the part's region. Medium recovery: 1 s mean pelvis speed ≥ 0.95 × min(command, cap) within ${RECOVER_S} s in ≥ ${RECOVER_RATE * 100} % of seeds per cell. Hold: phase 4 (7 cm by 1.8 s / 3.0 s shin, ≥ 80 % of frames after).`);
  for (const source of sources) {
    out(`\n## ${source}: runs passing every check / runs (failures by kind)`);
    out(`| speed | zone | light | medium | heavy | medium recover s (median / max) | dip (min speed / target) | hold walking (light, medium) | hold standing ref | hand depth cm (walking / ref, max p95) | limp stance ratio (post / unwounded) | heavy outcome |`);
    out(`|---|---|---|---|---|---|---|---|---|---|---|---|`);
    for (const speed of speeds) for (const zone of zones) {
      const cell = moving.filter((r) => r.source === source && r.speed === speed && r.zone === zone);
      const g = (grade: string): string => {
        const rs = cell.filter((r) => r.grade === grade);
        if (!rs.length) return '-';
        const fails = new Map<string, number>();
        let pass = 0;
        for (const r of rs) { const b = verdict(r); if (b.length === 0) pass++; for (const x of b) fails.set(x, (fails.get(x) ?? 0) + 1); }
        let recBad = 0;
        if (grade === 'medium') recBad = rs.filter((r) => !legGone(r) && !(r.recoverTime <= RECOVER_S)).length;
        const lg = rs.filter(legGone).length;
        const extra = `${grade === 'medium' && recBad > 0 ? ` rec✗${recBad}` : ''}${lg ? ` [leg gone ${lg}]` : ''}`;
        return `${pass}/${rs.length}${fails.size ? ` (${[...fails].map(([k, v]) => `${k} ${v}`).join(', ')})` : ''}${extra}`;
      };
      const med = cell.filter((r) => r.grade === 'medium');
      const rt = med.map((r) => r.recoverTime).sort((a, b) => (a === a ? a : 99) - (b === b ? b : 99));
      const holdRs = cell.filter((r) => r.grade !== 'heavy' && r.handSent);
      const refRs = ref.filter((r) => r.zone === zone && r.handSent);
      const limp = cell.filter((r) => r.grade !== 'heavy' && isLeg(zone) && !r.tookOver).map(limpRel);
      const heavy = cell.filter((r) => r.grade === 'heavy');
      const dmax = (a: MoveHitRun[]): string => { const d = a.map((r) => r.handDepth).filter((x) => x === x); return d.length ? f(100 * Math.max(...d), 1) : '-'; };
      const ho = `${heavy.filter((r) => r.tookOver && !r.fell && clean(r)).length} rec / ${heavy.filter((r) => r.fell && clean(r)).length} clean fall / ${heavy.filter((r) => !clean(r)).length} unclean`;
      out(`| ${speed} | ${zone} | ${g('light')} | ${g('medium')} | ${g('heavy')} | ${rt.length ? `${f(rt[Math.floor((rt.length - 1) / 2)]!)} / ${f(rt[rt.length - 1]!)}` : '-'} | ${med.length ? f(Math.min(...med.map((r) => r.dipRatio))) : '-'} | ${holdRs.filter(hold).length}/${holdRs.length} | ${refRs.filter(refHold).length}/${refRs.length} | ${dmax(holdRs)} / ${dmax(refRs)} | ${limp.length ? `${f(Math.min(...limp))}..${f(Math.max(...limp))}` : '-'} | ${heavy.length ? ho : '-'} |`);
    }
  }
  // summary per grade
  out(`\n## Totals`);
  for (const source of sources) {
    const rs = moving.filter((r) => r.source === source);
    for (const grade of grades) {
      const g = rs.filter((r) => r.grade === grade);
      if (!g.length) continue;
      out(`- ${source} ${grade}: ${g.filter((r) => verdict(r).length === 0).length}/${g.length} pass every check${grade === 'medium' ? `; recovered within ${RECOVER_S} s ${g.filter((r) => r.recoverTime <= RECOVER_S).length}/${g.filter((r) => !legGone(r)).length} (leg gone: ${g.filter(legGone).length})` : ''}`);
    }
    const hr = rs.filter((r) => r.grade !== 'heavy' && r.handSent);
    out(`- ${source} hand on the wound while walking (light + medium, a hand sent): ${hr.filter(hold).length}/${hr.length}`);
  }
  // medium recovery rate per cell
  let cellsBad = 0, cells = 0;
  for (const source of sources) for (const speed of speeds) for (const zone of zones) {
    const m = moving.filter((r) => r.source === source && r.speed === speed && r.zone === zone && r.grade === 'medium' && !legGone(r));
    if (!m.length) continue;
    cells++;
    if (m.filter((r) => r.recoverTime <= RECOVER_S).length < RECOVER_RATE * m.length) cellsBad++;
  }
  if (cells) out(`- medium recovery rate ≥ ${RECOVER_RATE * 100} % within ${RECOVER_S} s: ${cells - cellsBad}/${cells} cells`);
  if (ref.length) out(`- standing physical reference (hand sent): hold ${ref.filter((r) => r.handSent && refHold(r)).length}/${ref.filter((r) => r.handSent).length}`);
  // bleed
  const bl = runs.filter((r) => r.grade === 'bleed');
  if (bl.length) {
    out(`\n## Bleed-out while walking (artery opened in the right thigh, 12 N·s bullet; light grade)`);
    out(`| source | speed | seed | staggers | speed every 5 s (m/s) | weak take-over at (s) | downed / unconscious at (s) | dead at (s) | fell | clean |`);
    out(`|---|---|---|---|---|---|---|---|---|---|`);
    for (const r of bl) out(`| ${r.source} | ${r.speed} | ${r.seed} | ${r.bleedStaggers} | ${r.speedAt.join(' ')} | ${f(r.weakAt, 1)} | ${f(r.collapseAt, 1)} | ${f(r.deadAt, 1)} | ${r.fell ? r.fallReason || 'yes' : 'no'} | ${clean(r) ? 'yes' : 'NO'} |`);
  }
  // determinism
  let detOk = 0;
  const detBad: string[] = [];
  for (const a of again) {
    const b = runs.find((r) => r.source === a.source && r.speed === a.speed && r.zone === a.zone && r.grade === a.grade && r.seed === a.seed && !r.physical && (r.slowTo === a.slowTo || (r.slowTo !== r.slowTo && a.slowTo !== a.slowTo)));
    if (b && b.hash === a.hash) detOk++; else detBad.push(`${a.source}/${a.speed}/${a.zone}/${a.grade}`);
  }
  if (again.length) out(`\nDeterminism: ${detOk}/${again.length} reruns reproduce their hash${detBad.length ? ` (differ: ${detBad.join(', ')})` : ''}.`);
  // seed variation: medium reactions differ between seeds (dip ratio spread)
  const spread = moving.filter((r) => r.grade === 'medium').map((r) => r.dipRatio).filter((x) => x === x);
  if (spread.length) out(`Seed variation: medium dip ratio ${f(Math.min(...spread))}..${f(Math.max(...spread))}.`);
  if (errors.length) { out(`\nErrors: ${errors.length}`); for (const e of errors.slice(0, 5)) out(`  ${e}`); }
  const outDir = resolve(root, 'reports', values.name!);
  mkdirSync(outDir, { recursive: true });
  writeFileSync(join(outDir, 'report.md'), lines.join('\n') + '\n');
  writeFileSync(join(outDir, 'summary.json'), JSON.stringify({ seeds, sources, speeds, zones, grades, runs, again, errors }, null, 1) + '\n');
  process.exit(0);
}
