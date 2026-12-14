/**
 * Dev tool: re-measure the planner's reach table (planner.ts REACH_TABLE_PITCH) from bodyBalanceB recovery swings.
 *
 *   npx tsx tests/integration/balance2/reachtable.ts --tune '<candidate JSON>' [--seeds 1,2,3,4,5] [--out swings.jsonl]
 *
 * Runs pushes 30-100 N·s in 8 directions, hits 60, shoves, double pushes and the random set (varied by index) with the given tuning and the reach cap off
 * (reachModel 0, so the planner commands the full step), and records every recovery swing: commanded duration, direction
 * in the heading frame (0 forward, 90 outward to the swing foot's side, 180 backward), commanded distance from lift-off,
 * and the distance travelled toward the target at touchdown. Swings during or after a give-up and voluntary (closing)
 * steps are left out. The table entry is the median travel of the swings commanded at least LONG m (the level where the
 * travel saturates; a percentile over all swings is diluted by the short commands), by direction and duration bin; cells
 * with fewer than MIN_N long swings print the current value with a '*'. Seeds of one scenario often repeat the same swing almost
 * exactly (the seeded sensor noise is small), so a swing counts only once: a swing of the same scenario and recovery step whose
 * duration, direction, command and travel are all within DUP of one already counted is a duplicate (n = distinct swings, the raw
 * count in brackets). Also prints the touchdown-to-touchdown interval by recovery step index (for the capturability simulation's capT).
 */
import { BALANCE_B_TUNING } from '../../../src/behaviours/library/balance2/index.js';
import { REACH_DIRS, REACH_T, REACH_TABLE_PITCH } from '../../../src/behaviours/library/balance2/planner.js';
import { ALL_SCENARIOS } from '../../../src/harness/index.js';
import { runOfficial } from './official.js';
import { writeFileSync } from 'node:fs';

const LONG = 0.6, MIN_N = 8;
// duplicate tolerance: duration (s), direction (deg), command and travel (m)
const DUP = { dur: 0.01, ang: 5, cmd: 0.02, got: 0.02 } as const;
const arg = (k: string, d: string): string => { const i = process.argv.indexOf(k); return i > 0 ? process.argv[i + 1]! : d; };
Object.assign(BALANCE_B_TUNING, JSON.parse(process.env.B2TUNE ?? '{}'), JSON.parse(arg('--tune', '{}')), { reachModel: 0 });
const seeds = arg('--seeds', '1,2,3,4,5').split(',').map(Number), outFile = arg('--out', '');
const pats = [/^push-\d{3}-(30|45|60|75|100)$/, /^hit-.*-60$/, /^shove-\d{3}$/, /^double-push-.*$/, /^random-.*$/];

interface Swing { sc: string; seed: number; step: number; dur: number; ang: number; cmd: number; got: number }
const swings: Swing[] = [], intervals: number[][] = [];
for (const sc of ALL_SCENARIOS.filter((s) => pats.some((p) => p.test(s.name)))) for (const seed of seeds) {
  let cur: any = null, pend: any[] = [], k = 0, lost = false, lastTd = -1, step = 0;
  await runOfficial(sc.name, seed, { onStep: (c, ctrl) => {
    k++; const d = (ctrl as any)?.debug, s = c.sensors as any; if (!d) return;
    const fp = (f: number) => (f === 0 ? s.footL : s.footR).position;
    if (d.mode === 3) lost = true;
    // distance travelled toward the target, 3 frames after touchdown (the foot has settled)
    for (const p of pend) if (k === p.at) {
      const q = fp(p.side); const ux = p.tx - p.sx, uz = p.tz - p.sz, ul = Math.hypot(ux, uz) || 1;
      swings.push({ sc: sc.name, seed, step: p.step, dur: p.dur, ang: p.ang, cmd: ul, got: ((q[0] - p.sx) * ux + (q[2] - p.sz) * uz) / ul });
    }
    pend = pend.filter((p) => p.at > k);
    const sw = d.mode === 2 ? d.swingSide : -1;
    if (cur && sw !== cur.side) {
      if (!lost && !cur.vol) pend.push({ ...cur, at: k + 3 });
      if (!lost) { step++; if (lastTd >= 0) (intervals[step] ??= []).push((k - lastTd) / 60); lastTd = k; }
      cur = null;
    }
    if (sw >= 0 && !cur) { const q = fp(sw); cur = { side: sw, sx: q[0], sz: q[2], dur: d.swingDur, tx: 0, tz: 0, ang: 0, vol: d.closing ? 1 : 0, step: step + 1 }; }
    if (cur) {
      cur.tx = d.swingTarget[0]; cur.tz = d.swingTarget[2]; cur.dur = d.swingDur; cur.vol = d.closing ? 1 : cur.vol;
      const h = d.xiDbg[4], fx = Math.sin(h), fz = Math.cos(h), sg = cur.side === 0 ? 1 : -1;
      const wx = cur.tx - cur.sx, wz = cur.tz - cur.sz, lat = (wx * fz - wz * fx) * sg, lon = wx * fx + wz * fz;
      cur.ang = Math.atan2(Math.max(0, lat), lon) * 180 / Math.PI;
    }
  } });
}
if (outFile) writeFileSync(outFile, swings.map((w) => JSON.stringify(w)).join('\n') + '\n');
const distinct: Swing[] = [];
for (const w of swings) if (!distinct.some((u) => u.sc === w.sc && u.step === w.step && Math.abs(u.dur - w.dur) <= DUP.dur && Math.abs(u.ang - w.ang) <= DUP.ang
  && Math.abs(u.cmd - w.cmd) <= DUP.cmd && Math.abs(u.got - w.got) <= DUP.got)) distinct.push(w);

const med = (a: number[]): number => { const b = [...a].sort((x, y) => x - y); return b.length ? b[Math.floor(b.length / 2)]! : NaN; };
const near = (v: number, arr: Float64Array): number => { let b = 0; for (let i = 1; i < arr.length; i++) if (Math.abs(arr[i]! - v) < Math.abs(arr[b]! - v)) b = i; return b; };
const names = ['forward', 'forward-outward', 'outward', 'backward-outward', 'backward'];
console.log(`${distinct.length} distinct recovery swings (${swings.length} raw); table: median travel of distinct swings commanded >= ${LONG} m (n [raw]), '*' = fewer than ${MIN_N}, current value kept`);
console.log('REACH_TABLE_PITCH = Float64Array.of(');
for (let i = 0; i < REACH_DIRS.length; i++) {
  const cells: string[] = [], info: string[] = [];
  for (let j = 0; j < REACH_T.length; j++) {
    const inCell = (w: Swing): boolean => near(w.ang, REACH_DIRS) === i && near(w.dur, REACH_T) === j && w.cmd >= LONG;
    const a = distinct.filter(inCell).map((w) => w.got), raw = swings.filter(inCell).length;
    cells.push(a.length >= MIN_N ? med(a).toFixed(2) : REACH_TABLE_PITCH[3 * i + j]!.toFixed(2) + '*');
    info.push(`T${REACH_T[j]} n${a.length} [${raw}]`);
  }
  console.log(`  ${cells.join(', ')}, // ${names[i]} (${info.join(', ')})`);
}
console.log(');');
console.log('touchdown-to-touchdown interval by recovery step (median s, n): ' + intervals.map((a, i) => (a ? `step ${i}: ${med(a).toFixed(3)} (${a.length})` : '')).filter(Boolean).join(', '));
