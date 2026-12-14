/**
 * Dev: minimum assist level that holds each rung (30 s, no fall) on every seed. Level L sets assistForward =
 * assistLateral = assistUpright = L (fractions of m·g, saturating at 0.1 m / 0.2 rad error) and assistMax = L (total
 * bound), assistLift 0. Levels are tried in ascending order; a level fails at its first falling seed.
 *   tsx scripts/dev/loco-assist-min.ts [--seeds 1..10] [--filter stair] [--levels 0,0.02,0.04,0.06,0.1,0.15,0.2,0.3] [--params JSON]
 */
import { LOCO_SCENARIOS, runLocomotion, COLS } from '../../src/harness/scenarios/locomotion/index.js';

const arg = (k: string, d: string): string => { const i = process.argv.indexOf('--' + k); return i >= 0 ? process.argv[i + 1]! : d; };
const seeds = arg('seeds', '1,2,3,4,5,6,7,8,9,10').split(',').map(Number);
const filters = arg('filter', 'rung,stair').split(',');
const levels = arg('levels', '0,0.02,0.04,0.06,0.1,0.15,0.2,0.3').split(',').map(Number);
const base = JSON.parse(arg('params', '{"recoverHandOver":0}'));

for (const spec of LOCO_SCENARIOS.filter((s) => filters.some((f) => s.name.includes(f)))) {
  let found = -1, detail = '';
  for (const L of levels) {
    const p = { ...base, assistForward: L, assistLateral: L, assistUpright: L, assistLift: 0, assistMax: L };
    let ok = true, meanA = 0, maxA = 0, fellAt = '';
    for (const seed of seeds) {
      const r = await runLocomotion(spec, seed, p);
      let fell = -1, as = 0, m = 0;
      for (let i = 0; i < r.n; i++) {
        const o = i * COLS;
        if (r.data[o + 17]! > 0 || r.data[o + 7]! < 0.6) { fell = r.data[o]!; break; }
        as += r.data[o + 31]!; m++; maxA = Math.max(maxA, r.data[o + 31]!);
      }
      meanA += m ? as / m : 0;
      if (fell >= 0) { ok = false; fellAt = `seed ${seed} fell at ${fell.toFixed(1)} s`; break; }
    }
    console.log(`  ${spec.name} L=${L}: ${ok ? `holds ${seeds.length}/${seeds.length}, assist mean ${(meanA / seeds.length).toFixed(3)} max ${maxA.toFixed(3)} of m·g` : fellAt}`);
    if (ok) { found = L; detail = `mean ${(meanA / seeds.length).toFixed(3)}, max ${maxA.toFixed(3)}`; break; }
  }
  console.log(`${spec.name}: minimum assist level ${found < 0 ? `> ${levels[levels.length - 1]}` : `${found} (${detail})`}`);
}
