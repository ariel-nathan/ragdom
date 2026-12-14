/** Dev: per-stance contact-point slide of the left foot in one judged run. npx tsx scripts/dev/loco-slide.ts <scenario> <seed> '<params>' */
import { LOCO_SCENARIOS, runLocomotion, COLS } from '../../src/harness/scenarios/locomotion/index.js';
const spec = LOCO_SCENARIOS.find((s) => s.name === process.argv[2])!;
const r = await runLocomotion(spec, Number(process.argv[3] ?? 1), JSON.parse(process.argv[4] ?? '{}'));
const col = (i: number, c: number): number => r.data[i * COLS + c]!;
let start = -1, ax = 0, az = 0, shown = 0;
const seg: string[] = [];
for (let i = 0; i < r.n && shown < 6; i++) {
  if (col(i, 0) < 4) continue;
  if (col(i, 10) > 0) {
    if (start < 0) { start = i; ax = 0; az = 0; seg.length = 0; }
    if (i - start > 3) { ax += col(i, 25) * r.dt; az += col(i, 26) * r.dt; }
    if ((i - start) % 3 === 0) seg.push(`${col(i, 0).toFixed(2)} ph${col(i, 18)} R${col(i, 11)} (${(ax * 100).toFixed(1)},${(az * 100).toFixed(1)})`);
  } else if (start >= 0) { console.log(`stance L ${col(start, 0).toFixed(2)}-${col(i, 0).toFixed(2)}: ${seg.join(' | ')}`); start = -1; shown++; }
}
