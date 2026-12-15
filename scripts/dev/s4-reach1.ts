// @ts-nocheck
// One reach-table case (or a few) with dist / contact / limit violation. [RAGDOM_SPINE=4] npx tsx scripts/dev/s4-reach1.ts <site,...> <posture,...> [hand]
import { runReachTable } from '../../tests/integration/behaviours/reachTable.js';
const sites = process.argv[2].split(','), postures = process.argv[3].split(','), hand = process.argv[4];
const rows = await runReachTable({ sites, postures, ...(hand ? { hands: () => [hand] } : {}) });
for (const r of rows) console.log(r.site.padEnd(14), r.hand.padEnd(5), r.posture.padEnd(8), (100 * r.dist).toFixed(2), 'cm', r.contact ? 'contact' : 'NO', 'lim', r.maxLimitViolationDeg.toFixed(2), 'rest', r.handRest.map((v) => v.toFixed(3)).join(','));
process.exit(0);
