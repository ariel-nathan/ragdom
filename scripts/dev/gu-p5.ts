/** Dev: one phase 5 scenario / seed with its checks.  npx tsx scripts/dev/gu-p5.ts <scenario> [seed]  (GU_DEBUG=1 for player traces) */
import { PHASE5_SCENARIOS, phase5Checks, runPhase5 } from '../../src/harness/scenarios/phase5/index.js';
const s = PHASE5_SCENARIOS.find((x) => x.name === process.argv[2]);
if (!s) throw new Error(`unknown scenario; one of ${PHASE5_SCENARIOS.map((x) => x.name).join(', ')}`);
const a = await runPhase5(s, Number(process.argv[3] ?? 1));
const { events, ...rest } = a;
console.log(events.join('\n'));
console.log(JSON.stringify(rest));
for (const c of phase5Checks(s, a)) if (!c.pass) console.log('FAIL', c.name, c.value, c.op, c.limit);
