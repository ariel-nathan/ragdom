/** Dev: run one anim scenario + seed with events. npx tsx scripts/dev/anim-one.ts <scenario> <seed> [procedural|clip] */
import { ANIM_SCENARIOS, runAnim } from '../../src/harness/scenarios/animated/index.js';
const sc = ANIM_SCENARIOS.find((s) => s.name === process.argv[2]);
if (!sc) throw new Error('no scenario');
const r = await runAnim(sc, Number(process.argv[3] ?? 1), process.argv[4] === 'clip' ? 'clip' : 'procedural');
const { events, ...rest } = r;
console.log(events.join('\n'));
console.log(JSON.stringify(rest));
