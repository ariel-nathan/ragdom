// Dev: one phase 5 scenario over seeds, one line per run (clip, pass, failed checks).
//   npx tsx scripts/dev/gu-p5many.ts <scenario> [seeds 1,2,..]   (RAGDOM_SPINE=4: 21 parts)
import { PHASE5_SCENARIOS, runPhase5 } from '../../src/harness/scenarios/phase5/run.js';
import { phase5Checks } from '../../src/harness/scenarios/phase5/judge.js';
const s = PHASE5_SCENARIOS.find((x) => x.name === process.argv[2]);
if (!s) throw new Error('no scenario');
const seeds = (process.argv[3] ?? '1,2,3,4,5,6,7,8,9,10').split(',').map(Number);
for (const seed of seeds) {
  const a = await runPhase5(s, seed);
  const bad = phase5Checks(s, a).filter((c) => !c.pass);
  console.log(`${s.name} seed ${seed}: ${a.startPose}/${a.clip} ${bad.length ? 'FAIL ' + bad.map((c) => `${c.name}=${c.value.toFixed(3)}`).join('; ') : 'pass'}  speed ${Math.max(a.blendSpeed, a.playSpeed).toFixed(2)} slip ${(1000 * Math.max(a.slipHand, a.slipFoot)).toFixed(1)}mm`);
}
