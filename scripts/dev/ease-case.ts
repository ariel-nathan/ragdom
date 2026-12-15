// @ts-nocheck
/** Dev: the falls.real rest-ease check over seeds (template rest; joints at limits with restEase 0 / default, rest phase, end speed). npx tsx scripts/dev/ease-case.ts [scenario] [seeds] */
import { createWorld } from '../../src/world/index.js';
import { runScenario } from '../../src/harness/runner.js';
import { PHASE3_SCENARIOS } from '../../src/harness/scenarios/phase3/index.js';
import { measurePose } from '../../src/behaviours/library/falls/fall.js';
import { easeModes, easePose } from '../../src/behaviours/library/falls/ease.js';
const name = process.argv[2] ?? 'p3-push100-315@protective';
const seeds = (process.argv[3] ?? '1,2,3,4,5,6,7,8,9,10').split(',').map(Number);
const base = PHASE3_SCENARIOS.find((s) => s.name === name);
async function atLimit(fall, seed) {
  process.env.P3_FALL = JSON.stringify({ restPose: 'template', ...JSON.parse(fall) });
  let step = 0, endSpeed = 0, joints = [], restPhase = false;
  const N = Math.round(base.duration * 60);
  const sc = { ...base, onAfterStep(ctx) {
    base.onAfterStep?.(ctx); step++;
    const c = ctx.character, rig = c.rig;
    if (step > N - 60) endSpeed = Math.max(endSpeed, c.sensors.maxPartSpeed);
    if (step !== N) return;
    const fl = c.behaviours.layers.find((l) => l.behaviour === 'bodyFall');
    restPhase = fl?.impl?.debug.phase === 4;
    const P = new Float32Array(4 * rig.jointCount), E = new Float32Array(P.length), mv = new Uint8Array(rig.jointCount);
    measurePose(rig, c.sensors.states, P);
    easePose(rig, easeModes(rig), Math.PI / 180, P, E, mv);
    joints = rig.jointNames.filter((_n, j) => mv[j] === 1);
  } };
  try { await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [seed] }); } finally { delete process.env.P3_FALL; }
  return { joints, endSpeed, restPhase };
}
for (const s of seeds) {
  const off = await atLimit('{"restEase":0}', s), on = await atLimit('{}', s);
  const ok = off.joints.length > 0 && on.joints.length === 0 && on.restPhase && on.endSpeed < 0.1;
  console.log(`seed ${s}: off [${off.joints}] on [${on.joints}] rest ${on.restPhase} end ${on.endSpeed.toFixed(3)} ${ok ? 'QUALIFIES' : ''}`);
}
