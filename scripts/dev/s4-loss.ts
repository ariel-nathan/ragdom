// @ts-nocheck
// Per seed: state at the push+0.1 s, at balanceLost and 0.35 s later (com velocity, pelvis lean lateral/back deg), head impulse, pass.
// Usage: [RAGDOM_SPINE=4] npx tsx scripts/dev/s4-loss.ts <scenario> [nSeeds]
import { runScenario } from '../../src/harness/runner.js';
import { PHASE3_SCENARIOS, analyseFall, phase3HeightAt } from '../../src/harness/scenarios/phase3/index.js';
import { createWorld } from '../../src/world/index.js';
const base = PHASE3_SCENARIOS.find((s) => s.name === process.argv[2]);
const n = Number(process.argv[3] ?? 10);
const lean = (st, i) => { const o = i * 13 + 3, x = st[o], y = st[o + 1], z = st[o + 2], w = st[o + 3]; const u = [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)]; return (Math.atan2(u[0], u[1]) * 57.3).toFixed(0) + '/' + (Math.atan2(u[2], u[1]) * 57.3).toFixed(0); };
for (let seed = 1; seed <= n; seed++) {
  let step = 0, tl = -1; const out = [];
  const sc = { ...base, onAfterStep(ctx) {
    base.onAfterStep?.(ctx); step++;
    const c = ctx.character, s = c.sensors, t = step / 60;
    const snap = (tag) => out.push(`${tag}@${t.toFixed(2)} v ${s.comVelocity ? '' : ''}${(s.com[0]).toFixed(2)},${(s.com[2]).toFixed(2)} L ${s.angularMomentum[0].toFixed(0)},${s.angularMomentum[2].toFixed(0)} pel ${lean(s.states, c.rig.pelvis)} ch ${lean(s.states, c.rig.chest)}`);
    if (step === 66) snap('p+.1');
    if (tl < 0 && c.behaviours.events.some((e) => e.type === 'balanceLost')) { tl = step; snap('lost'); }
    if (tl > 0 && step === tl + 21) snap('+.35');
  } };
  const rs = await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [seed] });
  const a = analyseFall(rs[0].recording, phase3HeightAt(base.name));
  console.log(seed, rs[0].checks.every((c) => c.pass) ? 'PASS' : 'fail', 'hJ', a.headImpulse.toFixed(1), '|', out.join(' | '));
}
