// @ts-nocheck
// Search protective phase 3 runs that end seated and propped on straight loaded arms with P3_FALL (default restUnload off),
// and runs whose end pose has joints at limits without the rest ease. Usage: [RAGDOM_SPINE=4] npx tsx scripts/dev/s4-propsearch.ts <regex> [nSeeds] [mode prop|ease]
import { runScenario } from '../../src/harness/runner.js';
import { PHASE3_SCENARIOS } from '../../src/harness/scenarios/phase3/index.js';
import { createWorld } from '../../src/world/index.js';
import { measureJoint, measurePose } from '../../src/behaviours/library/falls/fall.js';
import { easeModes, easePose } from '../../src/behaviours/library/falls/ease.js';
const re = new RegExp(process.argv[2]), n = Number(process.argv[3] ?? 10), mode = process.argv[4] ?? 'prop';
process.env.P3_FALL = mode === 'prop' ? '{"restUnload":false}' : '{"restEase":0}';
for (const base of PHASE3_SCENARIOS.filter((s) => re.test(s.name) && s.name.endsWith('@protective'))) {
  for (let seed = 1; seed <= n; seed++) {
    let step = 0, out = '';
    const N = Math.round(base.duration * 60), q = new Float64Array(4);
    const sc = { ...base, onAfterStep(ctx) {
      base.onAfterStep?.(ctx); step++;
      if (step !== N) return;
      const c = ctx.character, rig = c.rig, st = c.sensors.states, f = c.sensors.partForce;
      if (mode === 'prop') {
        let load = 0, em = Infinity, both = 0; const per = [];
        for (const sd of ['l', 'r']) {
          const ld = f[rig.partIndex('hand_' + sd)] + f[rig.partIndex('forearm_' + sd)];
          load = Math.max(load, ld);
          measureJoint(rig, st, rig.jointIndex('elbow_' + sd), q, 0);
          const e = (2 * Math.atan2(Math.hypot(q[0], q[1], q[2]), Math.abs(q[3])) * 180) / Math.PI;
          em = Math.min(em, e); if (ld > 40 && e < 15) both++;
          per.push(`${sd} ${ld.toFixed(0)}N ${e.toFixed(1)}deg`);
        }
        if (load > 60 && em < 10) out = `${both === 2 ? 'BOTH ' : ''}${per.join(' | ')} chestY ${st[rig.partIndex('spine_upper') * 13 + 1].toFixed(2)}`;
      } else {
        const P = new Float32Array(4 * rig.jointCount), E = new Float32Array(P.length), mv = new Uint8Array(rig.jointCount);
        measurePose(rig, st, P);
        easePose(rig, easeModes(rig), Math.PI / 180, P, E, mv);
        const js = rig.jointNames.filter((_n, j) => mv[j] === 1);
        if (js.length) out = js.join(',');
      }
    } };
    await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [seed] });
    if (out) console.log(base.name, seed, out);
  }
}
