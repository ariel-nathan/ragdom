// @ts-nocheck
// Lying-class trace of one phase 3 protective fall: every 0.1 s after the fall start the fall phase, the chest axes
// (forward / left world y) and the class they give, plus the events. Usage: [P3_FALL=..] npx tsx scripts/dev/rest-trace.ts <scenario> [seeds=1-3] [every=6]
import { runScenario } from '../../src/harness/runner.js';
import { PHASE3_SCENARIOS } from '../../src/harness/scenarios/phase3/index.js';
import { setPhase3PushScale } from '../../src/harness/scenarios/phase3/scenarios.js';
if (process.env.P3_SCALE) setPhase3PushScale(Number(process.env.P3_SCALE));
import { createWorld } from '../../src/world/index.js';
const base = PHASE3_SCENARIOS.find((s) => s.name === process.argv[2]);
const [a, b] = (process.argv[3] ?? '1-3').split('-').map(Number);
const every = Number(process.argv[4] ?? 6);
for (let seed = a; seed <= (b ?? a); seed++) {
  let step = 0; const line = [];
  const sc = { ...base, onAfterStep(ctx) {
    base.onAfterStep?.(ctx); step++;
    const c = ctx.character, s = c.sensors;
    const l = c.behaviours.layers.find((x) => x.behaviour === 'bodyFall');
    for (const e of c.behaviours.events) if (['impact', 'settling', 'rollDone', 'atRest', 'unstall', 'restUnload'].includes(e.type)) line.push(`${(step / 60).toFixed(2)} ${e.type} ${JSON.stringify(e.data ?? {}).slice(0, 60)}`);
    if (!l || step % every) return;
    const f = s.chestForward[1], lf = s.chestLeft[1];
    const cls = Math.abs(f) >= Math.abs(lf) ? (f < 0 ? 'P' : 'S') : (lf < 0 ? 'L' : 'R');
    let mp = 0, mi = 0; for (let i = 0; i < c.rig.partCount; i++) { const o = i * 13 + 7; const v = Math.hypot(s.states[o], s.states[o + 1], s.states[o + 2]); if (v > mp) { mp = v; mi = i; } }
    const pf = s.partForce, ld = pf ? ['hand_l', 'forearm_l', 'hand_r', 'forearm_r'].map((n) => pf[c.rig.partIndex(n)]!) : [0, 0, 0, 0];
    const im = l.impl as { fz?: Uint8Array; aJ?: Float64Array; debug: { restPick: Int8Array } };
    line.push(`${(step / 60).toFixed(2)} ph${l.impl.debug.phase} ${cls} armload ${(ld[0]! + ld[1]!).toFixed(0)}/${(ld[2]! + ld[3]!).toFixed(0)} pick ${Array.from(im.debug.restPick).join(',')} fz ${im.fz ? Array.from(im.fz).reduce((a, b) => a + b, 0) : '-'} max ${mp.toFixed(2)} ${c.rig.partNames[mi]} f${f.toFixed(2)} l${lf.toFixed(2)} v${Math.hypot(...s.comVel).toFixed(2)} wrot${s.trunkAngVel.map((x) => x.toFixed(1)).join(',')}`);
  } };
  await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [seed] });
  console.log(`--- ${base.name} seed ${seed}\n` + line.join('\n'));
}
