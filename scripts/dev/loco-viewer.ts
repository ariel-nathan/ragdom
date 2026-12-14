/**
 * Dev probe: the viewer's layer stack around a walker (bodyBalanceB at priority 0 started by the host, armsCounterbalance
 * at PRIORITY.upperBody, the tone layer at 100, an InjuryDirector), CharacterController with startBalance/handleFalls
 * false, walk straight at --v from t = 1 s. Prints the time of the first fall (pelvis < 0.6 m) and arm/trunk numbers.
 *   tsx scripts/dev/loco-viewer.ts --v 0.4 --arms natural|classic|off --t 20 --seed 1 [--every 1]
 *   injury: --femoral <t> [--hitPart thigh_l --hitDir [1,0,0]] [--favCap 0.6 --favGain 1.5 --favRate 0.6|Infinity] [--timeScale 4] [--wire 1]
 */
import { createWorld } from '../../src/world/index.js';
import { createToneController } from '../../src/harness/scenarios/kit.js';
import { flatTerrain } from '../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../src/harness/scenarios/terrainSpawn.js';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index.js';
import { armsCounterbalance } from '../../src/behaviours/library/armsCounterbalance.js';
import { InjuryDirector } from '../../src/behaviours/library/injury/index.js';
import { CharacterController } from '../../src/behaviours/library/locomotion/index.js';
import { PRIORITY } from '../../src/behaviours/types.js';

const arg = (k: string, d: string): string => { const i = process.argv.indexOf('--' + k); return i >= 0 ? process.argv[i + 1]! : d; };
const v = +arg('v', '0.4'), T = +arg('t', '20'), seed = +arg('seed', '1'), arms = arg('arms', 'natural'), every = +arg('every', '0');
const params = JSON.parse(arg('params', '{}'));
const armParams = JSON.parse(arg('armParams', '{}'));
const injury = arg('injury', '1') === '1';
const femoral = +arg('femoral', '-1'), timeScale = +arg('timeScale', '1'), wire = arg('wire', '1') === '1';
const hitPart = arg('hitPart', 'thigh_r'), hitDir = JSON.parse(arg('hitDir', '[-1,0,0]')), favCap = +arg('favCap', '0.6'), favGain = +arg('favGain', '1.5'), favRate = +arg('favRate', '0.6');
const strength = +arg('strength', '1'), favL = +arg('favL', '0'), favR = +arg('favR', '0'), weakAt = +arg('weakAt', '-1'), stopAt = +arg('stopAt', '-1');

function defaultsOf(def: { params: Record<string, { default: unknown }> }): Record<string, unknown> {
  const o: Record<string, unknown> = {};
  for (const [k, p] of Object.entries(def.params)) o[k] = p.default;
  return o;
}

const world = await createWorld({ seed });
const c = spawnOnTerrain(world, flatTerrain(world), { heading: 0 });
c.behaviours.start(bodyBalanceB as never, defaultsOf(bodyBalanceB as never) as never, { priority: 0, fadeIn: 0 });
if (arms !== 'off') c.behaviours.start(armsCounterbalance as never, { ...defaultsOf(armsCounterbalance as never), style: arms, ...armParams } as never, { priority: PRIORITY.upperBody, fadeIn: 0 });
const tone = createToneController(1);
c.behaviours.start(tone.def, {}, { fadeIn: 0, priority: 100 }).setWeight(0);
const inj = injury ? new InjuryDirector(c, { config: { timeScale } }) : null;
const cc = new CharacterController(c, { startBalance: false, handleFalls: false, params, favourRate: favRate });
cc.setCondition({ strength, favourLeft: favL, favourRight: favR });
const dt = 1 / 60;
const steps: { t: number; foot: string; z: number }[] = [];
let fell = -1;
const hand = ['hand_l', 'lowerarm_l', 'forearm_l'].map((n) => c.rig.partNames.indexOf(n)).find((k) => k >= 0)!;
let hMin = 1e9, hMax = -1e9, nSat = 0, nArm = 0;
const jt = new Float32Array(c.rig.jointCount * 4);
const shJ = c.rig.jointIndex('shoulder_l');
for (let i = 0; i < Math.round(T / dt); i++) {
  const t = i * dt;
  cc.setVelocity(0, t >= 1 ? v : 0);
  world.step();
  inj?.update(dt);
  if (inj && femoral >= 0 && Math.abs(t - femoral) < dt / 2) {
    const w = inj.applyHit({ part: hitPart, direction: hitDir, impulse: 4, kind: 'bullet', arterial: true });
    console.log(`  ${t.toFixed(2)} femoral hit: zone ${w.zone} severity ${w.severity.toFixed(2)}`);
  }
  if (inj && wire) { // the proposed injury → walker wiring: strength, and favour from leg wounds (as the director does for balance)
    let fl = 0, fr = 0;
    for (const w of inj.wounds) if (/thigh|knee|shin|foot/.test(w.zone)) { const f = Math.min(favCap, favGain * w.severity); if (w.side > 0) fl = Math.max(fl, f); else if (w.side < 0) fr = Math.max(fr, f); }
    cc.setCondition({ strength: inj.strength, favourLeft: fl, favourRight: fr });
  }
  if (every > 0 && inj && i % Math.round(every / dt) === 0) console.log(`  inj stage ${inj.stage} strength ${inj.strength.toFixed(2)} cap ${cc.speedCap.toFixed(2)}`);
  if (weakAt >= 0 && Math.abs(t - weakAt) < dt / 2) cc.setCondition({ strength: 0.2 });
  if (stopAt >= 0 && Math.abs(t - stopAt) < dt / 2) cc.stop();
  cc.update();
  for (const e of cc.events) { if (e.type === 'footstep') steps.push({ t, foot: e.foot, z: e.z }); else if (e.type === 'modeChanged') console.log(`  ${t.toFixed(2)} mode ${e.mode}`); }
  const st = c.sensors;
  if (every > 0 && i % Math.round(every / dt) === 0) {
    const d = cc.loco?.debug;
    console.log(`t ${t.toFixed(2)} mode ${cc.state.mode} spd ${cc.state.speed.toFixed(2)} pelY ${st.states[c.rig.pelvis * 13 + 1]!.toFixed(3)} com ${st.com[0]!.toFixed(2)},${st.com[2]!.toFixed(2)} xiErr ${d ? Math.hypot(d.xi[0]! - d.xiRef[0]!, d.xi[1]! - d.xiRef[1]!).toFixed(3) : '-'} layers ${c.behaviours.layers.filter((l) => l.status === 'running').map((l) => l.behaviour).join(',')}`);
  }
  if (t > 5 && cc.loco) { // left hand fore-aft relative to the pelvis (m), shoulder saturation
    const hz = st.states[hand * 13 + 2]! - st.states[c.rig.pelvis * 13 + 2]!;
    hMin = Math.min(hMin, hz); hMax = Math.max(hMax, hz);
    if (c.readJointTorques && c.readJointTorques(jt)) { nSat += jt[4 * shJ + 3]! > 0 ? 1 : 0; nArm++; }
  }
  if (fell < 0 && st.com[1]! < 0.6) { fell = t; break; }
}
{ // per-foot step timing / length (steady part, t > 5 s): time and fore-aft distance since the other foot's touchdown
  const acc: Record<string, number[]> = { l: [0, 0, 0], r: [0, 0, 0] };
  for (let i = 1; i < steps.length; i++) { const a = steps[i]!, b = steps[i - 1]!; if (a.t < 5 || a.foot === b.foot) continue; const q = acc[a.foot]!; q[0]! += a.t - b.t; q[1]! += a.z - b.z; q[2]!++; }
  for (const f of ['l', 'r']) { const q = acc[f]!; if (q[2]) console.log(`  onto ${f}: step time ${(q[0]! / q[2]!).toFixed(3)} s, length ${(q[1]! / q[2]!).toFixed(3)} m (${q[2]})`); }
}
console.log(`speed (t>5) ${(steps.length > 2 ? '' : '')}cap ${cc.speedCap.toFixed(2)}; hand swing ${(hMax - hMin).toFixed(3)} m (${hMin.toFixed(2)}..${hMax.toFixed(2)}), shoulder sat ${(nSat / Math.max(1, nArm)).toFixed(2)}`);
console.log(`v ${v} arms ${arms} seed ${seed}: ${fell < 0 ? `held ${T} s` : `fell at ${fell.toFixed(2)} s`}; com z ${c.sensors.com[2]!.toFixed(2)}`);
