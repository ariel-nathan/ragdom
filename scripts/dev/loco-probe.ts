/**
 * Dev probe for the locomotion controller: spawn on flat ground, walk at --v m/s for --t s, stop, print a trace.
 *   npx tsx scripts/dev/loco-probe.ts [--v 1.4] [--t 6] [--seed 1] [--every 0.25]
 */
import { createWorld } from '../../src/world/index.js';
import { flatTerrain } from '../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../src/harness/scenarios/terrainSpawn.js';
import { CharacterController } from '../../src/behaviours/library/locomotion/index.js';
import { STATE_STRIDE } from '../../src/core/types.js';
import { jointRotVec } from '../../src/harness/scenarios/phase4/scenarios.js';
import { getJointAngles } from '../../src/behaviours/anatomy.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const V = Number(opt('v', '1.4')), T = Number(opt('t', '6')), seed = Number(opt('seed', '1')), every = Number(opt('every', '0.25'));
const turn = Number(opt('turn', '0'));
const world = await createWorld({ seed });
const terrain = flatTerrain(world);
const c = spawnOnTerrain(world, terrain, { heading: 0 });
const pj = opt('params', ''); const cc = new CharacterController(c, pj ? { params: JSON.parse(pj) } : {});
const dt = 1 / 60;
const total = 1 + T + 3;
let steps = 0;
const RV = new Float64Array(3); const ang: Record<string, number> = {};
const hipInfo = (): string => { let o = ''; for (const n of ['hip_l','hip_r','knee_l','knee_r']) { const j = c.rig.jointIndex(n); jointRotVec(c.rig, c.sensors.states, j, RV); getJointAngles(c.rig, c.control.pose, j, ang as never); const act = n.startsWith('hip') ? -RV[0]! : RV[0]!; o += `${n}:${(ang.flexion!*57.3).toFixed(0)}/${(act*57.3).toFixed(0)} `; } return o; };
const jt = new Float32Array(c.rig.jointCount * 4);
const sat = (): string => { if (!c.readJointTorques || !c.readJointTorques(jt)) return '-'; let o = ''; for (const n of ['hip_l','knee_l','ankle_l','hip_r','knee_r','ankle_r']) { const j = c.rig.jointIndex(n); o += Math.hypot(jt[4*j]!, jt[4*j+1]!, jt[4*j+2]!).toFixed(0) + (jt[4*j+3]! > 0 ? '*' : '') + ' '; } return o; };
for (let i = 0; i < Math.round(total / dt); i++) {
  const t = i * dt;
  const on = t >= 1 && t < 1 + T;
  const a = turn * Math.max(0, t - 1);
  cc.setVelocity(on ? V * Math.sin(a) : 0, on ? V * Math.cos(a) : 0);
  const pu = opt('push', ''); if (pu && i === 30) c.applyImpulse('pelvis', JSON.parse(pu));
  world.step();
  cc.update();
  for (const e of cc.events) {
    if (e.type === 'footstep') { steps++; const d = cc.loco?.debug; const s = c.sensors; console.log(`  STEP ${e.foot} t=${t.toFixed(2)} at (${e.x.toFixed(3)},${e.z.toFixed(3)}) tgt (${d?.target[0]!.toFixed(3)},${d?.target[2]!.toFixed(3)}) com (${s.com[0]!.toFixed(3)},${s.com[2]!.toFixed(3)}) vel (${s.comVel[0]!.toFixed(2)},${s.comVel[2]!.toFixed(2)}) xi (${d?.xi[0]!.toFixed(3)},${d?.xi[1]!.toFixed(3)}) tiltDir (${s.tiltDirection[0]!.toFixed(2)},${s.tiltDirection[2]!.toFixed(2)}) tilt ${(s.tilt*57.3).toFixed(1)} predXi (${d?.predXi[0]!.toFixed(3)},${d?.predXi[1]!.toFixed(3)}) h ${d?.h.toFixed(3)} w ${d?.omega.toFixed(2)}`); }
    if (e.type !== 'footstep') console.log(`  t=${t.toFixed(2)} event ${JSON.stringify(e)}`);
  }
  if (process.env.SWDBG && cc.loco && cc.loco.debug.phase === 1) { const d = cc.loco.debug, k = d.swingSide, f = k === 0 ? c.sensors.footL : c.sensors.footR; console.log(`   sw${k} t=${t.toFixed(3)} s=${d.swingS.toFixed(2)} foot=(${f.position[0]!.toFixed(3)},${f.position[1]!.toFixed(3)},${f.position[2]!.toFixed(3)}) fvz=${f.velocity[2]!.toFixed(2)} tgt=(${d.target[0]!.toFixed(3)},${d.target[2]!.toFixed(3)}) comz=${c.sensors.com[2]!.toFixed(3)} c=${f.contact?1:0}`); }
  if (i % Math.round(every / dt) === 0) {
    const s = c.sensors, st = s.states, p = c.rig.pelvis * STATE_STRIDE;
    const d = cc.loco?.debug;
    console.log(`t=${t.toFixed(2)} ${cc.state.mode.padEnd(10)} ${cc.state.gait.padEnd(5)} com=(${s.com[0]!.toFixed(2)},${s.com[2]!.toFixed(2)}) v=${cc.state.speed.toFixed(2)} pelY=${st[p + 1]!.toFixed(3)} tilt=${(s.tilt * 57.3).toFixed(1)} ph=${d ? d.phase : '-'} sw=${d ? d.swingSide : '-'} s=${d ? d.swingS.toFixed(2) : '-'} short=${d ? d.shortfall.toFixed(2) : '-'} steps=${steps} sat=${sat()} cL=${s.footL.contact ? 1 : 0}${s.footR.contact ? 1 : 0} ffc=${d ? d.ffClamp.toFixed(2) : '-'} pelP=${(Math.asin(-s.pelvisForward[1]!)*57.3).toFixed(1)} chP=${(Math.asin(-s.chestForward[1]!)*57.3).toFixed(1)} roll=${(Math.asin(s.pelvisLeft[1]!)*57.3).toFixed(1)} cop=(${s.cop![0]!.toFixed(3)}) fL=${s.footL.position[0]!.toFixed(3)} fR=${s.footR.position[0]!.toFixed(3)} vx=${s.comVel[0]!.toFixed(2)} xix=${d ? d.xi[0]!.toFixed(3) : '-'}`);
  }
}
world.dispose();
