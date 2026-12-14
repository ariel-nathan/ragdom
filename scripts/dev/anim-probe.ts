/** Dev probe: animated locomotion walk + push. Usage: npx tsx scripts/dev/anim-probe.ts [speed] [pushJ] [spine] */
import { createWorld } from '../../src/world/index.js';
import { flatGround } from '../../src/harness/scenarios/kit.js';
import { slopeGround } from '../../src/harness/scenarios/terrain.js';
import { STATE_STRIDE } from '../../src/core/types.js';
import { AnimatedLocomotion } from '../../src/behaviours/library/locomotion/animated/animatedLocomotion.js';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index.js';
import { createHumanoid } from '../../src/rig/index.js';

const speed = Number(process.argv[2] ?? 1.4);
const pushJ = Number(process.argv[3] ?? 0);
const spine = Number(process.argv[4] ?? 2);
const world = await createWorld({ seed: 1 });
if (process.env.SLOPE) slopeGround(world, Number(process.env.SLOPE)); else flatGround(world);
const c = world.spawnCharacter(spine === 4 ? { definition: createHumanoid({ spineSegments: 4 }) } : {});
c.behaviours.start(bodyBalanceB);
for (let k = 0; k < 60; k++) world.step();
const anim = new AnimatedLocomotion(world, c);
anim.enable();
const st = new Float32Array(c.rig.partCount * STATE_STRIDE);
const fl = c.rig.footL, fr = c.rig.footR;
let prev = [0, 0, 0, 0];
const wasPl = [0, 0];
let slipSum = 0, slipN = 0;
let slip = 0, pen = 0, t0x = 0, t0z = 0;
const T = Number(process.env.T ?? 6);
for (let k = 0; k < 60 * T; k++) {
  anim.setCommand(speed, 0);
  if (pushJ > 0 && k === 60 * 4) c.applyImpulse('pelvis', [pushJ, 0, 0]);
  world.step();
  anim.update();
  for (const e of anim.events) console.log(k, JSON.stringify(e));
  world.backend.readStates(c.bodies, st);
  if (k === 60 * 2) { t0x = st[0]!; t0z = st[2]!; }
  for (let j = 0; j < 2; j++) {
    const f = j === 0 ? c.sensors.footL : c.sensors.footR, bo = (j === 0 ? fl : fr) * STATE_STRIDE, cr = f.corners!;
    let lo = 0;
    for (let q = 0; q < 4; q++) { if (cr[3 * q + 1]! < cr[3 * lo + 1]!) lo = q; pen = Math.max(pen, -cr[3 * q + 1]!); if (process.env.P && -cr[3 * q + 1]! > 0.01) console.log("pen", k, j, q, (-cr[3 * q + 1]!).toFixed(3), anim.solver.planted[j], anim.mode); }
    if (f.contact && f.load > 0.5 && k > 60 && anim.mode === 'animated') {
      const s2 = c.sensors.states;
      const rx = cr[3 * lo]! - s2[bo]!, ry = cr[3 * lo + 1]! - s2[bo + 1]!, rz = cr[3 * lo + 2]! - s2[bo + 2]!;
      const wx = s2[bo + 10]!, wy = s2[bo + 11]!, wz = s2[bo + 12]!;
      const v = Math.hypot(s2[bo + 7]! + wy * rz - wz * ry, s2[bo + 9]! + wx * ry - wy * rx);
      slip = Math.max(slip, v); slipSum += v; slipN++;
      if (v > 0.05 && process.env.V) console.log('slip', k, j, v.toFixed(3), 'cornerY', cr[3 * lo + 1]!.toFixed(4), lo, 'pl', anim.solver.planted[j], 'sole', anim.solver.sole[3 * j + 1]!.toFixed(3));
    }
  }
  if (process.env.F && k >= Number(process.env.F) && k <= Number(process.env.F) + 10) {
    const FF = process.env.FL ? fl : fr; const fo = STATE_STRIDE * FF, t = anim.solver.targets, to = 7 * FF;
    console.log('F', k, 'body y', st[fo + 1]!.toFixed(4), 'q', [3, 4, 5, 6].map((i) => st[fo + i]!.toFixed(3)).join(','), '| tgt(prev-issued) y', t[to + 1]!.toFixed(4), 'q', [3, 4, 5, 6].map((i) => t[to + i]!.toFixed(3)).join(','), 'soleTgt', anim.solver.sole[4]!.toFixed(4), 'pelvisY', anim.solver.pelvisPos[1]!.toFixed(3), 'dbg', Array.from(anim.solver.dbg).map((x) => x.toFixed(3)).join(' '), 'pl', anim.solver.planted[1]);
  }
  if (k % 30 === 0) console.log(k, anim.mode, 'pelvis', st[0]!.toFixed(2), st[1]!.toFixed(3), st[2]!.toFixed(2), 'feetY', st[STATE_STRIDE * fl + 1]!.toFixed(3), st[STATE_STRIDE * fr + 1]!.toFixed(3), 'contact', c.sensors.footL.contact, c.sensors.footR.contact);
}
if (pushJ === 0) console.log('speed', (Math.hypot(st[0]! - t0x, st[2]! - t0z) / (T - 2)).toFixed(3), 'slip max (m/s)', slip.toFixed(3), 'mean', (slipSum / slipN).toFixed(4), 'pen', pen.toFixed(4));
const d = c.diagnostics();
console.log('diag sep', d.maxJointSeparation.toFixed(4), 'limit deg', d.maxLimitViolationDeg.toFixed(2), 'ms/step', world.timings.total.toFixed(3));
world.dispose();
