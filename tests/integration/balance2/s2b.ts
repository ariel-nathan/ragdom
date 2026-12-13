import './tune.js';
/**
 * S2b, single support under momentum (dev tool): lift the left foot (requested step with a long hold), and once
 * it is 5 cm up push the pelvis with J N·s in one of 8 directions; over the next T s measure the pelvis drop, the
 * COM speed, the stance knee / hip / ankle drive torques and saturation, the stance CoP margin and the trunk tilt.
 *   npx tsx tests/integration/balance2/s2b.ts [--J 20,40,60] [--T 0.3,0.45,0.6] [--dirs 0,45,...] [--seed 1]
 */
import { FIXED_DT, STATE_STRIDE } from '../../../src/core/types.js';
import { setupStanding } from './stages.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const Js = opt('J', '20,40,60').split(',').map(Number);
const Ts = opt('T', '0.3,0.45,0.6').split(',').map(Number);
const dirs = opt('dirs', '0,45,90,135,180,225,270,315').split(',').map(Number);
const seed = Number(opt('seed', '1'));
const f2 = (x: number, d = 3): string => (Number.isFinite(x) ? x.toFixed(d) : 'nan');

console.log('J dir T | v0 drop(cm) | sat knee hip ankle | peak |tq| knee hip ankle | CoP margin min | tilt max(deg) | swing foot down at (s)');
const tot: Record<string, { n: number; drop: number; ok: number }> = {};
for (const J of Js) for (const T of Ts) for (const dir of dirs) {
  const { world, ch, ctrl } = await setupStanding(seed);
  const s = ch.sensors, rig = ch.rig;
  for (let i = 0; i < 60; i++) world.step();
  const st = new Float32Array(rig.partCount * STATE_STRIDE);
  world.backend.readStates(ch.bodies, st);
  const pelvisY0 = st[rig.pelvis * STATE_STRIDE + 1]!;
  ctrl.requestStep({ foot: 0, x: s.footL.position[0]!, z: s.footL.position[2]!, duration: 0.6, height: 0.08, hold: 3, noShift: false });
  // wait for the lift
  let k = 0;
  while (k++ < 120 && !(s.footL.clearance > 0.05)) world.step();
  // heading: +z forward; dir 0 = forward, 90 = to the left (toward the lifted foot), clockwise seen from above
  const a = (dir * Math.PI) / 180;
  const fx = s.footL.position[0]! - s.footR.position[0]!, fz = s.footL.position[2]! - s.footR.position[2]!;
  const fl = Math.hypot(fx, fz) || 1;
  const lx = fx / fl, lz = fz / fl; // left
  const hx = -lz, hz = lx; // forward = left rotated
  const ux = Math.cos(a) * hx + Math.sin(a) * lx, uz = Math.cos(a) * hz + Math.sin(a) * lz;
  ch.applyImpulse('pelvis', [ux * J, 0, uz * J]);
  world.step();
  const v0 = Math.hypot(s.comVel[0]!, s.comVel[2]!);
  const jt = new Float32Array(rig.jointCount * 4);
  const jn = ['knee_r', 'hip_r', 'ankle_r'].map((n) => rig.jointIndex(n));
  const sat = [0, 0, 0], pk = [0, 0, 0];
  let drop = 0, copMin = Infinity, tilt = 0, down = -1, n = 0;
  for (let i = 0; i < Math.round(T / FIXED_DT); i++) {
    world.step();
    n++;
    world.backend.readStates(ch.bodies, st);
    drop = Math.max(drop, pelvisY0 - st[rig.pelvis * STATE_STRIDE + 1]!);
    if (ch.readJointTorques) {
      ch.readJointTorques(jt);
      jn.forEach((j, q) => { if (jt[4 * j + 3]! > 0.5) sat[q]!++; pk[q] = Math.max(pk[q]!, Math.hypot(jt[4 * j]!, jt[4 * j + 1]!, jt[4 * j + 2]!)); });
    }
    if (s.footR.copMargin !== undefined && Number.isFinite(s.footR.copMargin)) copMin = Math.min(copMin, s.footR.copMargin);
    tilt = Math.max(tilt, s.tilt);
    if (down < 0 && s.footL.touching) down = (i + 1) * FIXED_DT;
  }
  const key = `J${J} T${T}`;
  const t0 = tot[key] ?? { n: 0, drop: 0, ok: 0 };
  t0.n++; t0.drop = Math.max(t0.drop, drop); if (drop <= 0.04) t0.ok++;
  tot[key] = t0;
  console.log(`${J} ${String(dir).padStart(3)} ${T} | ${f2(v0, 2)} ${f2(drop * 100, 1)} | ${sat.map((x) => f2(x / n, 2)).join(' ')} | ${pk.map((x) => x.toFixed(0)).join(' ')} | ${f2(copMin)} | ${f2(tilt * 57.3, 1)} | ${down >= 0 ? down.toFixed(2) : '-'}`);
  world.dispose?.();
}
for (const [k, t] of Object.entries(tot)) console.log(`${k}: drop <= 4 cm in ${t.ok}/${t.n}, worst ${f2(t.drop * 100, 1)} cm`);
