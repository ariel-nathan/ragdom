import './tune.js';
/**
 * First recovery swing after a lateral push (dev tool, measurement only). Per frame from 2 frames before the first swing to 4 after
 * it: mode, stance N/mg, stance hip torque about the pelvis forward axis (abduction +, N·m) and its magnitude vs the drive limit
 * (maxTorque x torqueScale, * = saturated), stance knee flexion (deg), pelvis roll (deg, + = stance side up) and roll rate (deg/s),
 * pelvis height drop since the swing start, stance foot height, swing foot clearance and the swing reference height.
 *   npx tsx tests/integration/balance2/rolltrace.ts --scen push-270-75 --seeds 1,2,3
 */
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const scen = opt('scen', 'push-270-75');
const rot = (q: ArrayLike<number>, o: number, vx: number, vy: number, vz: number): [number, number, number] => {
  const x = q[o + 3]!, y = q[o + 4]!, z = q[o + 5]!, w = q[o + 6]!;
  const tx = 2 * (y * vz - z * vy), ty = 2 * (z * vx - x * vz), tz = 2 * (x * vy - y * vx);
  return [vx + w * tx + y * tz - z * ty, vy + w * ty + z * tx - x * tz, vz + w * tz + x * ty - y * tx];
};
for (const seed of opt('seeds', '1').split(',').map(Number)) {
  let side = -1, after = -1, y0 = NaN, jt: Float32Array | null = null;
  const rows: string[] = [];
  const hist: string[] = [];
  await runOfficial(scen, seed, {
    onStep: (c, ctrl) => {
      if (!ctrl || after === 0) return;
      const d = ctrl.debug, s = c.sensors, q = s.states, rig = c.rig;
      jt ??= new Float32Array(rig.jointCount * 4);
      const ok = c.readJointTorques ? c.readJointTorques(jt) : false;
      const sw = side >= 0 ? side : d.swingSide, st = 1 - sw;
      const hipJ = rig.jointIndex(st === 0 ? 'hip_l' : 'hip_r'), kneeJ = rig.jointIndex(st === 0 ? 'knee_l' : 'knee_r');
      const po = rig.pelvis * 13;
      const fwd = rot(q, po, 0, 0, 1), lat = rot(q, po, 1, 0, 0);
      // roll: pelvis left axis (+x) elevation; + = stance side up
      const sgn = st === 0 ? 1 : -1;
      const roll = Math.asin(Math.max(-1, Math.min(1, lat[1]))) * 57.3 * sgn;
      const rollRate = (q[po + 10]! * fwd[0] + q[po + 11]! * fwd[1] + q[po + 12]! * fwd[2]) * 57.3 * -sgn;
      const tau = ok ? jt[4 * hipJ]! * fwd[0] + jt[4 * hipJ + 1]! * fwd[1] + jt[4 * hipJ + 2]! * fwd[2] : NaN;
      const tmag = ok ? Math.hypot(jt[4 * hipJ]!, jt[4 * hipJ + 1]!, jt[4 * hipJ + 2]!) : NaN;
      const satF = ok && jt[4 * hipJ + 3]! > 0 ? '*' : ' ';
      const limT = rig.jointMaxTorque[hipJ]! * (c.control.torqueScale?.[hipJ] ?? 1);
      const th = rig.jointChild[kneeJ]!, sh = rig.partParent[th]!;
      void sh;
      const thigh = rig.partParent[rig.jointChild[kneeJ]!]! * 13, shin = rig.jointChild[kneeJ]! * 13;
      const a = rot(q, thigh, 0, 1, 0), b = rot(q, shin, 0, 1, 0);
      const knee = Math.acos(Math.max(-1, Math.min(1, a[0] * b[0] + a[1] * b[1] + a[2] * b[2]))) * 57.3;
      const stF = st === 0 ? s.footL : s.footR, swF = st === 0 ? s.footR : s.footL;
      const fy = q[(st === 0 ? rig.footL : rig.footR) * 13 + 1]!;
      const line = `${d.mode} N ${((stF.force ?? 0) / (rig.totalMass * 9.81)).toFixed(2)} hipAbd ${tau.toFixed(0)} |${tmag.toFixed(0)}|/${limT.toFixed(0)}${satF} knee ${knee.toFixed(0)} roll ${roll.toFixed(1)} rate ${rollRate.toFixed(0)} pelY ${q[po + 1]!.toFixed(3)} stFootY ${fy.toFixed(3)} swClr ${(swF.clearance ?? NaN).toFixed(3)}`;
      hist.push(line); if (hist.length > 3) hist.shift();
      if (d.mode === 2 && side < 0) { side = d.swingSide; y0 = q[po + 1]!; rows.push(...hist.slice(0, -1).map((h) => '  pre ' + h)); }
      if (side >= 0) {
        rows.push(`  ${rows.length} ${line} drop ${(y0 - q[po + 1]!).toFixed(3)}`);
        if (d.mode !== 2 && after < 0) after = 5;
        if (after > 0) after--;
      }
    },
  });
  console.log(`${scen} s${seed} swing side ${side}`);
  console.log(rows.join('\n'));
}
