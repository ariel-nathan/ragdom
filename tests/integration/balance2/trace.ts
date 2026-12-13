import './tune.js';
/**
 * Per-frame foot trace of an official scenario with bodyBalanceB (dev tool).
 *   npx tsx tests/integration/balance2/trace.ts <scenario> [seed=1] [t0=0.9] [t1=4] [--jt]
 * Columns per foot: position (x, y, z), horizontal speed, flags (C supporting contact, T raw touch),
 * load share, clearance, slip speed, tilt; controller mode / swing side / phase, swing target and reference.
 * --jt adds the leg joint drive torques (and '*' when saturated) from readJointTorques.
 */
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const name = args[0] ?? 'push-000-30';
const seed = Number(args[1] ?? 1);
const t0 = Number(args[2] ?? 0.9), t1 = Number(args[3] ?? 4);
const withJt = args.includes('--jt');
const f = (x: number, k = 3): string => (Number.isFinite(x) ? x.toFixed(k) : 'nan');
let k = 0;
const jt = new Float32Array(18 * 4);
const pv = [0, 0, 0];
const withGrf = args.includes('--grf');
const r = await runOfficial(name, seed, {
  keepRecording: true,
  onStep: (c, ctrl) => {
    k++;
    const t = k / 60;
    const s0 = c.sensors;
    // total ground reaction (any external push aside) from the COM acceleration: tangential / normal
    const ax = (s0.comVel[0]! - pv[0]!) * 60, ay = (s0.comVel[1]! - pv[1]!) * 60, az = (s0.comVel[2]! - pv[2]!) * 60;
    pv[0] = s0.comVel[0]!; pv[1] = s0.comVel[1]!; pv[2] = s0.comVel[2]!;
    const grf = Math.hypot(ax, az) / Math.max(0.1, 9.81 + ay);
    if (t < t0 || t > t1 || !ctrl) return;
    const s = c.sensors, d = ctrl.debug;
    if (withGrf) {
      const fl = s.footL, fr = s.footR;
      console.log(`${f(t, 3)} m${d.mode} sw${d.swingSide} T/N ${f(grf, 2)} Ny/mg ${f(1 + ay / 9.81, 2)} | L v${f(Math.hypot(fl.velocity[0]!, fl.velocity[2]!), 2)} ${fl.touching ? 'T' : '-'} ld${f(fl.load, 2)} | R v${f(Math.hypot(fr.velocity[0]!, fr.velocity[2]!), 2)} ${fr.touching ? 'T' : '-'} ld${f(fr.load, 2)} | tilt ${f(s.tilt, 2)} comY ${f(s.com[1]!, 2)}`);
      return;
    }
    let line = `${f(t, 3)} m${d.mode} sw${d.swingSide} ph${f(d.swingPhase, 2)}`;
    for (const [nm, ft] of [['L', s.footL], ['R', s.footR]] as const) {
      const hv = Math.hypot(ft.velocity[0]!, ft.velocity[2]!);
      line += ` | ${nm} ${f(ft.position[0]!)},${f(ft.position[1]!)},${f(ft.position[2]!)} v${f(hv, 2)} ${ft.contact ? 'C' : '-'}${ft.touching ? 'T' : '-'} ld${f(ft.load, 2)} cl${f(ft.clearance, 3)} sl${f(ft.slipSpeed, 2)} tl${f(ft.tilt, 2)}`;
    }
    line += ` | hd ${f(s.heading, 3)} yaw ${f(s.footL.yaw ?? NaN, 3)},${f(s.footR.yaw ?? NaN, 3)} cv ${f(s.comVel[0]!, 2)},${f(s.comVel[2]!, 2)} wy ${f(s.trunkAngVel[1]!, 2)} Ly ${f(s.angularMomentum[1]!, 2)}`;
    line += ` | tgt ${f(d.swingTarget[0]!)},${f(d.swingTarget[2]!)} ref ${f(d.swingRef[0]!)},${f(d.swingRef[1]!)},${f(d.swingRef[2]!)} cop ${f(d.copDes[0]!)},${f(d.copDes[1]!)} xi ${f(d.xi[0]!)},${f(d.xi[1]!)}`;
    if (withJt && c.readJointTorques && c.readJointTorques(jt)) {
      for (const jn of ['hip_l', 'knee_l', 'ankle_l', 'hip_r', 'knee_r', 'ankle_r']) {
        const j = c.rig.jointIndex(jn);
        line += ` ${jn} ${f(jt[4 * j]!, 0)},${f(jt[4 * j + 1]!, 0)},${f(jt[4 * j + 2]!, 0)}${jt[4 * j + 3]! > 0.5 ? '*' : ''}`;
      }
    }
    console.log(line);
  },
});
const a = r.analysis;
if (a && r.recording) {
  const rec = r.recording;
  for (const st of a.steps) console.log(`  contact ${st.foot} lift ${(st.liftStep * rec.dt).toFixed(2)} down ${(st.downStep * rec.dt).toFixed(2)} ${st.kind} swing ${st.swing.toFixed(2)} len ${st.length.toFixed(2)} air ${st.airTime.toFixed(2)} clear ${st.peakClearance.toFixed(3)}`);
  for (const e of rec.events) if (/balance/i.test(e.source)) console.log(`  event ${(e.step * rec.dt).toFixed(3)} ${e.type} ${JSON.stringify(e.data ?? {})}`);
  console.log(`  landing ${a.landingErrors.map((x) => x.toFixed(3)).join(' ')} slideP95 ${f(a.motion.supportSlideP95)} dragP95 ${f(a.motion.dragP95)} | ${a.summary}`);
}
for (const c of r.checks) if (!c.pass) console.log(`  FAIL ${c.name} = ${c.value}`);
