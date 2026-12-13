import './tune.js';
/**
 * Stance-load oscillation in the first swing (dev tool): stance N/mg min / max / peak-to-peak, mean spacing of its local maxima (frames),
 * the pelvis vertical acceleration peak-to-peak and the per-frame N series. --param k=v sets behaviour params (e.g. legStiffness=0.8).
 *   npx tsx tests/integration/balance2/ntrace.ts --scen ledge --seeds 2 [--param legStiffness=0.8] [--series]
 */
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const params: Record<string, number> = {};
for (let i = 0; i < args.length; i++) if (args[i] === '--param') { const [k, v] = args[i + 1]!.split('='); params[k!] = Number(v); }
const DT = 1 / 60;
const scen = opt('scen', 'ledge');
for (const seed of opt('seeds', '2').split(',').map(Number)) {
  const N: number[] = [], A: number[] = [], W: number[] = [], M: number[] = [], K: number[] = [], G: number[] = [], T: number[] = [], H: number[] = [], P: number[] = [], Y: number[] = [];
  let side = -1, done = false, y1 = NaN, y2 = NaN;
  await runOfficial(scen, seed, {
    params,
    onStep: (c, ctrl) => {
      if (!ctrl || done) return;
      const d = ctrl.debug, s = c.sensors;
      const y0 = s.states[c.rig.pelvis * 13 + 1]!;
      if (d.mode === 2) {
        if (side < 0) side = d.swingSide;
        if (d.swingSide !== side) { done = true; return; }
        const st = side === 0 ? s.footR : s.footL;
        N.push((st.force ?? 0) / (c.rig.totalMass * 9.81));
        const fp = (side === 0 ? c.rig.footR : c.rig.footL) * 13, sh = c.rig.partParent[side === 0 ? c.rig.footR : c.rig.footL]! * 13;
        G.push(d.marginNow); { const q = s.states, o = fp; const qx = q[o + 3]!, qy = q[o + 4]!, qz = q[o + 5]!, qw = q[o + 6]!; T.push(Math.acos(Math.min(1, Math.abs(1 - 2 * (qx * qx + qz * qz)))) * 57.3); void qy; void qw; }
        { const q = s.states, o = sh; const qx = q[o + 3]!, qz = q[o + 5]!; H.push(Math.acos(Math.min(1, Math.abs(1 - 2 * (qx * qx + qz * qz)))) * 57.3); }
        P.push(st.supportPointCount ?? NaN); Y.push(s.states[fp + 1]!);
        W.push(Math.hypot(s.states[fp + 10]!, s.states[fp + 12]!)); M.push(st.copMargin ?? NaN);
        K.push(Math.hypot(s.states[sh + 10]! - s.states[fp + 10]!, s.states[sh + 12]! - s.states[fp + 12]!));
        if (y2 === y2) A.push((y0 - 2 * y1 + y2) / (DT * DT));
      } else if (side >= 0) done = true;
      y2 = y1; y1 = y0;
    },
  });
  const sk = 3, n = N.slice(sk), a = A.slice(sk);
  const peaks: number[] = [];
  for (let i = 1; i < n.length - 1; i++) if (n[i]! > n[i - 1]! && n[i]! >= n[i + 1]! && n[i]! > 0.6) peaks.push(i);
  const per = peaks.length > 1 ? (peaks[peaks.length - 1]! - peaks[0]!) / (peaks.length - 1) : NaN;
  const mn = Math.min(...n), mx = Math.max(...n), amn = Math.min(...a), amx = Math.max(...a);
  const out = `${scen} s${seed} frames ${N.length} N/mg min ${mn.toFixed(2)} max ${mx.toFixed(2)} p2p ${(mx - mn).toFixed(2)} period ${per.toFixed(1)} fr | pelvis ay p2p ${(amx - amn).toFixed(1)} m/s2`;
  console.log(out + (args.includes('--series') ? '\n  N ' + n.map((x) => x.toFixed(2)).join(' ') + '\n  ay ' + a.map((x) => x.toFixed(1)).join(' ') + '\n  footW ' + W.slice(sk).map((x) => x.toFixed(2)).join(' ') + '\n  copM ' + M.slice(sk).map((x) => x.toFixed(3)).join(' ') + '\n  marginNow ' + G.slice(sk).map((x) => x.toFixed(3)).join(' ') + '\n  foot tilt deg ' + T.slice(sk).map((x) => x.toFixed(1)).join(' ') + '\n  shin tilt deg ' + H.slice(sk).map((x) => x.toFixed(1)).join(' ') + '\n  support pts ' + P.slice(sk).join(' ') + '\n  foot y mm ' + Y.slice(sk).map((x) => (x * 1000).toFixed(0)).join(' ') + '\n  shin-foot w ' + K.slice(sk).map((x) => x.toFixed(2)).join(' ') : ''));
}
