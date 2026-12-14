import './tune.js';
/**
 * Roll budget of a lateral push (dev tool, measurement only). Per frame from the push: whole-body angular momentum about the loaded
 * (outer) foot's outer sole edge, component along the horizontal axis perpendicular to the push (N·m·s, + = falling toward the push),
 * the whole-body moment of inertia about that axis (point masses plus part inertia, kg·m²), the implied whole-body roll rate (deg/s),
 * the gravity moment about the edge (N·m, + = falling), and the COM's lateral distance beyond the edge (m). With the angular momentum
 * the upper-body counter-rotation would have to absorb, this bounds what any internal strategy can buy in the first 0.1 s.
 *   npx tsx tests/integration/balance2/rollbudget.ts --scen push-270-75 --seeds 1 [--frames 12]
 */
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const scen = opt('scen', 'push-270-75');
const NF = Number(opt('frames', '12'));
for (const seed of opt('seeds', '1').split(',').map(Number)) {
  let t0 = -1, k = 0, ux = 0, uz = 0, foot = -1, ex = 0, ez = 0, ey = 0;
  const rows: string[] = [];
  await runOfficial(scen, seed, {
    onStep: (c) => {
      k++;
      const s = c.sensors, q = s.states, rig = c.rig, n = rig.partNames.length;
      let mx = 0, my = 0, mz = 0, M = 0, vx = 0, vz = 0;
      for (let i = 0; i < n; i++) { const m = rig.partMass[i]!; M += m; mx += m * q[13 * i]!; my += m * q[13 * i + 1]!; mz += m * q[13 * i + 2]!; vx += m * q[13 * i + 7]!; vz += m * q[13 * i + 9]!; }
      vx /= M; vz /= M;
      if (t0 < 0) { if (Math.hypot(vx, vz) > 0.3) { t0 = k; const l = Math.hypot(vx, vz); ux = vx / l; uz = vz / l; } else return; }
      if (k - t0 > NF) return;
      if (foot < 0) {
        // loaded foot = the one on the push side (further along u); its outer edge along u at the sole
        const fl = s.footL.position, fr = s.footR.position;
        foot = fl[0]! * ux + fl[2]! * uz > fr[0]! * ux + fr[2]! * uz ? rig.footL : rig.footR;
        const fp = q.subarray(13 * foot, 13 * foot + 3);
        ex = fp[0]! + ux * 0.045; ez = fp[2]! + uz * 0.045; ey = (foot === rig.footL ? s.footL : s.footR).position[1]!;
      }
      // axis a = up x u (horizontal, perpendicular to the push); + rotation about a moves the body along u ... use a = (uz, 0, -ux)
      const ax = uz, az = -ux;
      let L = 0, I = 0;
      for (let i = 0; i < n; i++) {
        const m = rig.partMass[i]!, o = 13 * i;
        const rx = q[o]! - ex, ry = q[o + 1]! - ey, rz = q[o + 2]! - ez;
        const vxx = q[o + 7]!, vy = q[o + 8]!, vzz = q[o + 9]!;
        // (r x m v) . a
        const cx = ry * vzz - rz * vy, cz = rx * vy - ry * vxx;
        L += m * (cx * ax + cz * az);
        const w = q[o + 10]! * ax + q[o + 12]! * az;
        const id = rig.partInertiaDiag ? (rig.partInertiaDiag[3 * i]! + rig.partInertiaDiag[3 * i + 2]!) / 2 : 0;
        L += id * w;
        const ra = rx * ax + rz * az; // component along the axis
        I += m * (rx * rx + ry * ry + rz * rz - ra * ra) + id;
      }
      const sgn = -1; // + = falling along u
      const comBeyond = (mx / M - ex) * ux + (mz / M - ez) * uz;
      rows.push(`  f${k - t0} L ${(sgn * L).toFixed(1)} I ${I.toFixed(1)} w ${(sgn * L / I * 57.3).toFixed(0)} deg/s gravM ${(M * 9.81 * comBeyond).toFixed(0)} comBeyondEdge ${comBeyond.toFixed(3)} comY ${(my / M).toFixed(3)}`);
    },
  });
  console.log(`${scen} s${seed} push dir (${ux.toFixed(2)}, ${uz.toFixed(2)}) loaded foot ${foot === -1 ? '-' : foot}`);
  console.log(rows.join('\n'));
}
