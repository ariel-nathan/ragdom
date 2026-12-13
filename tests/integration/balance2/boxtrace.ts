import './tune.js';
/**
 * box-quiet trace (dev tool): every 0.1 s the COM / pelvis drift from spawn, per-foot load, force, CoP margin,
 * lowest corner clearance and controller mode, then the failing checks.
 *   npx tsx tests/integration/balance2/boxtrace.ts [--seed 1] [--scen box-quiet]
 */
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const seed = Number(opt('seed', '1'));
let k = 0;
let c0x = NaN, c0z = NaN;
const f3 = (x: number): string => (Number.isFinite(x) ? x.toFixed(3) : 'nan');
const r = await runOfficial(opt('scen', 'box-quiet'), seed, {
  onStep: (c, ctrl) => {
    k++;
    const s = c.sensors;
    const com = s.com;
    if (k === 1) { c0x = com[0]!; c0z = com[2]!; }
    if (k % Number(opt("every", "6")) !== 0 || !ctrl || k / 60 > Number(opt("until", "99"))) return;
    const foot = (f: typeof s.footL): string => {
      let m = Infinity;
      const cc = f.cornerClearance;
      if (cc) for (let j = 0; j < 4; j++) m = Math.min(m, cc[j]!);
      return `t${f.touching ? 1 : 0} ld${f3(f.load)} F${(f.force ?? 0).toFixed(0)} cm${f3(f.copMargin ?? NaN)} mc${f3(m)} v${f3(Math.hypot(f.velocity[0]!, f.velocity[2]!))}`;
    };
    if (process.env.BXDET) {
      const cc = s.footR.cornerClearance;
      const st = new Float32Array(c.rig.partCount * 13); (c as unknown as { world?: unknown }); 
      console.log(`  R corners(TL,TR,HR,HL) ${cc ? Array.from(cc).map((x) => (x * 1000).toFixed(0)).join(',') : '-'}mm tilt ${f3(s.footR.tilt)} vR ${f3(s.footR.velocity[0]!)},${f3(s.footR.velocity[1]!)},${f3(s.footR.velocity[2]!)} copDes-L ${f3(ctrl.debug.copDes[0]! - s.footL.position[0]!)},${f3(ctrl.debug.copDes[1]! - s.footL.position[2]!)} xi-L ${f3(ctrl.debug.xi[0]! - s.footL.position[0]!)},${f3(ctrl.debug.xi[1]! - s.footL.position[2]!)} com-L ${f3(com[0]! - s.footL.position[0]!)},${f3(com[2]! - s.footL.position[2]!)} copL-L ${s.footL.cop ? f3(s.footL.cop[0]! - s.footL.position[0]!) + "," + f3(s.footL.cop[2]! - s.footL.position[2]!) : "-"}`);
      void st;
    }
    if (process.env.BXCOP) {
      // relative to the feet midpoint: commanded / estimated / measured (load-weighted sole) CoP, ξ, COM, integral
      const d = ctrl.debug, L = s.footL, R = s.footR;
      const mx = (L.position[0]! + R.position[0]!) / 2, mz = (L.position[2]! + R.position[2]!) / 2;
      const fl = L.force ?? 0, fr = R.force ?? 0;
      let px = NaN, pz = NaN;
      if (fl + fr > 1 && (L.cop || R.cop)) {
        const lx = L.cop && fl > 0 ? L.cop[0]! : 0, lz = L.cop && fl > 0 ? L.cop[2]! : 0, rx = R.cop && fr > 0 ? R.cop[0]! : 0, rz = R.cop && fr > 0 ? R.cop[2]! : 0;
        px = (lx * (L.cop ? fl : 0) + rx * (R.cop ? fr : 0)) / ((L.cop ? fl : 0) + (R.cop ? fr : 0)) - mx;
        pz = (lz * (L.cop ? fl : 0) + rz * (R.cop ? fr : 0)) / ((L.cop ? fl : 0) + (R.cop ? fr : 0)) - mz;
      }
      console.log(`  des ${f3(d.copDes[0]! - mx)},${f3(d.copDes[1]! - mz)} est ${f3(d.copEst[0]! - mx)},${f3(d.copEst[1]! - mz)} meas ${f3(px)},${f3(pz)} xi ${f3(d.xi[0]! - mx)},${f3(d.xi[1]! - mz)} com ${f3(com[0]! - mx)},${f3(com[2]! - mz)} I ${f3(d.copI[0]!)},${f3(d.copI[1]!)} tiltL ${f3(L.tilt)} tiltR ${f3(R.tilt)}`);
    }
    console.log(`${(k / 60).toFixed(2)} m${ctrl.debug.mode} mn${f3(ctrl.debug.marginNow)} mp${f3(ctrl.debug.marginPred)} dCOM ${f3(com[0]! - c0x)},${f3(com[2]! - c0z)} vCOM ${f3(s.comVel[0]!)},${f3(s.comVel[2]!)} L ${s.angularMomentum[0]!.toFixed(1)},${s.angularMomentum[2]!.toFixed(1)}${process.env.BXY ? ` y ${f3(com[1]!)} vy ${f3(s.comVel[1]!)} ay ${(s.comAcc[1]!).toFixed(2)} pc ${f3(ctrl.debug.pelvisCmd[1]!)} ff ${ctrl.debug.ffTorque.toFixed(0)}` : ''} | L ${foot(s.footL)} | R ${foot(s.footR)}`);
  },
});
console.log(r.pass ? 'PASS' : 'FAIL', r.analysis?.summary ?? '', '|', r.checks.filter((x) => !x.pass).map((x) => `${x.name}=${x.value.toFixed(3)}`).join('; '));
