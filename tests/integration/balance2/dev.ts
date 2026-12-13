import './tune.js';
/**
 * Dev CLI: run official scenarios with bodyBalanceB and print the judge's verdicts.
 *   npx tsx tests/integration/balance2/dev.ts <name-regex> [seeds=1] [--trace] [--params k=v,k=v]
 */
import { officialNames, runOfficial } from './official.js';

const args = process.argv.slice(2);
const re = new RegExp(args[0] ?? 'stand-quiet');
const seeds = (args[1] && !args[1].startsWith('--') ? args[1] : '1').split(',').map(Number);
const trace = args.includes('--trace');
const pi = args.indexOf('--params');
const params: Record<string, number | boolean> = {};
if (pi >= 0) for (const kv of args[pi + 1]!.split(',')) { const [k, val] = kv.split('='); params[k!] = val === 'true' ? true : val === 'false' ? false : Number(val); }
const arms = args.includes('--arms');
const detail = args.includes('--detail');

const names = officialNames().filter((n) => re.test(n));
let pass = 0, total = 0;
for (const name of names) {
  for (const seed of seeds) {
    let k = 0;
    const r = await runOfficial(name, seed, {
      params, arms, keepRecording: detail,
      onStep: trace ? (c, ctrl) => {
        k++;
        if (k % 2 !== 0 || !ctrl || ctrl.debug.mode === 3 || k < 55) return;
        const s = c.sensors, d = ctrl.debug;
        const f = (x: number): string => x.toFixed(3);
        console.log(`${f(k / 60)} m${d.mode} sw${d.swingSide} ph${f(d.swingPhase)} com ${f(s.com[0]!)},${f(s.com[2]!)} xi ${f(d.xi[0]!)},${f(d.xi[1]!)} ref ${f(d.xiRef[0]!)},${f(d.xiRef[1]!)} cop ${f(d.copDes[0]!)},${f(d.copDes[1]!)} L ${f(s.footL.position[0]!)},${f(s.footL.position[1]!)},${f(s.footL.position[2]!)} ${s.footL.contact ? 'C' : '-'}${f(s.footL.load)} R ${f(s.footR.position[0]!)},${f(s.footR.position[1]!)},${f(s.footR.position[2]!)} ${s.footR.contact ? 'C' : '-'}${f(s.footR.load)} tgt ${f(d.swingTarget[0]!)},${f(d.swingTarget[2]!)} est ${f(d.copEst[0]!)},${f(d.copEst[1]!)} I ${f(d.copI[0]!)},${f(d.copI[1]!)} tilt ${(s.tilt * 57.3).toFixed(1)} ff ${d.ffTorque.toFixed(0)} cl ${d.ffClamp.toFixed(2)}`);
      } : undefined,
    });
    total++;
    if (r.pass) pass++;
    const a = r.analysis;
    const fails = r.checks.filter((c) => !c.pass).map((c) => `${c.name}=${Number.isFinite(c.value) ? +c.value.toFixed(3) : c.value}`);
    if (detail && a && r.recording) {
      const rec = r.recording;
      for (const st of a.steps) console.log(`  contact ${st.foot} lift ${(st.liftStep * rec.dt).toFixed(2)} down ${(st.downStep * rec.dt).toFixed(2)} ${st.kind} swing ${st.swing.toFixed(2)} len ${st.length.toFixed(2)} air ${st.airTime.toFixed(2)} clear ${st.peakClearance.toFixed(3)}`);
      for (const e of rec.events) if (/balance/i.test(e.source)) console.log(`  event ${(e.step * rec.dt).toFixed(2)} ${e.type} ${JSON.stringify(e.data ?? {})}`);
      console.log(`  landing errors ${a.landingErrors.map((x) => x.toFixed(2)).join(' ')} slideP95 ${a.motion.supportSlideP95.toFixed(3)} stance W ${a.stance.width.toFixed(2)} F ${a.stance.foreAft.toFixed(2)}`);
    }
    console.log(`${r.pass ? 'PASS' : 'FAIL'} ${name} s${seed} ${a ? a.summary : ''} | netF ${r.assist.netForcePeak.toFixed(1)} netT ${r.assist.netTorquePeak.toFixed(1)} sat ${(r.legSaturation * 100).toFixed(1)}%${fails.length ? ' | ' + fails.join('; ') : ''}`);
  }
}
console.log(`${pass}/${total} passed`);
