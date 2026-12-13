// dev: per-step analysis + controller notCapturable/mode timeline for one official run
import './tune.js';
import { runOfficial } from './official.js';
const a = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = a.indexOf(`--${k}`); return i >= 0 && a[i + 1] ? a[i + 1]! : d; };
let k = 0, lastMode = -1, lastNc = -1;
const r = await runOfficial(opt('scen', 'push-000-100'), Number(opt('seed', '1')), {
  onStep: (c, ctrl) => {
    k++;
    if (!ctrl) return;
    const d = ctrl.debug;
    if (d.mode !== lastMode || d.notCapturable !== lastNc) {
      console.log(`${(k / 60).toFixed(3)} mode ${d.mode} nc ${d.notCapturable} capSteps ${d.capSteps} res ${d.capResidual.toFixed(2)} swing ${d.swingSide} tL${c.sensors.footL.touching ? 1 : 0} tR${c.sensors.footR.touching ? 1 : 0}`);
      lastMode = d.mode; lastNc = d.notCapturable;
    }
  },
});
console.log(JSON.stringify(r.analysis?.steps, (key, v) => (typeof v === 'number' ? Math.round(v * 1000) / 1000 : v)));
console.log(r.pass ? 'PASS' : 'FAIL', r.analysis?.summary ?? '', '|', r.checks.filter((x) => !x.pass).map((x) => `${x.name}=${x.value.toFixed(3)}`).join('; '));
process.exit(0);
