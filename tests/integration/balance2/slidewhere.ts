import './tune.js';
/**
 * Where do loaded feet slide? (dev tool) For official scenarios, every frame a foot that is touching with load
 * share >= 0.3 moves faster than 0.1 m/s is classified by controller state: the other foot's swing phase
 * (lift-off 0-0.3 / mid / late), the first 0.15 s after this foot's own touchdown, the push frame (+0.1 s),
 * double support otherwise. Also prints the judge's slide / event checks per run.
 *   npx tsx tests/integration/balance2/slidewhere.ts [--scen push-*-60] [--seeds 1,2,3]
 */
import { ALL_SCENARIOS } from '../../../src/harness/index.js';
import { MODE_SWING } from '../../../src/behaviours/library/balance2/index.js';
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const pats = opt('scen', 'push-*-60').split(',').map((p) => new RegExp(`^${p.replace(/\*/g, '.*')}$`));
const seeds = opt('seeds', '1,2,3').split(',').map(Number);
const verbose = args.includes('--v');
const tot: Record<string, number> = {};
let lde = 0, runs = 0, slideFail = 0, ph = 0, un = 0, lsw = 0, pass = 0, rec = 0;
for (const sc of ALL_SCENARIOS.filter((s) => pats.some((p) => p.test(s.name)))) {
  for (const seed of seeds) {
    let k = 0;
    const lastDown = [-9, -9], wasTouch = [1, 1];
    const cls: Record<string, number> = {};
    const r = await runOfficial(sc.name, seed, {
      onStep: (c, ctrl) => {
        k++; const t = k / 60; if (!ctrl) return;
        const s = c.sensors, d = ctrl.debug;
        for (let f = 0; f < 2; f++) {
          const ft = f === 0 ? s.footL : s.footR;
          const tch = ft.touching ? 1 : 0;
          if (tch && !wasTouch[f]) lastDown[f] = t;
          wasTouch[f] = tch;
          const v = Math.hypot(ft.velocity[0]!, ft.velocity[2]!);
          if (!tch || ft.load < 0.3 || v < 0.1 || s.uprightness < 0.8) continue;
          let c0: string;
          if (t >= 1 && t < 1.1) c0 = 'push frame';
          else if (d.mode === MODE_SWING && d.swingSide === 1 - f) c0 = d.swingPhase < 0.3 ? 'other swing 0-30%' : d.swingPhase < 0.7 ? 'other swing 30-70%' : 'other swing 70%+';
          else if (d.mode === MODE_SWING && d.swingSide === f) c0 = 'own swing (lift-off drag)';
          else if (t - lastDown[f]! < 0.15) c0 = 'after own touchdown <0.15 s';
          else c0 = 'double support';
          cls[c0] = (cls[c0] ?? 0) + 1; tot[c0] = (tot[c0] ?? 0) + 1;
        }
      },
    });
    runs++;
    const fail = r.checks.filter((x) => !x.pass && /slide|without|swing duration|landing error/.test(x.name)).map((x) => `${x.name.split(' ').slice(0, 4).join(' ')}=${x.value.toFixed(3)}`);
    if (fail.some((x) => x.startsWith('loaded'))) slideFail++;
    if (fail.some((x) => x.startsWith('step events'))) ph++;
    if (fail.some((x) => x.startsWith('foot lift-offs'))) un++;
    if (fail.some((x) => x.startsWith('longest swing'))) lsw++;
    if (fail.some((x) => x.startsWith('landing error'))) lde++;
    if (r.pass) pass++;
    if (r.analysis?.recovered) rec++;
    if (verbose) console.log(`${sc.name}/${seed} ${r.pass ? 'PASS' : 'fail'} ${JSON.stringify(cls)} ${fail.join('; ')}`);
  }
}
console.log(`runs ${runs} pass ${pass} recovered ${rec}; fails: loaded-slide ${slideFail}, phantom ${ph}, unreported ${un}, longest swing ${lsw}, landing error ${lde}; sliding loaded-foot frames by state:`, JSON.stringify(Object.entries(tot).sort((a, b) => b[1] - a[1])));
