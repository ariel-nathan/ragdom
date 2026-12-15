import './tune.js';
/**
 * Foot embedding over one official scenario (dev tool, measurement only): per 0.25 s window the deepest sole corner below the
 * local ground (mm) per foot and the largest sole tilt (rad). Compare solver settings with RAGDOM_BACKEND.
 *   npx tsx tests/integration/balance2/sinktrace.ts --scen push-090-75 --seed 4
 */
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
let k = 0;
const win = [0, 0, 0, 0];
const all = [0, 0];
const r = await runOfficial(opt('scen', 'push-090-75'), Number(opt('seed', '1')), {
  onStep(c) {
    k++;
    const fs = [c.sensors.footL, c.sensors.footR];
    for (let i = 0; i < 2; i++) {
      const f = fs[i]!, cc = f.cornerClearance;
      if (cc && f.contact) for (let j = 0; j < 4; j++) { win[i] = Math.max(win[i]!, -cc[j]!); all[i] = Math.max(all[i]!, -cc[j]!); }
      if (f.contact) win[2 + i] = Math.max(win[2 + i]!, f.tilt);
    }
    if (k % 15 === 0) {
      console.log(`${(k / 60).toFixed(2)} sink L ${(1000 * win[0]!).toFixed(1)} R ${(1000 * win[1]!).toFixed(1)} mm  tilt L ${win[2]!.toFixed(3)} R ${win[3]!.toFixed(3)}`);
      win.fill(0);
    }
  },
});
console.log(r.pass, r.analysis?.summary, `max sink L ${(1000 * all[0]!).toFixed(1)} R ${(1000 * all[1]!).toFixed(1)} mm`);
