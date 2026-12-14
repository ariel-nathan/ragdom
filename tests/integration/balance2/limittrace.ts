import './tune.js';
/**
 * Per-joint peak limit violation over one official scenario (dev tool, measurement only).
 *   npx tsx tests/integration/balance2/limittrace.ts --scen hit-head-270-60 --seed 2
 */
import { runOfficial } from './official.js';
import { limitViolation } from '../../../src/rig/limits.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const peak = new Map<string, [number, number]>();
let k = 0;
const r = await runOfficial(opt('scen', 'hit-head-270-60'), Number(opt('seed', '2')), {
  onStep(c) {
    k++;
    const ci = c as unknown as { limits: Parameters<typeof limitViolation>[0][]; rot: Float32Array; joints: Int32Array; world: { backend: { readJointRotations(j: Int32Array, o: Float32Array): void } } };
    if (!ci.limits) return;
    c.diagnostics?.();
    for (let j = 0; j < c.rig.jointCount; j++) {
      const q = [ci.rot[j * 4]!, ci.rot[j * 4 + 1]!, ci.rot[j * 4 + 2]!, ci.rot[j * 4 + 3]!];
      const lv = (limitViolation(ci.limits[j]!, q as never) * 180) / Math.PI;
      const nm = c.rig.jointNames[j]!;
      if (lv > (peak.get(nm)?.[0] ?? 0)) peak.set(nm, [lv, k / 60]);
    }
  },
});
console.log(r.pass, r.analysis?.summary);
for (const [nm, [v, t]] of [...peak].sort((a, b) => b[1][0] - a[1][0]).slice(0, 6)) console.log(`  ${nm} ${v.toFixed(2)} deg at ${t.toFixed(2)} s`);
