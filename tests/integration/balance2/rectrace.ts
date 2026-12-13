import './tune.js';
/**
 * Recovery-window trace (dev tool): from the recording, every `--every` frames after `--from` s, the inputs of the judge's
 * "stable" test (posture, stability margin, COM speed, both feet in contact), then the summary.
 *   npx tsx tests/integration/balance2/rectrace.ts --scen rough-push-090 --seed 5 [--from 3] [--every 6]
 */
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const r = await runOfficial(opt('scen', 'rough-push-090'), Number(opt('seed', '1')), { keepRecording: true });
const rec = r.recording!;
const t = { ...(rec.tracks as unknown as Record<string, Float32Array>), ...rec.tracks.extra };
const from = Math.round(Number(opt('from', '3')) / rec.dt), every = Number(opt('every', '6'));
for (let i = from; i < rec.steps; i += every) {
  console.log(`${(i * rec.dt).toFixed(2)} ${rec.posture[i]} m${t.stabilityMargin![i]!.toFixed(3)} v${t.comSpeed![i]!.toFixed(3)} cL${t.footContactL![i]} cR${t.footContactR![i]}`);
}
console.log(r.pass ? 'PASS' : 'FAIL', r.analysis?.summary ?? '');
