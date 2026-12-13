import './tune.js';
import { runStep, stepOffset } from './stages.js';
const mode = process.argv[2] ?? 's1';
const trace = process.argv.includes('--trace');
const f = (x: number, k = 3): string => (Number.isFinite(x) ? x.toFixed(k) : 'nan');
if (mode === 's1' || mode === 's3') {
  const dirs = process.argv[3] ? process.argv[3].split(',').map(Number) : [0, 45, 90, 135, 180, 225, 270, 315];
  for (const foot of [0, 1]) for (const d of dirs) {
    // lateral directions toward the stance foot are crossovers: skip in S1 basic set
    const side = foot === 0 ? 1 : -1;
    const [dx, dz] = stepOffset(d, 0.35);
    if (dx * side < -0.05) continue;
    const r = await runStep({ foot, dx, dz, T: 0.38, H: 0.08, pinned: mode === 's1', air: mode === 's1', trace });
    console.log(`${mode} foot ${foot} dir ${d}: rms ${f(r.rmsError * 100, 1)}cm max ${f(r.maxError * 100, 1)}cm land ${f(r.landError * 100, 1)}cm dt ${f(r.timeError * 1000, 0)}ms peak ${f(r.peakClearance * 100, 1)}cm air ${f(r.airTime, 2)}s slide ${f(r.supportSlide * 100, 1)}cm drop ${f(r.pelvisDrop * 100, 1)}cm tilt ${f(r.stanceTiltMax * 57.3, 1)} bal ${r.endBalanced} W ${f(r.stanceWidth, 2)} F ${f(r.stanceFore, 2)} n ${r.steps}`);
  }
} else if (mode === 's2') {
  for (const foot of [0, 1]) {
    const r = await runStep({ foot, dx: 0, dz: 0, T: 0.6, H: 0.08, hold: 1.5, trace });
    console.log(`s2 foot ${foot}: peak ${f(r.peakClearance * 100, 1)}cm air ${f(r.airTime, 2)}s slide ${f(r.supportSlide * 100, 1)}cm drop ${f(r.pelvisDrop * 100, 1)}cm tilt ${f(r.stanceTiltMax * 57.3, 1)} land ${f(r.landError * 100, 1)}cm bal ${r.endBalanced} W ${f(r.stanceWidth, 2)} F ${f(r.stanceFore, 2)} n ${r.steps}`);
  }
}
