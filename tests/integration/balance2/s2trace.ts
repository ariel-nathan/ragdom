// dev: S2 single-leg stance trace (B2STATE=1 B2EVERY=n for per-frame state)
import './tune.js';
import { runStep } from './stages.js';
const r = await runStep({ foot: 0, dx: 0, dz: 0, T: 0.6, H: 0.08, hold: 1.5, trace: true });
console.log(`slide ${(r.supportSlide * 100).toFixed(2)}cm drop ${(r.pelvisDrop * 100).toFixed(2)}cm tilt ${(r.stanceTiltMax * 57.3).toFixed(1)} peak ${r.peakClearance.toFixed(3)} air ${r.airTime.toFixed(2)} bal ${r.endBalanced} steps ${r.steps}`);
process.exit(0);
