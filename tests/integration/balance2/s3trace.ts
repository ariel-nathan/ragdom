import './tune.js';
/**
 * Dev: trace one S3 voluntary step (or S1 / S2 case) of the stage runner.
 *   B2STATE=1 npx tsx tests/integration/balance2/s3trace.ts <foot 0|1> <dx> <dz> [T=0.38] [H=0.08]
 */
import { runStep } from './stages.js';
const [foot, dx, dz, T, H] = process.argv.slice(2).map(Number);
const r = await runStep({ foot: foot!, dx: dx!, dz: dz!, T: T || 0.38, H: H || 0.08, trace: true });
console.log(JSON.stringify(r));
