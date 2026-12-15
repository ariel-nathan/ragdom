/**
 * Bit-identity sample (dev tool): final-state / recording hashes of a sample of existing scenarios. Run in two trees and
 * diff the output to prove a change leaves the default path unchanged.
 *   npx tsx scripts/dev/hash-sample.ts > a.txt
 */
import { PHASE5_SCENARIOS, runPhase5 } from '../../src/harness/scenarios/phase5/index.js';
import { PHASE4_SCENARIOS } from '../../src/harness/scenarios/phase4/index.js';
import { runScenario } from '../../src/harness/runner.js';
import { runWalk, WALK_SCENARIOS } from '../../src/harness/scenarios/locomotion/walking.js';
import { createWorld } from '../../src/world/index.js';

function fnv(a: ArrayLike<number>): string {
  let h = 2166136261;
  const b = new Float32Array(1), u = new Uint8Array(b.buffer);
  for (let k = 0; k < a.length; k++) { b[0] = a[k]!; for (let i = 0; i < 4; i++) { h ^= u[i]!; h = Math.imul(h, 16777619) >>> 0; } }
  return h.toString(16);
}
const only = process.argv[2];
if (!only || only === 'p5') for (const s of PHASE5_SCENARIOS) console.log('p5', s.name, (await runPhase5(s, 1)).hash);
if (!only || only === 'p4') {
  const pick = PHASE4_SCENARIOS.filter((s, i) => i % 9 === 0);
  for (const s of pick) {
    const [r] = await runScenario(s, (seed) => createWorld({ seed }), { seeds: [1], keepPoses: true });
    console.log('p4', s.name, fnv(r!.recording.poses));
  }
}
if (!only || only === 'walk') for (const n of ['walk-track-1.4', 'walk-push-1-left-60', 'walk-turn-90-1.0']) {
  const s = WALK_SCENARIOS.find((x) => x.name === n);
  if (s) console.log('walk', n, (await runWalk(s, 1)).hash);
}
process.exit(0);
