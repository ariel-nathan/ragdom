/**
 * Dev probe: two characters walking into each other, an animated walker into a crate (docs/EXTERNAL-POSE-NOTES.md,
 * "Contacts between characters").
 *   npx tsx scripts/dev/shadow-contacts.ts [policy ...]      (policies: wall pair ignore; default all three)
 * Per run: the take-over events, the closing speed of each first touch between the two, the largest pelvis speed of a
 * body while physical (what "goes flying" means), the final modes / COM heights (cases: tests/integration/world/contactsRun.ts).
 */
import type { ShadowContactPolicy } from '../../src/behaviours/library/locomotion/animated/index.js';
import { CASES, runCase } from '../../tests/integration/world/contactsRun.js';

const pols = (process.argv.slice(2).length ? process.argv.slice(2) : ['wall', 'pair', 'ignore']) as ShadowContactPolicy[];
for (const k of CASES) for (const p of pols) {
  if (k.b === 'crate' && p !== pols[0]) continue; // the policy is about shadows; a crate is a dynamic body
  console.log((await runCase(k, p)).text);
}
