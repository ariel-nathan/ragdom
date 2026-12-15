/** Dev: bake stats of every built-in get-up clip on both bodies (hand / foot slip mm, raise, clamp). npx tsx scripts/dev/gu-slip.ts */
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { createHumanoid } from '../../src/rig/variants.js';
import { buildClip } from '../../src/behaviours/library/getup/author.js';
import { BUILTIN_CLIPS } from '../../src/behaviours/library/getup/clips.js';
for (const sp of [2, 4] as const) {
  const rig = createRigInfo(createHumanoid({ spineSegments: sp }));
  const row: string[] = [];
  for (const spec of BUILTIN_CLIPS) {
    const { stats } = buildClip(rig, spec);
    row.push(`${spec.name} ${(1000 * stats.maxSlipHand).toFixed(2)}/${(1000 * stats.maxSlipFoot).toFixed(0)}/${stats.maxRaise.toFixed(3)}/${stats.maxClamp.toFixed(1)}`);
  }
  console.log(sp === 2 ? '19:' : '21:', row.join('  '));
}
