// Dev: the rig dimensions the get-up clips are authored against (author.ts rigDims), both bodies.
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { createHumanoid } from '../../src/rig/variants.js';
import { rigDims } from '../../src/behaviours/library/getup/author.js';
for (const n of [2, 4] as const) console.log(n, rigDims(createRigInfo(createHumanoid({ spineSegments: n }))));
