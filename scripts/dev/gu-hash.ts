// Dev: max difference of every built-in clip's baked frames against a saved JSON (npx tsx scripts/dev/gu-hash.ts save|cmp file)
import { readFileSync, writeFileSync } from 'node:fs';
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { defaultHumanoid } from '../../src/rig/variants.js';
import { buildClip } from '../../src/behaviours/library/getup/author.js';
import { BUILTIN_CLIPS } from '../../src/behaviours/library/getup/clips.js';
const rig = createRigInfo(defaultHumanoid());
const out: Record<string, number[]> = {};
for (const s of BUILTIN_CLIPS) { const f = buildClip(rig, s).clip.frames; out[s.name] = [...f.pose, ...f.rootPosition]; }
if (process.argv[2] === 'save') writeFileSync(process.argv[3]!, JSON.stringify(out));
else {
  const old = JSON.parse(readFileSync(process.argv[3]!, 'utf8')) as Record<string, number[]>;
  for (const k of Object.keys(old)) { const a = old[k]!, b = out[k]; if (!b || b.length !== a.length) { console.log(k, 'length differs'); continue; } let m = 0; for (let i = 0; i < a.length; i++) m = Math.max(m, Math.abs(a[i]! - b[i]!)); console.log(k, m); }
}
