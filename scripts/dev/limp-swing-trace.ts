/** Dev: trace of the limp-swing test (arm released over limp, pelvis pinned). npx tsx scripts/dev/limp-swing-trace.ts '{"flexion":60}' */
import { STATE_STRIDE } from '../../src/core/types.js';
import { createWorld } from '../../src/world/index.js';
import { createHoldPose, definePose, limp } from '../../src/behaviours/index.js';
const shoulder = JSON.parse(process.argv[2] ?? '{"flexion":60}');
const w = await createWorld({ seed: 5 });
w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [60, 0.5, 60] }, position: [0, -0.5, 0] });
const c = w.spawnCharacter({ position: [0, 0, 0] });
c.setPinned('pelvis', true);
c.behaviours.start(createHoldPose({ id: 'swing.arm', pose: (rig) => definePose(rig, { shoulder }, { limits: 'clamp' }) }), { tone: 1.5 }, { fadeIn: 0.3 });
for (let k = 0; k < 120; k++) w.step();
c.behaviours.start(limp, {});
const P = c.rig.partCount, st = new Float32Array(STATE_STRIDE * P);
const names = c.rig.partNames;
for (let k = 1; k <= 600; k++) {
  w.step();
  if (k < 200 ? k % 30 : (k > 300 || k % 5)) continue;
  w.backend.readStates(c.bodies, st);
  let vmax = 0, who = '';
  for (let p = 0; p < P; p++) { const o = STATE_STRIDE * p; const v = Math.hypot(st[o + 7]!, st[o + 8]!, st[o + 9]!); if (v > vmax) { vmax = v; who = names[p]!; } }
  const h = STATE_STRIDE * c.rig.handL;
  const top = Array.from({ length: P }, (_, p) => [names[p]!, Math.hypot(st[STATE_STRIDE * p + 7]!, st[STATE_STRIDE * p + 8]!, st[STATE_STRIDE * p + 9]!)] as const).sort((a, b) => b[1] - a[1]).slice(0, 4).map(([n, v]) => n + ' ' + v.toFixed(3)).join(' | ');
  console.log((k / 60).toFixed(2), top, 'hand', Math.hypot(st[h + 7]!, st[h + 8]!, st[h + 9]!).toFixed(3), 'pos', [st[h]!, st[h + 1]!, st[h + 2]!].map((x) => x.toFixed(3)).join(','), 'max', vmax.toFixed(3), who);
}
w.dispose();
