// @ts-nocheck
// Residual motion of a standing toned character and of a limp one (sleep tests). Usage: [RAGDOM_SPINE=4] npx tsx scripts/dev/s4-sleep.ts
import { createWorld } from '../../src/world/index.js';
import { limp } from '../../src/behaviours/index.js';
import { STATE_STRIDE } from '../../src/core/types.js';
const w = await createWorld({ seed: 1 });
w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [50, 1, 50] }, position: [0, -1, 0], friction: 1 });
const c = w.spawnCharacter({ position: [0, 0, 0], heading: 0.4 });
const rig = c.rig, st = c.sensors.states;
const report = (tag, n) => {
  for (let b = 0; b < n / 50; b++) {
    let vmax = 0, wmax = 0, who = '';
    for (let i = 0; i < 50; i++) {
      w.step();
      for (let p = 0; p < rig.partCount; p++) {
        const o = p * STATE_STRIDE;
        const v = Math.hypot(st[o + 7], st[o + 8], st[o + 9]), a = Math.hypot(st[o + 10], st[o + 11], st[o + 12]);
        if (v > vmax) vmax = v;
        if (a > wmax) { wmax = a; who = rig.partNames[p]; }
      }
    }
    const awake = Array.from(c.bodies).filter((x) => w.backend.isActive(x)).length;
    console.log(tag, (b + 1) * 50, 'vmax', vmax.toFixed(4), 'wmax', wmax.toFixed(4), who, 'awake', awake);
  }
};
report('toned', 400);
c.behaviours.start(limp, { rampTime: 0.3 });
report('limp', 600);
w.dispose();
