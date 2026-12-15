// @ts-nocheck
// Per physical spine joint: measured relative rotation vector (deg, parent frame: x flexion axis, z lateral, y twist) and the
// commanded per-joint target from the final control frame (after the split). Usage: [RAGDOM_SPINE=4] npx tsx scripts/dev/s4-joints.ts <scenario> [seed] [t0] [t1] [every]
import { runScenario } from '../../src/harness/runner.js';
import { PHASE3_SCENARIOS } from '../../src/harness/scenarios/phase3/index.js';
import { PHASE2_SCENARIOS } from '../../src/harness/scenarios/phase2/index.js';
import { createWorld } from '../../src/world/index.js';
const base = [...PHASE3_SCENARIOS, ...PHASE2_SCENARIOS].find((s) => s.name === process.argv[2]);
const seed = Number(process.argv[3] ?? 1), t0 = Number(process.argv[4] ?? 1), t1 = Number(process.argv[5] ?? 2), every = Number(process.argv[6] ?? 4);
let step = 0;
const rv = (x, y, z, w) => { if (w < 0) { x = -x; y = -y; z = -z; w = -w; } const s = Math.hypot(x, y, z), a = 2 * Math.atan2(s, w), k = s > 1e-9 ? a / s * 57.3 : 0; return [x * k, y * k, z * k]; };
const sc = { ...base, onAfterStep(ctx) {
  base.onAfterStep?.(ctx); step++;
  const c = ctx.character, t = step / 60, r = c.rig, st = c.sensors.states;
  if (t < t0 || t > t1 || step % every) return;
  const out = [t.toFixed(3)];
  for (const n of ['lumbar', 'lumbar_upper', 'thoracic', 'thoracic_upper', 'neck', 'head']) {
    const j = r.jointIndex(n); if (j < 0) continue;
    const ch = r.jointChild[j], pa = r.partParent[ch], a = pa * 13 + 3, b = ch * 13 + 3;
    // q = qp^-1 qc
    const px = -st[a], py = -st[a + 1], pz = -st[a + 2], pw = st[a + 3], cx = st[b], cy = st[b + 1], cz = st[b + 2], cw = st[b + 3];
    const m = rv(pw * cx + px * cw + py * cz - pz * cy, pw * cy - px * cz + py * cw + pz * cx, pw * cz + px * cy - py * cx + pz * cw, pw * cw - px * cx - py * cy - pz * cz);
    const P = c.control.pose, o = 4 * j, T = rv(P[o], P[o + 1], P[o + 2], P[o + 3]);
    out.push(`${n.replace('_upper', 'U')} ${m[0].toFixed(0)}/${m[2].toFixed(0)}/${m[1].toFixed(0)} (${T[0].toFixed(0)}/${T[2].toFixed(0)}) k${(c.control.tone[j] * c.control.toneScale[j]).toFixed(2)}`);
  }
  console.log(out.join('  '));
} };
await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [seed] });
