// @ts-nocheck
// Pelvis and head speed every 0.25 s (window peaks, with heights) for one run, then the descent/impact/settle events.
// Usage: DUR=14 P3_FALL='{...}' npx tsx scripts/dev/p3pk.ts <scenario> [seed]
import { runScenario } from '../../src/harness/runner.js';
import { PHASE3_SCENARIOS } from '../../src/harness/scenarios/phase3/index.js';
import { createWorld } from '../../src/world/index.js';
const base = PHASE3_SCENARIOS.find((s) => s.name === process.argv[2]);
const sc = { ...base, duration: Number(process.env.DUR ?? base.duration) };
const [r] = await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [Number(process.argv[3] ?? 1)] });
const rec = r.recording, B = rec.bodies.length, dt = rec.dt, N = rec.poses.length / (B * 7);
const idx = (n) => rec.bodies.findIndex((b) => b.role === 'character' && b.name.endsWith('.' + n));
const P = idx('pelvis'), H = idx('head');
const sp = (k, i) => { const o = (i * B + k) * 7, q = ((i - 1) * B + k) * 7; return Math.hypot(rec.poses[o] - rec.poses[q], rec.poses[o + 1] - rec.poses[q + 1], rec.poses[o + 2] - rec.poses[q + 2]) / dt; };
const W = Math.round(0.25 / dt);
for (let i0 = 1; i0 < N; i0 += W) { let mp = 0, mh = 0; for (let i = i0; i < Math.min(N, i0 + W); i++) { mp = Math.max(mp, sp(P, i)); mh = Math.max(mh, sp(H, i)); }
  if (mp > 0.3 || mh > 0.3) console.log((i0 * dt).toFixed(2), 'pel', mp.toFixed(2), 'head', mh.toFixed(2), 'pelY', rec.poses[(i0 * B + P) * 7 + 1].toFixed(2), 'headY', rec.poses[(i0 * B + H) * 7 + 1].toFixed(2)); }
console.log(rec.events.filter((e) => /descent|impact|settl|lowered/.test(e.type)).map((e) => e.type + (e.data?.stage ? ':' + e.data.stage : '') + '@' + (e.step * dt).toFixed(2)).join(' '));
