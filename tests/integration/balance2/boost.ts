/**
 * How often the world's quality policy boosts the physics substeps with balance A vs B (dev tool).
 *   npx tsx tests/integration/balance2/boost.ts [--scen push-*-45,push-*-60] [--seeds 1,2,3]
 * Counts boosted frames per run (and the boost level: 4 = fast part / impact, 8 = big impulse, 16 = severe),
 * the extra substeps, the physics time per step, and at each boosted frame the fastest character part.
 */
import { ALL_SCENARIOS, runScenario, type Scenario } from '../../../src/harness/index.js';
import { STATE_STRIDE } from '../../../src/core/types.js';
import { createWorld } from '../../../src/world/index.js';
import type { Character, World } from '../../../src/world/types.js';
import type { BalanceBController } from '../../../src/behaviours/library/balance2/index.js';
import { substituted } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const pats = opt('scen', 'push-*-45,push-*-60').split(',').map((p) => new RegExp(`^${p.replace(/\*/g, '.*')}$`));
const seeds = opt('seeds', '1,2,3').split(',').map(Number);
const scen = ALL_SCENARIOS.filter((s) => pats.some((p) => p.test(s.name)));

interface Tally { runs: number; frames: number; boosted: number; levels: Record<number, number>; extra: number; physMs: number; totalMs: number; parts: Record<string, number> }
const tally = (): Tally => ({ runs: 0, frames: 0, boosted: 0, levels: {}, extra: 0, physMs: 0, totalMs: 0, parts: {} });

async function runOne(base: Scenario, seed: number, impl: 'A' | 'B', t: Tally): Promise<void> {
  const holder: { ctrl: BalanceBController | null; ch: Character | null } = { ctrl: null, ch: null };
  const sc = impl === 'B' ? substituted(base, {}, holder) : base;
  let world: World | null = null;
  let pending = 0;
  const st = new Float32Array(64 * STATE_STRIDE);
  const wrapped: Scenario = {
    ...sc,
    onStep(ctx) {
      sc.onStep?.(ctx);
      const w = ctx.world;
      t.frames++;
      t.physMs += w.timings.physics; t.totalMs += w.timings.total;
      if (pending > 0) {
        t.boosted++; t.levels[pending] = (t.levels[pending] ?? 0) + 1; t.extra += pending - 2;
        const ch = ctx.character;
        w.backend.readStates(ch.bodies, st);
        let best = -1, bv = 0;
        for (let k = 0; k < ch.rig.partCount; k++) {
          const o = k * STATE_STRIDE, v = Math.hypot(st[o + 7]!, st[o + 8]!, st[o + 9]!);
          if (v > bv) { bv = v; best = k; }
        }
        const nm = `${ch.rig.def.parts[best]!.name}${bv > 6 ? '>6' : bv > 3.5 ? '>3.5' : '<3.5'}`;
        t.parts[nm] = (t.parts[nm] ?? 0) + 1;
        pending = 0;
      }
    },
  };
  await runScenario(wrapped, async (s) => {
    world = await createWorld({ seed: s });
    const be = world.backend as { boostSubsteps: (s: number, f: number) => void };
    const orig = be.boostSubsteps.bind(be);
    be.boostSubsteps = (s: number, f: number) => { pending = s; orig(s, f); };
    return world;
  }, { seeds: [seed] });
  t.runs++;
}

for (const impl of ['A', 'B'] as const) {
  const byFam: Record<string, Tally> = {};
  for (const s of scen) {
    const fam = s.name.replace(/-\d{3}-/, '-*-');
    byFam[fam] ??= tally();
    for (const seed of seeds) await runOne(s, seed, impl, byFam[fam]!);
  }
  for (const [fam, t] of Object.entries(byFam)) {
    const parts = Object.entries(t.parts).sort((a, b) => b[1] - a[1]).slice(0, 6).map(([k, n]) => `${k} ${n}`).join(', ');
    console.log(`${impl} ${fam.padEnd(14)} runs ${t.runs} boosted frames/run ${(t.boosted / t.runs).toFixed(1)} of ${(t.frames / t.runs).toFixed(0)} (${(100 * t.boosted / t.frames).toFixed(1)} %), levels ${JSON.stringify(t.levels)}, extra substeps/run ${(t.extra / t.runs).toFixed(0)}, physics ${(t.physMs / t.frames).toFixed(3)} ms/step, total ${(t.totalMs / t.frames).toFixed(3)} ms/step; fastest part at boosted frames: ${parts}`);
  }
}
