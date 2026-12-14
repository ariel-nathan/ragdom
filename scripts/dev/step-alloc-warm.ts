/**
 * step-alloc.ts with a JIT warm-up for the fall scenario: WARM=n runs n unprofiled falls (same worlds and pushes, cycled)
 * before the 12 profiled ones. Without it the fall numbers are dominated by code that has not been optimised yet (first
 * falls in the process: interpreter / baseline code boxes every double).
 * WARM=12 node --enable-source-maps --import tsx scripts/dev/step-alloc-warm.ts fall [--sites N]
 */
/**
 * Who allocates during world.step(): V8's sampling heap profiler (64 B interval, objects already
 * collected by GC included) over many steps, every sample attributed
 *   - to an OWNER: the innermost frame in a behaviour library folder (the layer, e.g. balance2,
 *     falls, injury, armReach), else the innermost project frame's area (sensors, stack, muscles,
 *     backend, world, core), else "outside src" (vite/tsx glue, node internals);
 *   - to a SITE: the innermost project frame (file:line function).
 * Scenarios:
 *   steady  bodyBalanceB + armReach + InjuryDirector, standing (profiled after 10 s of warm-up)
 *   fall    the same stack, a chest push, then startFall (direct); 4 s after the push, 12 worlds
 * node --enable-source-maps --import tsx scripts/dev/step-alloc.ts [steady|fall|both] [--sites N] [--json file]
 */
import { Session } from 'node:inspector/promises';
import { writeFileSync } from 'node:fs';
import { findSourceMap } from 'node:module';
import { createWorld } from '../../src/world/index.js';
import { bodyBalanceB, InjuryDirector, startFall } from '../../src/behaviours/library/index.js';
import { armReach } from '../../src/behaviours/index.js';
import type { Character, World } from '../../src/index.js';

interface Node { callFrame: { functionName: string; url: string; lineNumber: number; columnNumber: number }; selfSize: number; children: Node[] }

const args = process.argv.slice(2);
const which = args.find((a) => !a.startsWith('--')) ?? 'both';
const WARM = Number(process.env.WARM ?? 0);
const nSites = Number(args[args.indexOf('--sites') + 1] ?? 25) || 25;
const jsonOut = args.includes('--json') ? args[args.indexOf('--json') + 1] : undefined;

const session = new Session();
session.connect();
await session.post('HeapProfiler.enable');

type Agg = { owners: Map<string, number>; sites: Map<string, number>; steps: number };
const newAgg = (): Agg => ({ owners: new Map(), sites: new Map(), steps: 0 });

/** source line of a generated position (tsx emits inline source maps; needs --enable-source-maps) */
function srcLine(url: string, line: number, col: number): string {
  try {
    const m = findSourceMap(url);
    const e = m?.findEntry(line, col) as { originalLine?: number } | undefined;
    if (e && e.originalLine !== undefined) return String(e.originalLine + 1);
  } catch { /* no map */ }
  return `?${line + 1}:${col + 1}`;
}

function areaOf(url: string): string | null {
  const u = url.replace(/\\/g, '/');
  const i = u.indexOf('/src/');
  if (i < 0 || u.includes('node_modules')) return null;
  const rel = u.slice(i + 5);
  const lib = rel.match(/^behaviours\/library\/([^/.]+)/);
  if (lib) return 'layer:' + lib[1];
  const top = rel.split('/')[0]!.replace(/\.ts$/, '');
  return top;
}

async function profile(agg: Agg, steps: number, run: () => void): Promise<void> {
  await session.post('HeapProfiler.startSampling', { samplingInterval: 64, includeObjectsCollectedByMajorGC: true, includeObjectsCollectedByMinorGC: true });
  run();
  const { profile: p } = (await session.post('HeapProfiler.stopSampling')) as unknown as { profile: { head: Node } };
  agg.steps += steps;
  const stack: Node[] = [];
  const walk = (n: Node): void => {
    stack.push(n);
    if (n.selfSize > 0) {
      let owner: string | null = null, site: string | null = null;
      for (let k = stack.length - 1; k >= 0; k--) {
        const f = stack[k]!.callFrame, a = areaOf(f.url);
        if (!a) continue;
        if (!site) {
          const u = f.url.replace(/\\/g, '/');
          site = `${u.slice(u.indexOf('/src/') + 5)}:${srcLine(f.url, f.lineNumber, f.columnNumber)} ${f.functionName || '(anon)'}`;
          owner ??= a.startsWith('layer:') ? a : null;
          if (!owner) owner = a; // provisional: innermost area
        }
        if (a.startsWith('layer:')) { owner = a; break; }
      }
      const o = owner ?? 'outside src';
      agg.owners.set(o, (agg.owners.get(o) ?? 0) + n.selfSize);
      const s = site ?? `outside src: ${n.callFrame.functionName || '(anon)'} ${n.callFrame.url.split(/[\\/]/).pop()}:${n.callFrame.lineNumber + 1}`;
      agg.sites.set(s, (agg.sites.get(s) ?? 0) + n.selfSize);
    }
    n.children.forEach(walk);
    stack.pop();
  };
  walk(p.head);
}

async function setup(seed: number): Promise<{ w: World; c: Character; d: InjuryDirector }> {
  const w = await createWorld({ seed });
  w.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
  const c = w.spawnCharacter({ position: [0, 0, 0] });
  c.behaviours.start(bodyBalanceB, {}, { fadeIn: 0 });
  c.behaviours.start(armReach, { site: 'chest_l', hand: 'right' }, { fadeIn: 0.1 });
  const d = new InjuryDirector(c);
  return { w, c, d };
}

function report(name: string, agg: Agg): object {
  const per = (b: number): number => b / agg.steps;
  const total = [...agg.owners.values()].reduce((s, v) => s + v, 0);
  console.log(`\n== ${name}: ${agg.steps} steps, sampled ${per(total).toFixed(0)} B/step`);
  const owners = [...agg.owners].sort((a, b) => b[1] - a[1]);
  for (const [k, v] of owners) console.log(`  ${k.padEnd(22)} ${per(v).toFixed(0).padStart(7)} B/step`);
  console.log(`  -- top ${nSites} sites`);
  const sites = [...agg.sites].sort((a, b) => b[1] - a[1]).slice(0, nSites);
  for (const [k, v] of sites) console.log(`  ${per(v).toFixed(0).padStart(7)} B/step  ${k}`);
  return { steps: agg.steps, perStep: per(total), owners: Object.fromEntries(owners.map(([k, v]) => [k, per(v)])), sites: Object.fromEntries(sites.map(([k, v]) => [k, per(v)])) };
}

const out: Record<string, object> = {};
if (which === 'steady' || which === 'both') {
  const { w, d } = await setup(1);
  for (let k = 0; k < 600; k++) { w.step(); d.update(); }
  const agg = newAgg();
  const N = 3600;
  await profile(agg, N, () => { for (let k = 0; k < N; k++) { w.step(); d.update(); } });
  out.steady = report('steady (bodyBalanceB + armReach + injury director, standing)', agg);
  w.dispose();
}
if (which === 'fall' || which === 'both') {
  const agg = newAgg();
  for (let r = 0; r < 12 + WARM; r++) {
    const { w, c, d } = await setup(1 + (r % 12));
    for (let k = 0; k < 120; k++) { w.step(); d.update(); }
    const N = 240;
    const rr = r % 12, push: [number, number, number] = [(rr % 3 - 1) * 60, 0, rr % 2 ? 120 : -120];
    const body = () => {
      c.applyImpulse('spine_upper', push);
      for (let k = 0; k < N; k++) {
        if (k === 20) startFall(c, { start: 'direct' });
        w.step(); d.update();
      }
    };
    if (r < WARM) body(); else await profile(agg, N, body);
    w.dispose();
  }
  out.fall = report('fall (push, startFall direct, 4 s; 12 worlds)', agg);
}
if (jsonOut) writeFileSync(jsonOut, JSON.stringify(out, null, 1));
await session.post('HeapProfiler.disable');
session.disconnect();
