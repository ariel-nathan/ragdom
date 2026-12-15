/**
 * Performance of the Three.js binding, headless (no renderer, so no GPU cost is included).
 *   npx tsx scripts/three-bench.ts [--frames 600] [--counts 1,4,10]
 * For each character count it stands the characters on a ground, then times per frame (one fixed step each):
 *   step    sim.update with the skins and debug views detached (world step + behaviours + pose reads + interpolation)
 *   skin    the same with a mannequin skin on every character (adds the skeleton fit and bone matrix copy)
 *   debug   the same with a debug view on every character, no skin
 * and the skin and debug view updates alone. Prints a table of mean and 95th percentile milliseconds and bytes allocated.
 */
import v8 from 'node:v8';
import { FIXED_DT } from '../src/core/types.js';
import { RagdomDebugView, RagdomSim, RagdomSkin, addGround } from '../src/three/index.js';

const arg = (name: string, def: string): string => { const i = process.argv.indexOf(`--${name}`); return i >= 0 ? process.argv[i + 1]! : def; };
const frames = Number(arg('frames', '600'));
const counts = arg('counts', '1,4,10').split(',').map(Number);
const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;

interface Stat { mean: number; p95: number; bytes: number }
function stat(samples: number[], bytes: number): Stat {
  const s = [...samples].sort((a, b) => a - b);
  return { mean: samples.reduce((a, b) => a + b, 0) / samples.length, p95: s[Math.floor(s.length * 0.95)]!, bytes };
}

async function run(n: number, mode: 'step' | 'skin' | 'debug'): Promise<{ frame: Stat; view: Stat }> {
  const sim = await RagdomSim.create({ seed: 1 });
  addGround(sim.world);
  const views: { update(f: Float32Array): void }[] = [];
  for (let i = 0; i < n; i++) {
    const c = sim.spawn({ position: [(i % 5) * 1.5, 0, Math.floor(i / 5) * 1.5] });
    if (mode === 'skin') views.push(RagdomSkin.create(c));
    if (mode === 'debug') views.push(new RagdomDebugView(c));
  }
  // views attach themselves to the character (updated inside sim.update); time them alone as well
  for (let i = 0; i < 120; i++) sim.update(FIXED_DT); // settle and warm the JIT
  const ft: number[] = [];
  const a0 = heap();
  for (let i = 0; i < frames; i++) {
    const t = performance.now();
    sim.update(FIXED_DT);
    ft.push(performance.now() - t);
  }
  const bytes = (heap() - a0) / frames;
  const vt: number[] = [];
  const frame0 = sim.characters[0]!.frame;
  const v0 = heap();
  for (let i = 0; i < frames; i++) {
    const t = performance.now();
    for (const v of views) v.update(frame0);
    vt.push(performance.now() - t);
  }
  const vb = (heap() - v0) / frames;
  sim.dispose();
  return { frame: stat(ft, bytes), view: stat(vt, vb) };
}

const f = (x: number): string => x.toFixed(3).padStart(8);
console.log(`node ${process.version}, ${frames} frames of ${(FIXED_DT * 1000).toFixed(2)} ms after 120 warm-up frames (headless, no GPU)`);
console.log('chars  mode    frame mean   p95  | views alone mean  p95 | bytes/frame');
for (const n of counts) {
  for (const mode of ['step', 'skin', 'debug'] as const) {
    const r = await run(n, mode);
    console.log(`${String(n).padStart(4)}  ${mode.padEnd(6)} ${f(r.frame.mean)} ${f(r.frame.p95)} | ${f(r.view.mean)} ${f(r.view.p95)} | ${Math.round(r.frame.bytes)}`);
  }
}
