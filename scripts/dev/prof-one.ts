/**
 * Sampling-profiler sites (function + source line) of ONE replayed phase on a running world, for
 * finding allocation sites; absolute numbers are inflated by the profiler, use phase-alloc.ts for those.
 * node --enable-source-maps --import tsx scripts/dev/prof-one.ts <muscles|stack|footLoad|sensors|director|step> [--fall] [--second]
 * --second: a first world is run and disposed before (closures of a second world share feedback)
 */
import { Session } from 'node:inspector/promises';
import { findSourceMap } from 'node:module';
import { createWorld } from '../../src/world/index.js';
import { bodyBalanceB, InjuryDirector, startFall } from '../../src/behaviours/library/index.js';
import { armReach } from '../../src/behaviours/index.js';

interface Node { callFrame: { functionName: string; url: string; lineNumber: number; columnNumber: number }; selfSize: number; children: Node[] }
const which = process.argv[2] ?? 'muscles';
if (process.argv.includes('--second')) {
  const w0 = await createWorld({ seed: 1 });
  w0.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
  const c0 = w0.spawnCharacter({ position: [0, 0, 0] });
  c0.behaviours.start(bodyBalanceB, {}, { fadeIn: 0 });
  c0.behaviours.start(armReach, { site: 'chest_l', hand: 'right' }, { fadeIn: 0.1 });
  const d0 = new InjuryDirector(c0);
  for (let k = 0; k < 900; k++) { w0.step(); d0.update(); }
  w0.dispose();
}
const w = await createWorld({ seed: 1 });
w.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
const c = w.spawnCharacter({ position: [0, 0, 0] });
c.behaviours.start(bodyBalanceB, {}, { fadeIn: 0 });
c.behaviours.start(armReach, { site: 'chest_l', hand: 'right' }, { fadeIn: 0.1 });
const d = new InjuryDirector(c);
for (let k = 0; k < 600; k++) { w.step(); d.update(); }
if (process.argv.includes('--fall')) {
  c.applyImpulse('spine_upper', [0, 0, -120]);
  for (let k = 0; k < 20; k++) { w.step(); d.update(); }
  startFall(c, { start: 'direct' });
  for (let k = 0; k < 30; k++) { w.step(); d.update(); }
}
// eslint-disable-next-line @typescript-eslint/no-explicit-any
const W: any = w, ch: any = W.characters[0], be: any = w.backend;
const DT = 1 / 60, T = W.time as number;
const fns: Record<string, () => void> = {
  muscles: () => ch.muscles.apply(ch.control, ch.states, ch.contacts, DT),
  stack: () => ch.behaviours.update(ch.sensorSystem.frame, ch.bworld, T, DT),
  footLoad: () => ch.footLoad.update(be, ch.states, ch.contacts, DT),
  sensors: () => ch.sensorSystem.update(ch.input),
  director: () => d.update(),
  step: () => { w.step(); d.update(); },
};
const f = fns[which]!;
const N = which === 'step' ? 3000 : 10000;
for (let i = 0; i < 1000; i++) f();
const s = new Session(); s.connect();
await s.post('HeapProfiler.enable');
await s.post('HeapProfiler.startSampling', { samplingInterval: 32, includeObjectsCollectedByMajorGC: true, includeObjectsCollectedByMinorGC: true });
for (let i = 0; i < N; i++) f();
const { profile } = (await s.post('HeapProfiler.stopSampling')) as unknown as { profile: { head: Node } };
const line = (fr: Node['callFrame']): string => {
  try { const e = findSourceMap(fr.url)?.findEntry(fr.lineNumber, fr.columnNumber) as { originalLine?: number } | undefined; if (e?.originalLine !== undefined) return String(e.originalLine + 1); } catch { /* */ }
  return '?';
};
const sites = new Map<string, number>();
const stack: Node[] = [];
const walk = (n: Node): void => {
  stack.push(n);
  if (n.selfSize > 0) {
    // innermost frame + its project caller chain (3 deep)
    const chain: string[] = [];
    for (let k = stack.length - 1; k >= 0 && chain.length < 3; k--) {
      const fr = stack[k]!.callFrame; const u = fr.url.replace(/\\/g, '/');
      const i = u.indexOf('/src/');
      if (i < 0 && chain.length === 0) { chain.push(`[${fr.functionName || '(anon)'} ${u.split('/').pop()}]`); continue; }
      if (i < 0) continue;
      chain.push(`${u.slice(i + 5)}:${line(fr)} ${fr.functionName || '(anon)'}`);
    }
    const key = chain.join(' <- ');
    sites.set(key, (sites.get(key) ?? 0) + n.selfSize);
  }
  n.children.forEach(walk);
  stack.pop();
};
walk(profile.head);
const tot = [...sites.values()].reduce((a, b) => a + b, 0);
console.log(`${which}: sampled ${(tot / N).toFixed(0)} B/call (profiler-inflated)`);
for (const [k, v] of [...sites].sort((a, b) => b[1] - a[1]).slice(0, 25)) console.log(`${(v / N).toFixed(1).padStart(8)}  ${k}`);
w.dispose();
