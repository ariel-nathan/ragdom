/** Dev: per-call allocation of the parts of AnimatedLocomotion.update(). */
import v8 from 'node:v8';
import { createWorld } from '../../src/world/index.js';
import { flatTerrain } from '../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../src/harness/scenarios/terrainSpawn.js';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index.js';
import { AnimatedLocomotion } from '../../src/behaviours/library/locomotion/animated/index.js';
import { createGaitSample } from '../../src/behaviours/library/locomotion/gaitSource.js';
import { createProceduralGait } from '../../src/behaviours/library/locomotion/index.js';
const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
const w = await createWorld({ seed: 1 });
const c = spawnOnTerrain(w, flatTerrain(w), { heading: 0 });
c.behaviours.start(bodyBalanceB);
const anim = new AnimatedLocomotion(w, c);
for (let i = 0; i < 240; i++) { if (i === 30) anim.enable(); anim.setCommand(i > 60 ? 1.4 : 0, 0.2); w.step(); anim.update(); }
const a = anim as unknown as Record<string, (...x: unknown[]) => unknown>;
const smp = createGaitSample(c.rig);
const o3: [number, number, number] = [0, 1, 0], d3: [number, number, number] = [0, -1, 0];
const hit = { body: -1, point: [0, 0, 0], normal: [0, 0, 0], distance: 0, fraction: 0, userData: -1 } as never;
const pg = createProceduralGait(c.rig); pg.reset(0, 1.4); pg.setCommand(1.4, 0.2);
let tt = 0;
const tests: [string, () => void][] = [
  ['procedural sample', () => { tt += 1 / 60; pg.sample(tt, smp); }],
  ['raycast prealloc', () => { w.raycast(o3, d3, 4, hit); }],
  ['backend raycast', () => { w.backend.raycast(o3, d3, 4, null, hit); }],
  ['update', () => anim.update()],
  ['source.sample', () => anim.source.sample(3, smp)],
  ['solver.step', () => anim.solver.step(smp, 1 / 60)],
  ['checkContacts', () => a.checkContacts!.call(anim)],
  ['issueTargets', () => a.issueTargets!.call(anim, 1 / 60)],
  ['raycast', () => { const hit = { body: -1, point: [0, 0, 0], normal: [0, 0, 0], distance: 0, fraction: 0, userData: -1 } as never; w.raycast([0, 1, 0], [0, -1, 0], 4, hit); }],
];
for (const [n, f] of tests) {
  for (let k = 0; k < 3000; k++) f();
  const h0 = heap();
  for (let k = 0; k < 20000; k++) f();
  console.log(n, ((heap() - h0) / 20000).toFixed(1));
}
// allocation sites of update() (sampling heap profiler)
if (process.env.PROFILE) {
  const { Session } = await import('node:inspector/promises');
  const s = new Session(); s.connect();
  await s.post('HeapProfiler.startSampling', { samplingInterval: 64, includeObjectsCollectedByMajorGC: true, includeObjectsCollectedByMinorGC: true } as never);
  for (let k = 0; k < 20000; k++) anim.update();
  const r = (await s.post('HeapProfiler.stopSampling')) as { profile: { head: Node } };
  interface Node { callFrame: { functionName: string; url: string; lineNumber: number }; selfSize: number; children: Node[] }
  const tot = new Map<string, number>();
  const walk = (n: Node): void => { if (n.selfSize) { const k = `${n.callFrame.functionName} ${n.callFrame.url.split('/').slice(-2).join('/')}:${n.callFrame.lineNumber + 1}`; tot.set(k, (tot.get(k) ?? 0) + n.selfSize); } n.children.forEach(walk); };
  walk(r.profile.head);
  for (const [k, v] of [...tot].sort((a, b) => b[1] - a[1]).slice(0, 15)) console.log((v / 20000).toFixed(1), k);
}
if (process.env.OPT) {
  const status = new Function('f', 'return %GetOptimizationStatus(f)') as (f: unknown) => number;
  const proto = Object.getPrototypeOf(anim.solver) as Record<string, unknown>;
  for (const k of ['step', 'probe', 'clearance', 'corner']) if (proto[k]) console.log(k, (status(proto[k]) >>> 0).toString(2));
}
