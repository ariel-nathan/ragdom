/** Dev: bytes per step of the get-up inside AnimatedLocomotion.playClip (player.step, issueTargets, checkContacts, update, Jolt step). */
import v8 from 'node:v8';
import { createWorld } from '../../src/world/index.js';
import { flatTerrain } from '../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../src/harness/scenarios/terrainSpawn.js';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index.js';
import { AnimatedLocomotion } from '../../src/behaviours/library/locomotion/animated/index.js';
import { builtinLibrary } from '../../src/behaviours/library/getup/select.js';
import { GetUpPlayer } from '../../src/behaviours/library/getup/player.js';
const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
const w = await createWorld({ seed: 1 });
const c = spawnOnTerrain(w, flatTerrain(w), { heading: 0 });
c.behaviours.start(bodyBalanceB);
const anim = new AnimatedLocomotion(w, c);
for (let i = 0; i < 90; i++) { if (i === 30) anim.enable(); w.step(); anim.update(); }
const src = builtinLibrary(c.rig).find((s) => s.name === 'prone')!;
const player = new GetUpPlayer(c.rig, w as never);
// no take-over (the probe plays the clip from a standing body: it would hand over at once)
const prm = anim.params as unknown as { wallDepth: number; contactImpulse: number };
prm.wallDepth = 10; prm.contactImpulse = 1e9;
const WIN = Number(process.env.WIN ?? 8), N = Number(process.env.WINS ?? 7);
const pl = player.placement; pl.source = src; pl.yaw = 0; pl.ox = 0; pl.oz = 0; pl.groundY = 0;
const start = (): void => { anim.playClip(player, 'physics'); };
const med = (v: number[]): string => { const s = [...v].sort((x, y) => x - y); return `median ${s[s.length >> 1]!.toFixed(0)} max ${s[s.length - 1]!.toFixed(0)}`; };
// whole-window deltas only (total_allocated_bytes moves in chunks): A) world.step + update, B) update only (no world.step), C) player.step only
// total_allocated_bytes moves in chunks, so: long windows of whole plays; the once-per-play cost (playClip, the handover to the
// balancer) is measured separately (starts that run 1 step) and subtracted
const part = (name: string, f: () => boolean): void => {
  const play = (): number => { start(); let n = 0; while (n < 1000 && f()) n++; return n; };
  for (let k = 0; k < 30; k++) play();
  const res: number[] = [];
  for (let r = 0; r < N; r++) {
    let steps = 0; const a = heap();
    for (let k = 0; k < WIN; k++) steps += play();
    const whole = heap() - a;
    const b = heap();
    for (let k = 0; k < WIN; k++) { start(); f(); anim.takeOver?.('host'); }
    res.push((whole - (heap() - b)) / steps);
  }
  console.log(name.padEnd(34), res.map((x) => x.toFixed(0)).join(' '), med(res));
};
const priv = anim as unknown as Record<string, (...x: unknown[]) => unknown>;
const fixed = (name: string, n: number, f: () => void): void => {
  start(); for (let k = 0; k < 3000; k++) f();
  const res: number[] = [];
  for (let r = 0; r < N; r++) { const a = heap(); for (let k = 0; k < n; k++) f(); res.push((heap() - a) / n); }
  console.log(name.padEnd(34), res.map((x) => x.toFixed(0)).join(' '), med(res));
};
part('world.step + anim.update', () => { w.step(); anim.update(); return anim.mode === 'clip'; });
part('anim.update only', () => { anim.update(); return anim.mode === 'clip'; });
part('player.step only', () => player.step(1 / 60));

fixed('issueTargets (moveKinematic x19)', 20000, () => priv.issueTargets!.call(anim, 1 / 60, player.targets));
fixed('checkContacts', 20000, () => priv.checkContacts!.call(anim));
start();
fixed('world.step, clip held (Jolt)', 4000, () => w.step());
if (process.env.PROFILE) {
  const { Session } = await import('node:inspector/promises');
  const se = new Session(); se.connect();
  await se.post('HeapProfiler.startSampling', { samplingInterval: 32, includeObjectsCollectedByMajorGC: true, includeObjectsCollectedByMinorGC: true } as never);
  let steps = 0;
  for (let k = 0; k < 60; k++) { start(); while (anim.mode === 'clip' && steps < 1e6) { anim.update(); steps++; } }
  const pr = (await se.post('HeapProfiler.stopSampling')) as { profile: { head: Node } };
  interface Node { callFrame: { functionName: string; url: string; lineNumber: number }; selfSize: number; children: Node[] }
  const tot = new Map<string, number>();
  const walk = (n: Node): void => { if (n.selfSize) { const key = `${n.callFrame.functionName} ${n.callFrame.url.split('/').slice(-2).join('/')}`; tot.set(key, (tot.get(key) ?? 0) + n.selfSize); } n.children.forEach(walk); };
  walk(pr.profile.head);
  for (const [key, v] of [...tot].sort((a, b) => b[1] - a[1]).slice(0, 14)) console.log((v / steps).toFixed(1), key);
}
