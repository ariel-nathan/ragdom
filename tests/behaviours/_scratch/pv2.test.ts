import { Session } from 'node:inspector/promises';
import v8 from 'node:v8';
import { it } from 'vitest';
import { createBehaviourStack, createRng, breathe, armsCounterbalance, headLook } from '../../../src/behaviours/index.js';
import { buildRig, neutralSensors, noWorld, DT } from '../fixtures.js';
it('prof empty', async () => {
  const rig = buildRig();
  { const p = createBehaviourStack(rig, createRng(1)); p.start(armsCounterbalance, {}, {}); const ss = neutralSensors(rig); (ss as any).stabilityMargin = -0.05; for (let i = 0; i < 20000; i++) p.update(ss, noWorld, 12.5, DT); }
  const s = createBehaviourStack(rig, createRng(30)); s.start(headLook, { mode: 'point', x: 1, y: 1.7, z: 3 }, { priority: 15 });
  const sens = neutralSensors(rig); (sens as any).stabilityMargin = -0.05;
  const runN = (k: number): void => { for (let i = 0; i < k; i++) s.update(sens, noWorld, 12.5, DT); };
  runN(20000);
  const heap = () => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
  for (let r = 0; r < 3; r++) { const a = heap(); runN(10000); process.stderr.write(`raw ${((heap() - a) / 10000).toFixed(1)}\n`); }
  const a0 = heap(); for (let i = 0; i < 10000; i++) {} process.stderr.write(`idle loop ${((heap() - a0) / 10000).toFixed(1)}\n`);
  const ses = new Session(); ses.connect();
  await ses.post('HeapProfiler.startSampling', { samplingInterval: 32, includeObjectsCollectedByMajorGC: true, includeObjectsCollectedByMinorGC: true });
  runN(20000);
  const { profile } = await ses.post('HeapProfiler.stopSampling') as any;
  const rows: [string, number][] = [];
  const walk = (n: any, p: string[]) => { const nm = `${n.callFrame.functionName || '(anon)'}@${n.callFrame.url.split('/').pop()}:${n.callFrame.lineNumber + 1}`; const pp = [...p, nm]; if (n.selfSize) rows.push([pp.slice(-3).join(' > '), n.selfSize]); for (const c of n.children) walk(c, pp); };
  walk(profile.head, []); rows.sort((x, y) => y[1] - x[1]);
  for (const [k, v] of rows.slice(0, 8)) process.stderr.write(`${(v / 20000).toFixed(1)} ${k}\n`);
});
