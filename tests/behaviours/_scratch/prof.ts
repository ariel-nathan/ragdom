import { Session } from 'node:inspector/promises';
import v8 from 'node:v8';
import { createBehaviourStack, createRng, breathe, armsCounterbalance, headLook, armReach, flinch, PRIORITY } from '../../../src/behaviours/index.js';
import { buildRig, neutralSensors, noWorld, DT } from '../fixtures.js';

const which = process.argv[2] ?? 'empty';
const rig = buildRig();
const s = createBehaviourStack(rig, createRng(30));
if (which === 'breathe' || which === 'all') s.start(breathe, {}, { priority: PRIORITY.idle });
if (which === 'counter' || which === 'all') s.start(armsCounterbalance, {}, { priority: PRIORITY.upperBody });
if (which === 'headLook' || which === 'all') s.start(headLook, { mode: 'point', x: 1, y: 1.7, z: 3 }, { priority: 15 });
if (which === 'reach' || which === 'all') s.start(armReach, { part: 'spine_upper', hand: 'left' }, { priority: PRIORITY.upperBodyHigh });
if (which === 'reachPt') s.start(armReach, { target: 'point', x: 0.3, y: 1.2, z: 0.4, hand: 'left' }, { priority: PRIORITY.upperBodyHigh });
if (which === 'flinch') s.start(flinch, { hold: 1000 } as never, { priority: PRIORITY.reaction });
const sens = neutralSensors(rig);
const T = 12.5;
const run = (n: number) => { for (let i = 0; i < n; i++) s.update(sens, noWorld, T, DT); };
run(5000);
const heap = () => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
const a = heap(); run(1000); const b = heap(); run(21000); const c = heap();
console.log(which, 'B/update', (((c - b) - (b - a)) / 20000).toFixed(1));
if (process.argv[3] === 'prof') {
  const ses = new Session(); ses.connect();
  await ses.post('HeapProfiler.startSampling', { samplingInterval: 32, includeObjectsCollectedByMajorGC: true, includeObjectsCollectedByMinorGC: true });
  run(20000);
  const { profile } = await ses.post('HeapProfiler.stopSampling') as { profile: { head: Node } };
  interface Node { callFrame: { functionName: string; url: string; lineNumber: number; columnNumber: number }; selfSize: number; children: Node[] }
  const rows: [string, number][] = [];
  const walk = (n: Node, path: string[]) => {
    const name = `${n.callFrame.functionName || '(anon)'}@${n.callFrame.url.split('/').slice(-2).join('/')}:${n.callFrame.lineNumber + 1}:${n.callFrame.columnNumber + 1}`;
    const p = [...path, name];
    if (n.selfSize > 0) rows.push([p.slice(-4).join(' < '.replace('<','>')), n.selfSize]);
    for (const ch of n.children) walk(ch, p);
  };
  walk(profile.head, []);
  rows.sort((x, y) => y[1] - x[1]);
  for (const [k, v] of rows.slice(0, 25)) console.log((v / 20000).toFixed(1).padStart(7), 'B/upd', k);
}
