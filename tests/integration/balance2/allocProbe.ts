// Dev tool: allocation sites of bodyBalanceB.update on a static frame (sampling heap profiler).
import { Session } from 'node:inspector';
import { createBehaviourStack, createRng } from '../../../src/behaviours/index.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import { buildRig, DT, neutralSensors, noWorld } from '../../behaviours/fixtures.js';

const rig = buildRig();
const sensors = neutralSensors(rig);
const stack = createBehaviourStack(rig, createRng(5));
stack.start(bodyBalanceB);
let k = 0;
for (; k < 20000; k++) stack.update(sensors, noWorld, k * DT, DT);
const s = new Session(); s.connect();
const post = (m: string, p?: object): Promise<any> => new Promise((res, rej) => s.post(m, p ?? {}, (e, r) => (e ? rej(e) : res(r))));
await post('HeapProfiler.enable');
await post('HeapProfiler.startSampling', { samplingInterval: 64, includeObjectsCollectedByMajorGC: true, includeObjectsCollectedByMinorGC: true });
for (let i = 0; i < 20000; i++, k++) stack.update(sensors, noWorld, k * DT, DT);
const { profile } = await post('HeapProfiler.stopSampling');
const sites = new Map<string, number>();
const walk = (n: any): void => {
  const f = n.callFrame; const key = `${f.functionName}@${f.url.split('/').pop()}:${f.lineNumber + 1}`;
  if (n.selfSize) sites.set(key, (sites.get(key) ?? 0) + n.selfSize);
  for (const c of n.children) walk(c);
};
walk(profile.head);
const st = stack as unknown as { layers?: unknown[] };
void st;
for (const [kk, v] of [...sites].sort((a, b) => b[1] - a[1]).slice(0, 15)) console.log((v / 20000).toFixed(1), 'B/upd', kk);
