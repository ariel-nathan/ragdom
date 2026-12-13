import { Session } from 'node:inspector/promises';
import { SmoothNoise, SpringSmoother } from '../../../src/behaviours/signals.js';
import { createRng } from '../../../src/behaviours/index.js';
const n = [0, 1, 2, 3].map((k) => new SmoothNoise(createRng(k), 0.1 + 0.05 * k, 1));
const sm = new SpringSmoother(0.3);
const ctx = { dt: 1 / 60 };
const acc = new Float64Array(1);
function upd(c: { dt: number }) { for (let i = 0; i < 4; i++) { const x = n[i]!; x.step(c.dt); acc[0] = acc[0]! + x.value; } }
for (let i = 0; i < 50000; i++) upd(ctx);
const ses = new Session(); ses.connect();
await ses.post('HeapProfiler.startSampling', { samplingInterval: 16, includeObjectsCollectedByMajorGC: true, includeObjectsCollectedByMinorGC: true });
for (let i = 0; i < 20000; i++) upd(ctx);
const { profile } = await ses.post('HeapProfiler.stopSampling') as any;
const rows: [string, number][] = [];
const walk = (nd: any) => { if (nd.selfSize) rows.push([nd.callFrame.functionName + '@' + nd.callFrame.url.split('/').pop(), nd.selfSize]); for (const c of nd.children) walk(c); };
walk(profile.head); rows.sort((a, b) => b[1] - a[1]);
for (const [k, v] of rows.slice(0, 5)) console.log((v / 20000).toFixed(1), k);
