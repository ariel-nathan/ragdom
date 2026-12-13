import { Session } from 'node:inspector/promises';
import { SpringSmoother } from '../../../src/behaviours/signals.js';
const variant = process.argv[2];
const sm = new SpringSmoother(0.3);
const acc = new Float64Array(2);
const ctx = { dt: 1 / 60 };
function upd(c: { dt: number }) {
  if (variant === 'a') sm.step(0.5, c.dt);
  else if (variant === 'b') sm.step(acc[1]!, c.dt);
  else sm.step(acc[0]! * 0.01, c.dt);
  acc[0] = acc[0]! + sm.value + 0.001;
}
for (let i = 0; i < 50000; i++) upd(ctx);
const ses = new Session(); ses.connect();
await ses.post('HeapProfiler.startSampling', { samplingInterval: 16, includeObjectsCollectedByMajorGC: true, includeObjectsCollectedByMinorGC: true });
for (let i = 0; i < 20000; i++) upd(ctx);
const { profile } = await ses.post('HeapProfiler.stopSampling') as any;
let t = 0; const walk = (nd: any) => { if (/ps\.ts|signals/.test(nd.callFrame.url)) t += nd.selfSize; for (const c of nd.children) walk(c); };
walk(profile.head); console.log(variant, (t / 20000).toFixed(1));
