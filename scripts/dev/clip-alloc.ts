/** Dev: allocation per call of the clip sampler / clip gait. Bundle with esbuild and run under plain node for real numbers
 *  (tsx and vitest transforms inflate them several-fold). Args: s | s0 | s1 | s2 | p | m | g (one probe) or none. */
import v8 from 'node:v8';
import { createRigInfo, HUMANOID } from '../../src/rig/index.js';
import * as A from '../../src/behaviours/library/locomotion/animated/index.js';
import { createGaitSample } from '../../src/behaviours/library/locomotion/gaitSource.js';
const rig = createRigInfo(HUMANOID);
const clip = A.decodeClipPack(A.UAL1).get('Walk_Loop')!;
const smp = new A.ClipSampler(rig, clip), fr = A.createClipFrame(rig);
const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
const probe = (name: string, f: (i: number) => void): void => {
  for (let i = 0; i < 20000; i++) f(i);
  let per = Infinity;
  for (let r = 0; r < 3; r++) { const h = heap(); for (let i = 0; i < 50000; i++) f(i); per = Math.min(per, (heap() - h) / 50000); }
  console.log(name, per.toFixed(1));
};
probe('noop', () => {});
const only = process.argv[2];
if (only === 'p') { probe('samplePhase first', (i) => smp.samplePhase((i * 0.01) % 1, fr)); process.exit(0); }
if (only === 's') { probe('sample first', (i) => smp.sample(i * 0.0167, fr)); process.exit(0); }
if (only === 's0') { probe('sample t<1 first', (i) => smp.sample((i % 60) * 0.0167, fr, true)); process.exit(0); }
if (only === 's1') { probe('s1', (i) => smp.sample((i % 60) * 0.0167, fr)); process.exit(0); }
if (only === 's2') { probe('s2', (i) => smp.sample(i * 0.0167, fr, false)); process.exit(0); }
if (only === 'm') { probe('mirror first', (i) => smp.sample(i * 0.0167, fr, true)); process.exit(0); }
if (only === 'g') { const g = A.createClipGait(rig), s = createGaitSample(rig); g.setCommand(1.4, 0); let t = 0; probe('gait first', () => { t += 1 / 60; g.sample(t, s); }); process.exit(0); }
probe('sample', (i) => smp.sample(i * 0.0167, fr));
probe('sample mirror', (i) => smp.sample(i * 0.0167, fr, true));
probe('samplePhase', (i) => smp.samplePhase((i * 0.01) % 1, fr));
const g = A.createClipGait(rig), s = createGaitSample(rig);
g.setCommand(1.4, 0); let t = 0;
probe('gait walk', () => { t += 1 / 60; g.sample(t, s); });
g.setCommand(2.4, 0.5);
probe('gait blend', () => { t += 1 / 60; g.sample(t, s); });
