// @ts-nocheck
// Bytes per call of the pose kernels the fall layer calls per joint (writeJointDofs with clamping, measureJoint), measured
// with V8's allocation counter over many calls after warm-up, with varied angles (inside and outside the limits).
// npx tsx scripts/dev/fall-kern-alloc.ts
import v8 from 'node:v8';
import { createWorld } from '../../src/world/index.js';
import { writeJointDofs, jointDofs } from '../../src/behaviours/anatomy.js';
import { measureJoint } from '../../src/behaviours/library/falls/fall.js';
const heap = () => v8.getHeapStatistics().total_allocated_bytes;
const w = await createWorld({ seed: 1 });
w.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
const c = w.spawnCharacter({ position: [0, 0, 0] });
for (let k = 0; k < 60; k++) w.step();
const rig = c.rig, J = rig.jointCount, pose = new Float32Array(4 * J), tmp = new Float64Array(3), q = new Float64Array(4);
const st = c.sensors.states;
const n = new Int8Array(J); for (let j = 0; j < J; j++) n[j] = jointDofs(rig, j).length;
// the phase lives in a typed array: a module-level `let` holding a double allocates on every assignment
const PH = new Float64Array(1);
function kern(): void {
  for (let j = 0; j < J; j++) {
    if (n[j] === 0) continue;
    const ph = (PH[0] += 0.37); tmp[0] = 2.5 * Math.sin(ph); tmp[1] = 1.8 * Math.cos(1.3 * ph); tmp[2] = 1.2 * Math.sin(0.7 * ph);
    writeJointDofs(rig, pose, j, tmp, true);
  }
}
function meas(): void { for (let j = 0; j < J; j++) measureJoint(rig, st, j, q, 0); }
for (const [name, f] of [['writeJointDofs (clamped), per joint', kern], ['measureJoint, per joint', meas]] as const) {
  for (let i = 0; i < 20000; i++) f();
  const N = 200000, a = heap();
  for (let i = 0; i < N; i++) f();
  console.log(name.padEnd(40), ((heap() - a) / (N * J)).toFixed(2), 'B/call');
}
w.dispose();
