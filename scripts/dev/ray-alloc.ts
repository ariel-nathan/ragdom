/** Allocation of the pieces of JoltBackend.raycast, each in a loop after warm-up: npx tsx scripts/dev/ray-alloc.ts */
import v8 from 'node:v8';
import { createWorld } from '../../src/world/index.js';
const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
const w = await createWorld({ seed: 1 });
w.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
w.spawnCharacter({ position: [0, 0, 0] });
for (let k = 0; k < 10; k++) w.step();
// eslint-disable-next-line @typescript-eslint/no-explicit-any
const be: any = w.backend;
const hit = { body: -1, userData: 0, distance: 0, point: [0, 0, 0], normal: [0, 0, 0] };
const o: [number, number, number] = [0.5, 2, 0.5], d: [number, number, number] = [0, -1, 0];
const filt = { excludeGroup: 0 };
const filtL = { excludeGroup: 0, layers: ['world', 'prop'] as const };
const N = 30000;
const measure = (name: string, f: () => void): void => {
  for (let i = 0; i < 3000; i++) f();
  let best = Infinity;
  for (let r = 0; r < 3; r++) { const a = heap(); for (let i = 0; i < N; i++) f(); best = Math.min(best, (heap() - a) / N); }
  console.log(`${name.padEnd(40)} ${best.toFixed(1).padStart(8)} B/call`);
};
measure('empty loop', () => {});
measure('raycast(filter null)', () => { be.raycast(o, d, 3, null, hit); });
measure('raycast(excludeGroup)', () => { be.raycast(o, d, 3, filt, hit); });
measure('rayOrigin.Set', () => { be.rayOrigin.Set(o[0], o[1], o[2]); });
measure('rayCollector.Reset', () => { be.rayCollector.Reset(); });
measure('npq.CastRay (all filters)', () => { be.rayCollector.Reset(); be.npq.CastRay(be.rray, be.raySettings, be.rayCollector, be.bpAll, be.olAll, be.bodyAll, be.shapeAll); });
measure('HadHit', () => { be.rayCollector.HadHit(); });
measure('mHit', () => { void be.rayCollector.mHit; });
measure('mHit.mBodyID.GetIndex', () => { be.rayCollector.mHit.mBodyID.GetIndex(); });
measure('mHit.mFraction', () => { void be.rayCollector.mHit.mFraction; });
const rec = be.bodies[0];
measure('GetWorldSpaceSurfaceNormal + GetX/Y/Z', () => { const n = rec.body.GetWorldSpaceSurfaceNormal(be.rayCollector.mHit.mSubShapeID2, be.sR); n.GetX(); n.GetY(); n.GetZ(); });
measure('prepareFilter(excludeGroup)', () => { be.prepareFilter(filt); });
measure('raycast(excludeGroup+layers)', () => { be.raycast(o, d, 3, filtL, hit); });
measure('sphereCast(excludeGroup)', () => { be.sphereCast(o, 0.1, d, 3, filt, hit); });
measure('sphereCast(null)', () => { be.sphereCast(o, 0.1, d, 3, null, hit); });
const tq: [number, number, number] = [0.1, 0.2, 0.3];
measure('addTorque (const vec, count reset)', () => { be.forceCount = 0; be.addTorque(1, tq); });
const r1 = be.bodies[1]; const J = be.J; const act = J.EActivation_Activate;
measure('sV.Set', () => { be.sV.Set(0.1, 0.2, 0.3); });
measure('J.EActivation_Activate read', () => { void J.EActivation_Activate; });
measure('bi.AddTorque(id, sV, act)', () => { be.bi.AddTorque(r1.id, be.sV, act); });
measure('bodyRec', () => { be.bodyRec(1); });
measure('applyForce', () => { be.applyForce(r1, 1, 0.1, 0.2, 0.3, NaN, 0, 0); });
measure('pushForce (reset count)', () => { be.forceCount = 0; be.pushForce(1, 1, 0.1, 0.2, 0.3, NaN, 0, 0); });
const t64 = new Float64Array([0.1, 0.2, 0.3]), t32 = new Float32Array([0.1, 0.2, 0.3]);
measure('addTorque (Float64Array, count reset)', () => { be.forceCount = 0; be.addTorque(1, t64); });
measure('addTorque (Float32Array, count reset)', () => { be.forceCount = 0; be.addTorque(1, t32); });
measure('addTorque (Float64Array, no reset)', () => { be.addTorque(1, t64); });
measure('addTorque (body 0, Float64Array)', () => { be.forceCount = 0; be.addTorque(0, t64); });
const ta = [0.1, 0.2, 0.3], ti = [1, 2, 3], tsub = new Float64Array(9).subarray(3, 6), tobj = { 0: 0.1, 1: 0.2, 2: 0.3, length: 3 };
for (let i = 0; i < 20000; i++) { be.forceCount = 0; be.addTorque(1, ta); be.addTorque(1, ti); be.addTorque(1, t64); be.addTorque(1, t32); be.addTorque(1, tsub); be.addTorque(1, tobj); }
measure('addTorque (Float64Array) after mixed callers', () => { be.forceCount = 0; be.addTorque(1, t64); });
measure('addTorque (Array) after mixed callers', () => { be.forceCount = 0; be.addTorque(1, ta); });
w.dispose();
