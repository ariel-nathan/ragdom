import v8 from 'node:v8';
import { describe, expect, it } from 'vitest';
import { createPose, getJointAngles, setJointAngles } from '../../src/behaviours/index.js';
import { buildRig } from './fixtures.js';

// Separate file on purpose: vitest isolates modules per file, so the property-access feedback of the
// anatomy module is not polluted by the many differently-shaped literals of anatomy.test.ts. (With
// megamorphic call sites V8 boxes the loaded doubles: ~70 B per call; see the note in anatomy.ts.)
const rig = buildRig();

describe('anatomy allocation', () => {
  it('is allocation-free with a reused angles object', () => {
    const heap = (): number | undefined => (v8.getHeapStatistics() as unknown as { total_allocated_bytes?: number }).total_allocated_bytes;
    if (heap() === undefined) return;
    const p = createPose(rig);
    const hip = rig.jointIndex('hip_r');
    const angles = { flexion: 0.5, abduction: 0.1, rotation: 0 };
    const out = { flexion: 0, abduction: 0, rotation: 0 };
    const runN = (n: number): void => {
      for (let k = 0; k < n; k++) {
        setJointAngles(rig, p, hip, angles);
        getJointAngles(rig, p, hip, out);
      }
    };
    runN(20000);
    const a = heap()!;
    runN(10000);
    const b = heap()!;
    runN(210000);
    const c = heap()!;
    expect(((c - b) - (b - a)) / 200000).toBeLessThan(4);
  });
});
