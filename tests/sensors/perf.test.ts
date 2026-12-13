import { describe, expect, it } from 'vitest';
import { Session } from 'node:inspector/promises';
import { performance } from 'node:perf_hooks';
import { createSensorSystem } from '../../src/sensors/index.js';
import type { SensorInput } from '../../src/sensors/types.js';
import * as F from './fixtures.js';

/** Two alternating inputs (standing with foot contacts, and moving with a hand contact) to exercise all branches. */
function inputs(): SensorInput[] {
  const a = F.restPose();
  const b = F.setRigidRotation(F.restPose(F.rotY(30), [0.2, 0.01, 0.1]), [0, 1, 0], [0.3, 0.5, -0.2], [0.4, -0.1, 0.2]);
  const cb = F.groundContacts(b, 0, { tol: 0.02 });
  F.addContact(cb, F.I('hand_l'), [0, 0, 0], [1, 0, 0], { approach: 1 });
  const probe = F.flatProbe(0);
  // Phase-2 paths: contacts carrying the other body + its velocity, a probe reporting body and
  // velocity, and proximity support without contacts (per-corner probes).
  const ca = F.groundContacts(a);
  const withOther = Object.assign(ca, { other: new Int32Array(256).fill(7), otherVelocity: new Float32Array(256 * 3).fill(0.5) });
  const movingProbe: SensorInput['groundProbe'] = (x, z, fromY, out) => {
    if (!probe(x, z, fromY, out)) return false;
    out.body = 7;
    if (out.velocity) {
      out.velocity[0] = 1;
      out.velocity[1] = 0;
      out.velocity[2] = 0;
    }
    return true;
  };
  const lifted = F.translate(F.restPose(), [0, 0.004, 0]);
  // One probe function for all inputs: a world has one probe implementation; a polymorphic call
  // site would box the double arguments (an artefact of mixing probe functions in one test).
  return [F.input(a, withOther, movingProbe), F.input(b, cb, movingProbe), F.input(lifted, F.makeContacts(), movingProbe)];
}

interface ProfileNode {
  callFrame: { functionName: string; url: string; lineNumber: number };
  selfSize: number;
  children: ProfileNode[];
}

/**
 * Run `fn` under V8's sampling heap profiler (including objects already
 * collected by GC) and return the sampled bytes whose allocating frame lies in
 * the given source folders, plus a description of the top sites.
 */
async function sampledAllocations(fn: () => void, folders: string[]): Promise<{ bytes: number; sites: string[] }> {
  const s = new Session();
  s.connect();
  try {
    await s.post('HeapProfiler.enable');
    await s.post('HeapProfiler.startSampling', { samplingInterval: 64, includeObjectsCollectedByMajorGC: true, includeObjectsCollectedByMinorGC: true });
    fn();
    const { profile } = (await s.post('HeapProfiler.stopSampling')) as unknown as { profile: { head: ProfileNode } };
    let bytes = 0;
    const sites: string[] = [];
    const walk = (n: ProfileNode): void => {
      const url = n.callFrame.url.replace(/\\/g, '/');
      if (n.selfSize > 0 && folders.some((f) => url.includes(f))) {
        bytes += n.selfSize;
        sites.push(`${n.selfSize} B in ${n.callFrame.functionName} ${url.split('/').slice(-2).join('/')}:${n.callFrame.lineNumber + 1}`);
      }
      n.children.forEach(walk);
    };
    walk(profile.head);
    return { bytes, sites };
  } finally {
    await s.post('HeapProfiler.disable');
    s.disconnect();
  }
}

describe('performance', () => {
  it('update() for the 19-part rig: mean < 0.05 ms', () => {
    const sys = createSensorSystem(F.RIG);
    const ins = inputs();
    for (let i = 0; i < 20000; i++) sys.update(ins[i % 3]!);
    const N = 50000;
    const t0 = performance.now();
    for (let i = 0; i < N; i++) sys.update(ins[i % 3]!);
    const meanMs = (performance.now() - t0) / N;
    console.log(`[sensors] update mean ${(meanMs * 1000).toFixed(2)} µs over ${N} calls`);
    expect(meanMs).toBeLessThan(0.05);
  });

  it('update() allocates nothing in sensor / math code after warm-up (sampling heap profiler)', async () => {
    const sys = createSensorSystem(F.RIG);
    const ins = inputs();
    for (let i = 0; i < 20000; i++) sys.update(ins[i % 3]!);
    const N = 100000;
    const r = await sampledAllocations(() => {
      for (let i = 0; i < N; i++) sys.update(ins[i % 3]!);
    }, ['/src/sensors/', '/src/core/math']);
    console.log(`[sensors] sampled heap allocation in sensor/math code: ${r.bytes} B over ${N} updates (${(r.bytes / N).toFixed(3)} B/update)`);
    if (r.bytes > 0) console.log(r.sites.slice(0, 10).join('\n'));
    // A single boxed double (>= 12 B) per call would sample >= 1.2 MB here. Under
    // vitest a sub-byte-per-call residue is attributed to module-level frames of the
    // transformed modules (vite-node's import getters / tier-up bookkeeping, not per-call
    // objects); in plain Node ESM the same measurement gives 0 bytes.
    expect(r.bytes / N).toBeLessThan(1);
  });

  it('reset() and many updates keep the frame object identity and array buffers', () => {
    const sys = createSensorSystem(F.RIG);
    const f = sys.frame;
    const grab = (): unknown[] => [f.com, f.supportPolygon, f.partContact, f.footL.position, f.footR.groundNormal, f.states, f.timeToImpact];
    const before = grab();
    const ins = inputs();
    for (let i = 0; i < 1000; i++) {
      sys.update(ins[i % 3]!);
      if (i % 100 === 0) sys.reset();
    }
    expect(sys.frame).toBe(f);
    const after = grab();
    for (let i = 0; i < before.length; i++) expect(after[i]).toBe(before[i]);
  });
});
