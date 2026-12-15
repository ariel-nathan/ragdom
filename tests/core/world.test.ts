import { describe, expect, it } from 'vitest';
import { POSE_STRIDE, STATE_STRIDE } from '../../src/core/types.js';
import { qAxisAngle, qRotate } from '../../src/core/math.js';
import { loadJolt } from '../../src/backend/jolt/index.js';
import { DEFAULT_VELOCITY_ITERATIONS, type QueryHit } from '../../src/backend/types.js';
import { createWorldWith } from '../../src/world/createWorld.js';
import { createWorld as createRealWorld } from '../../src/world/index.js';
import { defineBehaviour, limp, type BehaviourStatus } from '../../src/behaviours/index.js';
import { createStubBehaviourStack, createStubRng, createStubSensorSystem, type StubBehaviourStack } from '../../src/world/stubs.js';
import type { Character, World } from '../../src/world/types.js';

const deps = { createSensorSystem: createStubSensorSystem, createBehaviourStack: createStubBehaviourStack, createRng: createStubRng };
const createWorld = createWorldWith(deps);

async function groundWorld(seed = 1): Promise<World> {
  const w = await createWorld({ seed });
  w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [50, 1, 50] }, position: [0, -1, 0], friction: 1 });
  return w;
}
function pose(w: World, body: number): Float32Array {
  const k = w.bodyViews.findIndex((v) => v.body === body);
  return w.readPoses().slice(k * POSE_STRIDE, (k + 1) * POSE_STRIDE);
}

describe('world', () => {
  it('spawns at a position and heading: heading 90 deg faces +X', async () => {
    const w = await groundWorld();
    const c = w.spawnCharacter({ position: [1, 0, 2], heading: Math.PI / 2 });
    w.step();
    const p = pose(w, c.bodies[c.rig.pelvis]!);
    const fwd = qRotate(Array.from(p.subarray(3, 7)), qRotate([-c.rig.partRestRotation[0]!, -c.rig.partRestRotation[1]!, -c.rig.partRestRotation[2]!, c.rig.partRestRotation[3]!], [0, 0, 1]));
    expect(fwd[0]).toBeGreaterThan(0.99);
    expect(p[0]).toBeCloseTo(1 + c.rig.partRestPosition[2]!, 2);
    expect(p[2]).toBeCloseTo(2 - c.rig.partRestPosition[0]!, 2);
    // sensors got the states (read at the start of the step, i.e. the spawn pose)
    expect(c.sensors.states[c.rig.pelvis * STATE_STRIDE + 1]).toBeCloseTo(c.rig.partRestPosition[c.rig.pelvis * 3 + 1]! + 0.002, 4);
    expect(c.sensors.com[1]).toBeGreaterThan(0.8);
    expect(c.sensors.com[1]).toBeLessThan(1.1);
    w.dispose();
  });

  it('bodyViews / readPoses / partOf / raycast / timings', async () => {
    const w = await groundWorld();
    const v0 = w.bodiesVersion;
    const c = w.spawnCharacter();
    const box = w.addProp({ name: 'box', shape: { kind: 'box', halfExtents: [0.2, 0.2, 0.2] }, mass: 5, position: [3, 0.2, 0] });
    expect(w.bodiesVersion).toBeGreaterThan(v0);
    const views = w.bodyViews;
    expect(views.length).toBe(c.rig.partCount + 2); // 21 parts
    expect(views[0]!.role).toBe('character');
    expect(views[0]!.character).toBe(c.id);
    expect(views.some((v) => v.body === box && v.role === 'prop' && v.mass === 5)).toBe(true);
    expect(w.readPoses().length).toBe(views.length * POSE_STRIDE);
    expect(w.partOf(c.bodies[5]!)).toEqual({ character: c, part: 5 });
    expect(w.partOf(box)).toBeNull();
    const hit: QueryHit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 0, 0] };
    expect(w.raycast([0, 3, 0], [0, -1, 0], 10, hit)).toBe(true);
    expect(w.partOf(hit.body)?.part).toBe(c.rig.head);
    expect(w.raycast([0, 3, 0], [0, -1, 0], 10, hit, { excludeGroup: 0 })).toBe(true); // characters get groups 0, 1, ...
    expect(hit.point[1]).toBeCloseTo(0, 3);
    w.step();
    expect(w.timings.total).toBeGreaterThan(0);
    expect(w.timings.physics).toBeLessThanOrEqual(w.timings.total);
    expect(w.time).toBeCloseTo(1 / 60, 9);
    expect(w.stepCount).toBe(1);
    w.removeBody(box);
    expect(w.bodyViews.length).toBe(c.rig.partCount + 1);
    expect(() => w.removeBody(c.bodies[0]!)).toThrow(/character/);
    w.dispose();
  });

  it('two characters collide with each other (contacts mapped to parts, self = 0)', async () => {
    const w = await groundWorld();
    const a = w.spawnCharacter({ position: [0, 0, 0] });
    const b = w.spawnCharacter({ position: [0, 0, 0.6], heading: Math.PI });
    expect(w.characters.length).toBe(2);
    a.applyImpulse('spine_upper', [0, 0, 40]);
    let cross = 0;
    for (let i = 0; i < 60; i++) {
      w.step();
      const bc = w.backend.contacts;
      for (let k = 0; k < bc.count; k++) {
        const pa = w.partOf(bc.bodyA[k]!), pb = w.partOf(bc.bodyB[k]!);
        if (pa && pb && pa.character !== pb.character) cross++;
      }
    }
    expect(cross).toBeGreaterThan(0);
    // B's contact list (what its sensors got) marks them as not-self, normals unit length
    w.step();
    const pc = (b as unknown as { contacts: { count: number; self: Uint8Array; data: Float32Array } }).contacts;
    let nonSelf = 0;
    for (let k = 0; k < pc.count; k++) {
      expect(Math.hypot(pc.data[k * 9 + 3]!, pc.data[k * 9 + 4]!, pc.data[k * 9 + 5]!)).toBeCloseTo(1, 3);
      if (pc.self[k] === 0) nonSelf++;
    }
    expect(nonSelf).toBeGreaterThan(0);
    w.dispose();
  });

  it('reset restores the rest pose with zero velocity', async () => {
    const w = await groundWorld();
    const c = w.spawnCharacter({ position: [0, 0, 0] });
    const stack = c.behaviours as StubBehaviourStack;
    w.step();
    const rest = w.readPoses().slice(0, c.rig.partCount * POSE_STRIDE);
    stack.frame.tone.fill(0);
    c.applyImpulse('head', [0, 0, 30]);
    for (let i = 0; i < 90; i++) w.step();
    c.reset();
    expect(stack.updates).toBe(0);
    w.step();
    const after = w.readPoses().slice(0, c.rig.partCount * POSE_STRIDE);
    for (let i = 0; i < after.length; i++) expect(Math.abs(after[i]! - rest[i]!)).toBeLessThan(2e-3);
    for (let p = 0; p < c.rig.partCount; p++) {
      const s = c.sensors.states;
      expect(Math.hypot(s[p * STATE_STRIDE + 7]!, s[p * STATE_STRIDE + 8]!, s[p * STATE_STRIDE + 9]!)).toBeLessThan(0.2);
    }
    // reset to a new place
    c.reset([5, 0, 0], Math.PI);
    w.step();
    expect(pose(w, c.bodies[c.rig.pelvis]!)[0]).toBeCloseTo(5, 1);
    w.dispose();
  });

  it('is deterministic: same seed, same inputs -> bit-identical poses after 300 steps', async () => {
    async function sim(): Promise<Float32Array> {
      const w = await groundWorld(7);
      const a = w.spawnCharacter({ position: [0, 0, 0] });
      w.spawnCharacter({ position: [0.5, 0, 0.8], heading: 2 });
      (a.behaviours as StubBehaviourStack).frame.tone.fill(0.3);
      for (let i = 0; i < 300; i++) {
        if (i === 20) a.applyImpulse('head', [10, 0, 50]);
        if (i === 100) a.applyImpulse('hand_l', [0, 20, 0]);
        w.step();
      }
      const out = w.readPoses().slice();
      w.dispose();
      return out;
    }
    const x = await sim();
    const y = await sim();
    expect(Buffer.from(x.buffer).equals(Buffer.from(y.buffer))).toBe(true);
  });

  it('pinning, diagnostics, quality boost, removeCharacter', async () => {
    const w = await groundWorld();
    const c: Character = w.spawnCharacter({ position: [0, 0.4, 0] });
    c.setPinned('pelvis', true);
    const y0 = pose(w, c.bodies[0]!)[1]!;
    for (let i = 0; i < 30; i++) w.step();
    expect(pose(w, c.bodies[0]!)[1]).toBeCloseTo(y0, 4);
    const d = c.diagnostics();
    expect(d.hasNaN).toBe(false);
    expect(d.maxJointSeparation).toBeLessThan(0.01);
    expect(d.maxLimitViolationDeg).toBeLessThan(1);
    expect(d.maxPoseErrorDeg).toBeLessThan(5);
    c.applyImpulse('hand_l', [0, 0, 20]); // dv 40 m/s: severe boost
    w.step();
    expect(w.backend.lastSubsteps).toBe(16);
    expect(() => c.applyImpulse('tail', [0, 0, 1])).toThrow(/tail/);
    c.setPinned('pelvis', false);
    w.removeCharacter(c);
    expect(w.characters.length).toBe(0);
    expect(w.bodyViews.length).toBe(1);
    w.step();
    w.dispose();
  });

  it('dispose frees everything: no throws, no heap growth over repeated worlds', async () => {
    const J = (await loadJolt()) as unknown as { HEAP8: Int8Array };
    const cycle = async (): Promise<void> => {
      const w = await groundWorld();
      w.spawnCharacter();
      w.spawnCharacter({ position: [2, 0, 0] });
      for (let i = 0; i < 20; i++) w.step();
      w.dispose();
      w.dispose(); // idempotent
      expect(() => w.step()).toThrow(/dispose/);
    };
    for (let i = 0; i < 3; i++) await cycle();
    const heap = J.HEAP8.buffer.byteLength;
    for (let i = 0; i < 10; i++) await cycle();
    expect(J.HEAP8.buffer.byteLength).toBe(heap);
  });
});

describe('world: moving ground for the sensors', () => {
  it('a character standing on a kinematic platform moving at 1 m/s reads groundVelocity (1,0,0), the platform as ground body, positive stability margin', async () => {
    const { createSensorSystem } = await import('../../src/sensors/index.js');
    const cw = createWorldWith({ createSensorSystem, createBehaviourStack: createStubBehaviourStack, createRng: createStubRng });
    const w = await cw({ allowSleep: false });
    const plat = w.addProp({ name: 'platform', shape: { kind: 'box', halfExtents: [20, 0.05, 3] }, position: [0, -0.05, 0], mass: 100, kinematic: true, friction: 1 });
    const c = w.spawnCharacter({ position: [0, 0, 0] });
    const s = c.behaviours as StubBehaviourStack;
    s.frame.tone.fill(1);
    s.frame.torqueScale.fill(1);
    // everything already moving at 1 m/s (no acceleration: the stub stack only holds the rest pose)
    for (let i = 0; i < c.bodies.length; i++) w.backend.setBodyVelocity(c.bodies[i]!, [1, 0, 0], [0, 0, 0]);
    let x = 0;
    for (let i = 0; i < 30; i++) {
      x += 1 / 60;
      w.moveProp(plat, [x, -0.05, 0], [0, 0, 0, 1]);
      w.step();
    }
    const margins: number[] = [];
    for (let i = 0; i < 30; i++) {
      x += 1 / 60;
      w.moveProp(plat, [x, -0.05, 0], [0, 0, 0, 1]);
      w.step();
      margins.push(c.sensors.stabilityMargin);
    }
    const gv = c.sensors.groundVelocity!;
    expect(gv[0]).toBeCloseTo(1, 1);
    expect(Math.abs(gv[1]!)).toBeLessThan(0.05);
    expect(Math.abs(gv[2]!)).toBeLessThan(0.05);
    expect(c.sensors.footL.groundBody).toBe(plat);
    expect(c.sensors.footR.groundBody).toBe(plat);
    expect(Math.min(...margins)).toBeGreaterThan(0);
    w.dispose();
  });
});

describe('world: foot load from ankle reactions (Jolt has no contact impulses)', () => {
  async function stand(push: [number, number, number]) {
    const { createSensorSystem } = await import('../../src/sensors/index.js');
    const cw = createWorldWith({ createSensorSystem, createBehaviourStack: createStubBehaviourStack, createRng: createStubRng });
    const w = await cw({ allowSleep: false });
    w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [50, 1, 50] }, position: [0, -1, 0], friction: 1 });
    const c = w.spawnCharacter();
    const s = c.behaviours as StubBehaviourStack;
    s.frame.tone.fill(1.5);
    s.frame.torqueScale.fill(1);
    const fe = (c as unknown as { footLoad: { impulse: Float64Array; cop: Float64Array; valid: Uint8Array } }).footLoad;
    let sum = 0, load = 0, copX = 0, copZ = 0, n = 0;
    for (let i = 0; i < 180; i++) {
      if (i >= 30) w.backend.addForce(c.bodies[c.rig.pelvis]!, push);
      w.step();
      if (i < 120) continue;
      const l = fe.valid[0] ? fe.impulse[1]! : 0, r = fe.valid[1] ? fe.impulse[4]! : 0;
      sum += (l + r) * 60;
      load += c.sensors.footL.load;
      copX += (l * fe.cop[0]! + r * fe.cop[3]!) / (l + r) - c.sensors.com[0]!;
      copZ += (l * fe.cop[2]! + r * fe.cop[5]!) / (l + r) - c.sensors.com[2]!;
      n++;
    }
    const out = { sum: sum / n, weight: c.rig.totalMass * 9.81, load: load / n, copX: copX / n, copZ: copZ / n };
    w.dispose();
    return out;
  }

  it('standing: the feet carry M*g, the net CoP is under the COM, the split is near even; a sideways push shifts the load', async () => {
    const a = await stand([0, 0, 0]);
    expect(Math.abs(a.sum - a.weight) / a.weight).toBeLessThan(0.01);
    expect(Math.abs(a.copX)).toBeLessThan(0.01);
    expect(Math.abs(a.copZ)).toBeLessThan(0.01);
    expect(a.load).toBeGreaterThan(0.35);
    expect(a.load).toBeLessThan(0.65);
    const l = await stand([15, 0, 0]); // +X = the character's left
    const r = await stand([-15, 0, 0]);
    expect(l.load).toBeGreaterThan(a.load + 0.05);
    expect(r.load).toBeLessThan(a.load - 0.05);
    // forward push: the net CoP moves ahead of the COM
    const f = await stand([0, 0, 20]);
    expect(f.copZ).toBeGreaterThan(0.01);
  });
});

describe('world: assist statistics and joint torque telemetry', () => {
  async function standing(opts: { substeps?: number; airborne?: boolean } = {}) {
    const w = await createWorld({ allowSleep: false, quality: { enabled: false }, ...(opts.substeps ? { substeps: opts.substeps } : {}) });
    w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [50, 1, 50] }, position: [0, -1, 0], friction: 1 });
    const c = w.spawnCharacter({ position: [0, opts.airborne ? 3 : 0, 0] });
    const s = c.behaviours as StubBehaviourStack;
    s.frame.tone.fill(opts.airborne ? 0 : 1);
    s.frame.torqueScale.fill(opts.airborne ? 0 : 1);
    return { w, c, s };
  }

  it('internal torque pair -> net 0; lone M*g force -> net M*g; force couple -> net force 0, net torque = arm x F', async () => {
    const { w, c, s } = await standing();
    const a = s.frame.assists;
    const thigh = c.rig.partIndex('thigh_l');
    w.step();
    a.clear();
    a.addTorque(thigh, [30, -10, 5]);
    a.addTorque(c.rig.pelvis, [-30, 10, -5]);
    w.step();
    const st = c.assistStats!;
    expect(st.torque).toBeCloseTo(2 * Math.hypot(30, 10, 5), 4);
    expect(st.netTorque).toBeLessThan(1e-4);
    expect(st.netForce).toBeLessThan(1e-4);
    expect(c.diagnostics().assistNetTorque).toBeLessThan(1e-4);

    const Mg = c.rig.totalMass * 9.81;
    a.clear();
    a.addForce(c.rig.pelvis, [0, Mg, 0]);
    w.step();
    expect(st.netForce).toBeCloseTo(Mg, 3);
    expect(st.force).toBeCloseTo(Mg, 3);

    // couple: +F and -F on the chest, 0.2 m apart along x -> torque 0.2 * F about z
    const chest = c.rig.partIndex('spine_upper');
    const x = c.sensors.states[chest * STATE_STRIDE]!, y = c.sensors.states[chest * STATE_STRIDE + 1]!, z = c.sensors.states[chest * STATE_STRIDE + 2]!;
    a.clear();
    a.addForce(chest, [0, 50, 0], [x + 0.1, y, z]);
    a.addForce(chest, [0, -50, 0], [x - 0.1, y, z]);
    w.step();
    expect(st.netForce).toBeLessThan(1e-4);
    expect(st.netTorque).toBeCloseTo(0.2 * 50, 4);
    expect(st.force).toBeCloseTo(100, 4);
    a.clear();
    w.step();
    expect(st.force).toBe(0);
    expect(st.netForce).toBe(0);
    w.dispose();
  });

  it('a force / torque requested for one step delivers F*dt / tau*dt of impulse at 2, 4, 8 substeps and under a boost', async () => {
    const results: string[] = [];
    for (const [substeps, boost] of [[2, 0], [4, 0], [8, 0], [2, 8]] as const) {
      const { w, c, s } = await standing({ substeps, airborne: true });
      const rig = c.rig;
      const st = new Float32Array(rig.partCount * STATE_STRIDE);
      const I = rig.partInertiaDiag!;
      const momenta = (): number[] => {
        w.backend.readStates(c.bodies, st);
        let px = 0, ly = 0, cx = 0, cz = 0;
        for (let k = 0; k < rig.partCount; k++) { cx += rig.partMass[k]! * st[k * STATE_STRIDE]!; cz += rig.partMass[k]! * st[k * STATE_STRIDE + 2]!; }
        cx /= rig.totalMass; cz /= rig.totalMass;
        for (let k = 0; k < rig.partCount; k++) {
          const o = k * STATE_STRIDE, m = rig.partMass[k]!;
          px += m * st[o + 7]!;
          // L_y about the COM: m (r x v)_y + (R I R^T w)_y
          const rx = st[o]! - cx, rz = st[o + 2]! - cz;
          ly += m * (rz * st[o + 7]! - rx * st[o + 9]!);
          const q = [st[o + 3]!, st[o + 4]!, st[o + 5]!, st[o + 6]!];
          const wl = qRotate([-q[0]!, -q[1]!, -q[2]!, q[3]!], [st[o + 10]!, st[o + 11]!, st[o + 12]!]);
          const Lw = qRotate(q, [I[3 * k]! * wl[0]!, I[3 * k + 1]! * wl[1]!, I[3 * k + 2]! * wl[2]!]);
          ly += Lw[1]!;
        }
        return [px, ly];
      };
      w.step();
      const [p0, l0] = momenta();
      s.frame.assists.clear();
      s.frame.assists.addForce(rig.pelvis, [120, 0, 0]);
      s.frame.assists.addTorque(rig.pelvis, [0, 15, 0]);
      if (boost) w.backend.boostSubsteps(boost, 1);
      w.step();
      expect(w.backend.lastSubsteps).toBe(boost || substeps);
      const [p1, l1] = momenta();
      results.push(`${substeps}/${boost}: dPx ${(p1! - p0!).toFixed(4)} dLy ${(l1! - l0!).toFixed(4)}`);
      expect(p1! - p0!).toBeCloseTo(120 / 60, 2);
      expect(l1! - l0!).toBeCloseTo(15 / 60, 2);
      w.dispose();
    }
  });

  it('joint torque telemetry: hip torque under load, saturation flag when the drive is at its max torque', async () => {
    const { w, c, s } = await standing();
    for (let i = 0; i < 60; i++) w.step();
    const out = new Float32Array(c.rig.jointCount * 4);
    expect(c.readJointTorques!(out)).toBe(true);
    const knee = c.rig.jointIndex('knee_l');
    expect(Number.isFinite(out[4 * knee]!)).toBe(true);
    // limit the drive to 5 % of its peak torque and bend the knee target: it must saturate
    s.frame.torqueScale.fill(0.05);
    const q = qAxisAngle([1, 0, 0], 60 * Math.PI / 180);
    s.frame.pose.set(q, 4 * knee);
    for (let i = 0; i < 5; i++) w.step();
    c.readJointTorques!(out);
    expect(out[4 * knee + 3]).toBe(1);
    const mag = Math.hypot(out[4 * knee]!, out[4 * knee + 1]!, out[4 * knee + 2]!);
    expect(mag).toBeCloseTo(0.05 * c.rig.jointMaxTorque[knee]!, 0);
    w.dispose();
  });
});

describe('world: behaviour substep request (ControlFrame.minSubsteps)', () => {
  const frameOf = (c: Character): StubBehaviourStack['frame'] => (c.behaviours as StubBehaviourStack).frame;

  it('stub behaviours: the step uses max(base, request); 0 / below base = base; reported in timings', async () => {
    const w = await groundWorld();
    const c = w.spawnCharacter({ position: [0, 0.95, 0] });
    w.step();
    expect(w.backend.lastSubsteps).toBe(2);
    expect(w.timings.substeps).toBe(2);
    expect(w.timings.requestedSubsteps).toBe(0);
    frameOf(c).minSubsteps = 3;
    const seen: number[] = [];
    for (let i = 0; i < 5; i++) {
      w.step();
      seen.push(w.backend.lastSubsteps);
      expect(w.timings.substeps).toBe(3);
      expect(w.timings.requestedSubsteps).toBe(3);
    }
    expect(seen).toEqual([3, 3, 3, 3, 3]);
    frameOf(c).minSubsteps = 1;
    w.step();
    expect(w.backend.lastSubsteps).toBe(2);
    expect(w.timings.requestedSubsteps).toBe(1);
    frameOf(c).minSubsteps = 0;
    w.step();
    expect(w.backend.lastSubsteps).toBe(2);
    expect(w.timings.requestedSubsteps).toBe(0);
    w.dispose();
  });

  it('stub behaviours: two characters -> the larger request; impact boosts apply on top as a max (not a product)', async () => {
    const w = await groundWorld();
    const a = w.spawnCharacter({ position: [0, 0.95, 0] });
    const b = w.spawnCharacter({ position: [2, 0.95, 0] });
    frameOf(a).minSubsteps = 3;
    frameOf(b).minSubsteps = 5;
    w.step();
    expect(w.backend.lastSubsteps).toBe(5);
    expect(w.timings.requestedSubsteps).toBe(5);
    frameOf(b).minSubsteps = 0;
    w.step();
    expect(w.backend.lastSubsteps).toBe(3);
    a.applyImpulse('hand_l', [0, 0, 20]); // severe boost: 16
    w.step();
    expect(w.backend.lastSubsteps).toBe(16);
    expect(w.timings.substeps).toBe(16);
    frameOf(a).minSubsteps = 20;
    w.step(); // severe boost still active (severeFrames), request larger
    expect(w.backend.lastSubsteps).toBe(20);
    w.dispose();
  });

  it('stub behaviours: velocity-iteration request -> max(base DEFAULT_VELOCITY_ITERATIONS = 40, requests) for the next step, reported in timings', async () => {
    expect(DEFAULT_VELOCITY_ITERATIONS).toBe(40);
    const w = await groundWorld();
    const a = w.spawnCharacter({ position: [0, 0.95, 0] });
    const b = w.spawnCharacter({ position: [2, 0.95, 0] });
    w.step();
    expect(w.timings.velocityIterations).toBe(40); // the default, with no request
    expect(w.timings.requestedVelocityIterations).toBe(0);
    frameOf(a).minVelocityIterations = 50;
    frameOf(b).minVelocityIterations = 60;
    w.step();
    expect(w.backend.lastVelocityIterations).toBe(60);
    expect(w.timings.velocityIterations).toBe(60);
    expect(w.timings.requestedVelocityIterations).toBe(60);
    frameOf(b).minVelocityIterations = 0;
    w.step();
    expect(w.timings.velocityIterations).toBe(50);
    frameOf(a).minVelocityIterations = 20; // below the default: no effect, but reported as requested
    w.step();
    expect(w.timings.velocityIterations).toBe(40);
    expect(w.timings.requestedVelocityIterations).toBe(20);
    frameOf(a).minVelocityIterations = 0;
    w.step();
    expect(w.timings.velocityIterations).toBe(40);
    w.dispose();
  });

  it('stub behaviours: honoured with the quality policy disabled; base set via WorldOptions.substeps', async () => {
    const w = await createWorld({ seed: 1, substeps: 4, quality: { enabled: false } });
    w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [50, 1, 50] }, position: [0, -1, 0], friction: 1 });
    const c = w.spawnCharacter({ position: [0, 0.95, 0] });
    frameOf(c).minSubsteps = 3;
    w.step();
    expect(w.backend.lastSubsteps).toBe(4); // below base
    frameOf(c).minSubsteps = 6;
    w.step();
    expect(w.backend.lastSubsteps).toBe(6);
    w.dispose();
  });

  it('real physics and behaviour stack: a behaviour requesting 3 gives 3 substeps while active, base after removal; two characters give the max', async () => {
    const request = (n: number) => defineBehaviour({
      id: `test.substeps${n}`,
      doc: 'test: requests substeps',
      params: {},
      create() {
        return {
          update(ctx): BehaviourStatus {
            ctx.out.minSubsteps = n;
            return 'running';
          },
        };
      },
    });
    const w = await createRealWorld({ seed: 1 });
    w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [50, 1, 50] }, position: [0, -1, 0], friction: 1 });
    const a = w.spawnCharacter({ position: [0, 0.95, 0] });
    a.setPinned('pelvis', true);
    for (let i = 0; i < 30; i++) w.step(); // settle: no impact boosts in the checks below
    expect(w.backend.lastSubsteps).toBe(2);
    const h = a.behaviours.start(request(3), {}, { fadeIn: 0, fadeOut: 0 });
    const seen: number[] = [];
    for (let i = 0; i < 20; i++) {
      w.step();
      seen.push(w.backend.lastSubsteps);
    }
    expect(seen.every((s) => s === 3)).toBe(true);
    expect(w.timings.substeps).toBe(3);
    expect(w.timings.requestedSubsteps).toBe(3);
    h.stop();
    w.step(); // removed during this update: no request
    w.step();
    expect(a.behaviours.layers.length).toBe(0);
    expect(w.backend.lastSubsteps).toBe(2);
    expect(w.timings.requestedSubsteps).toBe(0);

    const b = w.spawnCharacter({ position: [2, 0.95, 0] });
    b.setPinned('pelvis', true);
    for (let i = 0; i < 30; i++) w.step();
    expect(w.backend.lastSubsteps).toBe(2);
    a.behaviours.start(request(3), {}, { fadeIn: 0 });
    b.behaviours.start(request(5), {}, { fadeIn: 0 });
    for (let i = 0; i < 10; i++) {
      w.step();
      expect(w.backend.lastSubsteps).toBe(5);
    }
    w.dispose();
  });
});

describe('world: sleep policy (only limp characters sleep) and wake on command change', () => {
  it('a toned statue never sleeps; a limp one comes to rest and sleeps; tone again wakes it and disallows sleep', async () => {
    const w = await groundWorld();
    const c = w.spawnCharacter({ position: [0, 0, 0] });
    const frame = (c.behaviours as StubBehaviourStack).frame;
    const awake = (): number => Array.from(c.bodies).filter((b) => w.backend.isActive(b)).length;
    for (let i = 0; i < 600; i++) {
      w.step();
      expect(awake()).toBe(c.bodies.length); // live muscles: never asleep (it slept after ~1 s before the policy)
    }
    frame.tone.fill(0); // limp: falls, comes to rest, may sleep
    let steps = 0;
    while (awake() > 0 && steps < 900) { w.step(); steps++; }
    expect(awake()).toBe(0);
    for (let i = 0; i < 30; i++) w.step();
    expect(awake()).toBe(0); // same command: keeps sleeping
    frame.pose[4 * c.rig.jointIndex('elbow_l') + 0] = 0.2; // changed command (motors still off): wakes, may sleep again
    w.step();
    expect(awake()).toBe(c.bodies.length);
    steps = 0;
    while (awake() > 0 && steps < 900) { w.step(); steps++; }
    expect(awake()).toBe(0);
    frame.tone.fill(0.5); // tone again: wakes, and stays awake
    w.step();
    expect(awake()).toBe(c.bodies.length);
    for (let i = 0; i < 300; i++) {
      w.step();
      expect(awake()).toBe(c.bodies.length);
    }
    w.dispose();
  });

  it('assists count as active: a limp character with an assist force does not sleep', async () => {
    const w = await groundWorld();
    const c = w.spawnCharacter({ position: [0, 0, 0] });
    const frame = (c.behaviours as StubBehaviourStack).frame;
    frame.tone.fill(0);
    for (let i = 0; i < 600; i++) w.step(); // collapsed and asleep
    expect(Array.from(c.bodies).some((b) => w.backend.isActive(b))).toBe(false);
    frame.assists.addForce(c.rig.partIndex('pelvis'), [0, 1e-3, 0]); // negligible force, applied every step
    for (let i = 0; i < 300; i++) {
      w.step();
      expect(Array.from(c.bodies).every((b) => w.backend.isActive(b))).toBe(true);
    }
    w.dispose();
  });
});

describe('world: foot load across a sleep onset', () => {
  it('a limp body coming to rest: no CoP spike in the step the engine puts it to sleep (velocities zeroed), statics after', async () => {
    const w = await createRealWorld({ seed: 1 });
    w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [50, 1, 50] }, position: [0, -1, 0], friction: 1 });
    const c = w.spawnCharacter({ position: [0, 0, 0], heading: 0.4 });
    c.behaviours.start(limp, {});
    const awake = (): number => Array.from(c.bodies).filter((b) => w.backend.isActive(b)).length;
    // A body about to sleep still micro-moves: its CoP / force estimate jitters step to step (up to ~3 cm /
    // ±4 % over the last 0.5 s, damped or not, depending on how it landed). So the onset step is checked
    // against that background: no spike beyond it. From the step after the onset the estimate is static.
    const PRE = 30;
    const jumps: number[] = [], forces: number[] = [];
    let onset = -1, onsetJump = 0, onsetForce = 0, maxStaticJump = 0, maxForceErr = 0;
    let prevX = 0, prevZ = 0;
    const Mg = c.rig.totalMass * 9.81;
    for (let i = 0; i < 900; i++) {
      const wasAwake = awake() > 0;
      w.step();
      const s = c.sensors;
      const jump = Math.hypot(s.cop![0]! - prevX, s.cop![2]! - prevZ);
      if (onset < 0 && wasAwake && awake() === 0) {
        onset = i;
        onsetJump = jump;
        onsetForce = s.groundForce!;
      } else if (onset < 0) {
        jumps.push(jump);
        forces.push(s.groundForce!);
      } else if (i >= onset + 2 && i <= onset + 10) {
        // at rest after the onset: the CoP does not move and the estimate is the statics
        maxStaticJump = Math.max(maxStaticJump, jump);
        maxForceErr = Math.max(maxForceErr, Math.abs(s.groundForce! - Mg) / Mg);
      }
      prevX = s.cop![0]!;
      prevZ = s.cop![2]!;
    }
    expect(onset).toBeGreaterThan(PRE); // it does fall asleep
    const bgJump = Math.max(...jumps.slice(-PRE)), bgF = forces.slice(-PRE);
    expect(onsetJump).toBeLessThan(Math.max(0.005, bgJump + 0.001));
    expect(onsetForce).toBeGreaterThan(Math.min(...bgF) - 0.005 * Mg);
    expect(onsetForce).toBeLessThan(Math.max(...bgF) + 0.005 * Mg);
    expect(maxStaticJump).toBeLessThan(1e-4);
    expect(maxForceErr).toBeLessThan(0.01);
    w.dispose();
  });

  it('a toned statue the engine is allowed to put to sleep: no CoP spike at the onset (the worst case: velocities zeroed under load)', async () => {
    const w = await createRealWorld({ seed: 1 });
    w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [50, 1, 50] }, position: [0, -1, 0], friction: 1 });
    const c = w.spawnCharacter({ position: [0, 0, 0], heading: 0.4 });
    w.step(); // the policy disallows sleep for a toned character; re-allow it underneath (applied again only when it goes limp)
    for (const b of c.bodies) w.backend.setAllowSleep!(b, true);
    const awake = (): number => Array.from(c.bodies).filter((b) => w.backend.isActive(b)).length;
    let onset = -1, maxOff = 0, minMargin = Infinity, maxForceErr = 0;
    const Mg = c.rig.totalMass * 9.81;
    for (let i = 0; i < 400; i++) {
      const wasAwake = awake() > 0;
      w.step();
      if (onset < 0 && wasAwake && awake() === 0) onset = i;
      if (onset >= 0 && i <= onset + 10) {
        const s = c.sensors;
        maxOff = Math.max(maxOff, Math.hypot(s.cop![0]! - s.com[0]!, s.cop![2]! - s.com[2]!));
        minMargin = Math.min(minMargin, s.copMargin!);
        maxForceErr = Math.max(maxForceErr, Math.abs(s.groundForce! - Mg) / Mg);
      }
    }
    expect(onset).toBeGreaterThan(0);
    expect(maxOff).toBeLessThan(0.01); // was 49 mm in the onset step before the fix
    expect(minMargin).toBeGreaterThan(0.02);
    expect(maxForceErr).toBeLessThan(0.01);
    w.dispose();
  });
});
