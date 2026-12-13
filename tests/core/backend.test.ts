import { describe, expect, it } from 'vitest';
import { createJoltBackend } from '../../src/backend/jolt/index.js';
import type { BodyDesc, PhysicsBackend, QueryHit } from '../../src/backend/types.js';
import { CONTACT_STRIDE } from '../../src/backend/types.js';
import { FIXED_DT, STATE_STRIDE } from '../../src/core/types.js';
import { DEG, qAngleBetween, qAxisAngle, qConj, qFromBasis, qMul, qNormalize, vCross, type Q4 } from '../../src/core/math.js';
import { swingTwistFrames } from '../../src/rig/limits.js';

const ground = (b: PhysicsBackend): number =>
  b.createBody({ name: 'ground', motion: 'static', layer: 'world', shape: { kind: 'box', halfExtents: [50, 1, 50] }, position: [0, -1, 0], rotation: [0, 0, 0, 1], friction: 1 });

const sphere = (over: Partial<BodyDesc> = {}): BodyDesc => ({
  name: 'sphere', motion: 'dynamic', layer: 'prop', shape: { kind: 'sphere', radius: 0.2 }, position: [0, 1, 0], rotation: [0, 0, 0, 1], mass: 1, ...over,
});

function state(b: PhysicsBackend, body: number): Float32Array {
  const out = new Float32Array(STATE_STRIDE);
  b.readStates(Int32Array.of(body), out);
  return out;
}
const run = (b: PhysicsBackend, n: number): void => {
  for (let i = 0; i < n; i++) b.step(FIXED_DT);
};
const newHit = (): QueryHit => ({ body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 0, 0] });

/** Deterministic pseudo random in [0,1). */
function rng(seed: number): () => number {
  let s = seed >>> 0;
  return () => {
    s = (s + 0x6d2b79f5) >>> 0;
    let t = s;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

describe('jolt backend: bodies', () => {
  it('creates, removes and reuses handles; reads states', async () => {
    const b = await createJoltBackend();
    const h0 = b.createBody(sphere({ name: 'a' }));
    const h1 = b.createBody(sphere({ name: 'b', position: [1, 1, 0] }));
    const h2 = b.createBody(sphere({ name: 'c', position: [2, 1, 0] }));
    expect([h0, h1, h2]).toEqual([0, 1, 2]);
    b.removeBody(h1);
    const h3 = b.createBody(sphere({ name: 'd', position: [3, 1, 0] }));
    expect(h3).toBe(h1);
    const s = state(b, h3);
    expect(s[0]).toBeCloseTo(3, 5);
    expect(s[6]).toBeCloseTo(1, 5);
    b.step(FIXED_DT);
    expect(state(b, h3)[8]).toBeLessThan(0); // falling
    b.dispose();
    b.dispose(); // safe twice
    expect(() => b.step(FIXED_DT)).toThrow();
  });

  it('pair collision filter: same group collides unless disabled; different groups always collide', async () => {
    const drop = async (sameGroup: boolean, disable: boolean): Promise<number> => {
      const b = await createJoltBackend();
      const base = b.createBody(sphere({ name: 'base', motion: 'kinematic', group: 3, position: [0, 1, 0] }));
      const top = b.createBody(sphere({ name: 'top', group: sameGroup ? 3 : 4, position: [0, 1.6, 0] }));
      if (disable) b.setPairCollision(base, top, false);
      run(b, 60);
      const y = state(b, top)[1]!;
      b.dispose();
      return y;
    };
    expect(await drop(true, false)).toBeGreaterThan(1.3); // rests on the base sphere (centre ~1.4)
    expect(await drop(true, true)).toBeLessThan(0.8); // falls through
    expect(await drop(false, false)).toBeGreaterThan(1.3);
    const b = await createJoltBackend();
    const x = b.createBody(sphere({ group: 1 }));
    const y = b.createBody(sphere({ group: 2 }));
    expect(() => b.setPairCollision(x, y, false)).toThrow(/same group/);
    b.dispose();
  });

  it('supports every shape kind (static mesh / heightField, dynamic hull)', async () => {
    const b = await createJoltBackend();
    b.createBody({
      name: 'mesh', motion: 'static', layer: 'world', position: [0, 0, 0], rotation: [0, 0, 0, 1],
      shape: { kind: 'mesh', vertices: Float32Array.of(-5, 0, -5, 5, 0, -5, 5, 0, 5, -5, 0, 5), indices: Uint32Array.of(0, 2, 1, 0, 3, 2) },
    });
    const n = 9;
    b.createBody({
      name: 'hf', motion: 'static', layer: 'world', position: [20, 0, 0], rotation: [0, 0, 0, 1],
      shape: { kind: 'heightField', samples: n, size: 8, heights: new Float32Array(n * n).fill(0.5) },
    });
    const hull = b.createBody({
      name: 'hull', motion: 'dynamic', layer: 'prop', mass: 2, position: [0, 1, 0], rotation: [0, 0, 0, 1],
      shape: { kind: 'convexHull', points: Float32Array.of(-0.2, -0.2, -0.2, 0.2, -0.2, -0.2, 0.2, 0.2, -0.2, -0.2, 0.2, -0.2, -0.2, -0.2, 0.2, 0.2, -0.2, 0.2, 0.2, 0.2, 0.2, -0.2, 0.2, 0.2) },
    });
    const cap = b.createBody({ name: 'cap', motion: 'dynamic', layer: 'prop', mass: 1, position: [20, 2, 0], rotation: [0, 0, 0, 1], shape: { kind: 'capsule', halfHeight: 0.2, radius: 0.1 } });
    run(b, 120);
    expect(state(b, hull)[1]).toBeCloseTo(0.2, 1); // rests on the mesh
    expect(state(b, cap)[1]).toBeCloseTo(0.5 + 0.3, 1); // rests upright-ish or lying on the height field (>= 0.6)
    expect(() => b.createBody({ name: 'bad', motion: 'dynamic', layer: 'prop', mass: 1, position: [0, 0, 0], rotation: [0, 0, 0, 1], shape: { kind: 'mesh', vertices: new Float32Array(9), indices: Uint32Array.of(0, 1, 2) } })).toThrow(/static/);
    b.dispose();
  });
});

describe('jolt backend: joints', () => {
  /** Kinematic parent box + dynamic child capsule (weightless) joined at `anchor`. */
  async function chain(r1: Q4 = [0, 0, 0, 1], r2: Q4 = [0, 0, 0, 1]) {
    const b = await createJoltBackend();
    const parent = b.createBody({ name: 'p', motion: 'kinematic', layer: 'prop', shape: { kind: 'box', halfExtents: [0.1, 0.1, 0.1] }, position: [0, 2, 0], rotation: r1, group: 0 });
    const child = b.createBody({ name: 'c', motion: 'dynamic', layer: 'prop', shape: { kind: 'capsule', halfHeight: 0.15, radius: 0.05 }, position: [0, 1.65, 0], rotation: r2, mass: 1, group: 0, allowSleep: false });
    b.setPairCollision(parent, child, false);
    b.setGravityFactor(child, 0);
    return { b, parent, child };
  }

  it('swing-twist targets: child settles to the commanded relative rotation within 1 deg (random targets, arbitrary body frames)', async () => {
    const R = rng(7);
    const s1: [number, number] = [-70 * DEG, 30 * DEG];
    const s2: [number, number] = [-20 * DEG, 50 * DEG];
    const tw: [number, number] = [-40 * DEG, 25 * DEG];
    let worst = 0;
    for (let trial = 0; trial < 6; trial++) {
      const r1 = trial === 0 ? ([0, 0, 0, 1] as Q4) : qNormalize([R() - 0.5, R() - 0.5, R() - 0.5, R() - 0.5]);
      const r2 = trial === 0 ? ([0, 0, 0, 1] as Q4) : qNormalize([R() - 0.5, R() - 0.5, R() - 0.5, R() - 0.5]);
      const { b, parent, child } = await chain(r1, r2);
      const twist = [0, -1, 0], sw1 = [1, 0, 0], sw2 = vCross(sw1, twist);
      const pyramid = trial % 2 === 0;
      const j = b.createJoint({
        type: 'swingTwist', name: 'j', parent, child, anchor: [0, 1.85, 0], twistAxis: twist as [number, number, number], swing1Axis: sw1 as [number, number, number],
        swing2Axis: sw2, swing1Range: s1, swing2Range: s2, twistRange: tw, swingType: pyramid ? 'pyramid' : 'cone',
      });
      // A target inside the limits: built in the (centred) constraint frame, mapped back to world rotations.
      const f = swingTwistFrames(twist, sw1, sw2, s1, s2);
      const cs1 = qFromBasis(f.t1, vCross(f.p1, f.t1), f.p1);
      const cs2 = qFromBasis(f.t, vCross(f.p, f.t), f.p);
      const k = pyramid ? 0.8 : 0.55;
      const ay = (R() * 2 - 1) * f.halfPlane * k, az = (R() * 2 - 1) * f.halfNormal * k;
      const at = tw[0] + (tw[1] - tw[0]) * (0.1 + 0.8 * R());
      // pure swing with Jolt-style swing angles (2·atan(q.y/q.w), 2·atan(q.z/q.w)), then twist about X
      const swing = qNormalize([0, Math.tan(ay / 2), Math.tan(az / 2), 1]);
      const qcs = qMul(swing, qAxisAngle([1, 0, 0], at));
      const D = qMul(qMul(cs1, qcs), qConj(cs2)); // world rotation of the child on top of rest
      const target = qMul(qMul(qConj(r1), D), r2); // q = parent⁻¹·child
      b.setJointTargets(Int32Array.of(j), Float32Array.from(target));
      b.setJointDrives(Int32Array.of(j), Float32Array.of(60, 4, 1000));
      run(b, 180);
      const got = new Float32Array(4);
      b.readJointRotations(Int32Array.of(j), got);
      const err = qAngleBetween(Array.from(got), target) / DEG;
      worst = Math.max(worst, err);
      expect(b.jointSeparation(j)).toBeLessThan(0.005);
      b.dispose();
    }
    expect(worst).toBeLessThan(1);
  });

  it('hinge targets track and limits clamp', async () => {
    const { b, parent, child } = await chain();
    const j = b.createJoint({ type: 'hinge', name: 'h', parent, child, anchor: [0, 1.85, 0], axis: [1, 0, 0], range: [-0.2, 1.2] });
    b.setJointDrives(Int32Array.of(j), Float32Array.of(60, 4, 1000));
    const got = new Float32Array(4);
    for (const [cmd, expectAngle] of [[0.7, 0.7], [2.0, 1.2], [-1, -0.2]] as const) {
      b.setJointTargets(Int32Array.of(j), Float32Array.from(qAxisAngle([1, 0, 0], cmd)));
      run(b, 150);
      b.readJointRotations(Int32Array.of(j), got);
      const ang = 2 * Math.atan2(got[0]!, got[3]!);
      expect(Math.abs(ang - expectAngle) / DEG).toBeLessThan(1);
    }
    b.dispose();
  });

  it('drives on/off: motor holds against gravity, off goes limp; friction resists', async () => {
    const b = await createJoltBackend();
    const parent = b.createBody({ name: 'p', motion: 'static', layer: 'prop', shape: { kind: 'box', halfExtents: [0.1, 0.1, 0.1] }, position: [0, 2, 0], rotation: [0, 0, 0, 1], group: 0 });
    // child sticks out horizontally (+Z) so gravity creates a torque about X
    const child = b.createBody({ name: 'c', motion: 'dynamic', layer: 'prop', shape: { kind: 'capsule', halfHeight: 0.15, radius: 0.05 }, position: [0, 2, 0.3], rotation: qAxisAngle([1, 0, 0], Math.PI / 2), mass: 1, group: 0, allowSleep: false });
    b.setPairCollision(parent, child, false);
    const j = b.createJoint({ type: 'hinge', name: 'h', parent, child, anchor: [0, 2, 0.1], axis: [1, 0, 0], range: [-3, 3] });
    const ids = Int32Array.of(j);
    // relative rotation at rest = 90 deg about X (the child sticks out horizontally); hold it
    const rest = Float32Array.from(qAxisAngle([1, 0, 0], Math.PI / 2));
    const sag = (q: Float32Array): number => Math.abs(2 * Math.atan2(q[0]!, q[3]!) - Math.PI / 2) / DEG;
    b.setJointTargets(ids, rest);
    b.setJointDrives(ids, Float32Array.of(400, 10, 100));
    run(b, 120);
    const q = new Float32Array(4);
    b.readJointRotations(ids, q);
    expect(sag(q)).toBeLessThan(2); // ~ m g r / k = 1*9.81*0.2/400 rad = 0.28 deg
    b.setJointDrives(ids, Float32Array.of(0, 0, 0));
    let maxSag = 0;
    for (let i = 0; i < 60; i++) {
      b.step(FIXED_DT);
      b.readJointRotations(ids, q);
      maxSag = Math.max(maxSag, sag(q));
    }
    expect(maxSag).toBeGreaterThan(60); // motor off: swings down (pendulum)
    // torque limit: a 0.5 N·m motor cannot lift ~2 N·m of gravity torque
    b.setJointDrives(ids, Float32Array.of(400, 10, 0.5));
    run(b, 120);
    b.readJointRotations(ids, q);
    expect(sag(q)).toBeGreaterThan(30);
    // passive friction (motor off) slows the swing
    b.setJointDrives(ids, Float32Array.of(400, 10, 100));
    run(b, 120);
    expect(sag((b.readJointRotations(ids, q), q))).toBeLessThan(2);
    b.setJointDrives(ids, Float32Array.of(0, 0, 0));
    b.setJointFriction(j, 5); // > max gravity torque (~2 N·m): stays put
    run(b, 60);
    expect(sag((b.readJointRotations(ids, q), q))).toBeLessThan(3);
    b.dispose();
  });

  it('point / fixed attach to the world; reactions; break on maxForce', async () => {
    const b = await createJoltBackend();
    const box = b.createBody({ name: 'box', motion: 'dynamic', layer: 'prop', shape: { kind: 'box', halfExtents: [0.1, 0.1, 0.1] }, position: [0, 1, 0], rotation: [0, 0, 0, 1], mass: 2, allowSleep: false });
    const pj = b.createJoint({ type: 'point', name: 'pin', parent: -1, child: box, anchor: [0, 1.1, 0] });
    run(b, 60);
    expect(state(b, box)[1]).toBeCloseTo(1, 2);
    const react = new Float32Array(6);
    b.readJointReactions(Int32Array.of(pj), react);
    expect(react[1]! / (2 * 9.81 * FIXED_DT)).toBeCloseTo(1, 1); // holds the weight: impulse m g dt upward on the child
    expect(b.isJointBroken(pj)).toBe(false);
    b.removeJoint(pj);

    const fj = b.createJoint({ type: 'fixed', name: 'weld', parent: -1, child: box, anchor: [0, 1, 0], maxForce: 100 });
    b.applyAngularImpulse(box, [0, 0.01, 0]);
    run(b, 30);
    expect(b.isJointBroken(fj)).toBe(false);
    expect(state(b, box)[1]).toBeCloseTo(1, 2); // weight 19.6 N < 100 N
    b.applyImpulse(box, [0, -20, 0]); // 20 N·s in one step ~ 1200 N
    run(b, 2);
    expect(b.isJointBroken(fj)).toBe(true);
    run(b, 30);
    expect(state(b, box)[1]).toBeLessThan(0.9); // released: falls
    b.dispose();
  });
});

describe('jolt backend: contacts', () => {
  it('box resting on the ground appears every step (also once asleep), normal up, small depth', async () => {
    const b = await createJoltBackend();
    const g = ground(b);
    const box = b.createBody({ name: 'box', motion: 'dynamic', layer: 'prop', shape: { kind: 'box', halfExtents: [0.2, 0.1, 0.2] }, position: [0, 0.1, 0], rotation: [0, 0, 0, 1], mass: 3, reportContacts: true });
    let minCount = Infinity;
    let slept = false;
    for (let i = 0; i < 240; i++) {
      b.step(FIXED_DT);
      const c = b.contacts;
      let n = 0;
      for (let k = 0; k < c.count; k++) {
        expect(c.bodyA[k]).toBe(box);
        expect(c.bodyB[k]).toBe(g);
        const d = k * CONTACT_STRIDE;
        expect(c.data[d + 4]).toBeGreaterThan(0.99); // normal from ground (B) toward box (A)
        expect(c.data[d + 6]).toBeLessThan(0.02);
        expect(c.data[d + 8]).toBe(0);
        n++;
      }
      if (i > 5) minCount = Math.min(minCount, n);
      if (!b.isActive(box)) slept = true;
    }
    expect(slept).toBe(true);
    expect(minCount).toBeGreaterThanOrEqual(3);
    b.dispose();
  });

  it('regression: sleeping contacts are carried over once, not doubled (count asleep == count awake, no duplicates)', async () => {
    const b = await createJoltBackend();
    ground(b);
    const box = b.createBody({ name: 'box', motion: 'dynamic', layer: 'prop', shape: { kind: 'box', halfExtents: [0.2, 0.1, 0.2] }, position: [0, 0.1, 0], rotation: [0, 0, 0, 1], mass: 3, reportContacts: true });
    const awake: number[] = [];
    const asleep: number[] = [];
    let fellAsleepAt = -1;
    for (let i = 0; i < 300; i++) {
      b.step(FIXED_DT);
      const c = b.contacts;
      // no two records may describe the same contact point
      const keys = new Set<string>();
      for (let k = 0; k < c.count; k++) {
        const d = k * CONTACT_STRIDE;
        const key = `${c.bodyA[k]}-${c.bodyB[k]}-${c.data[d]!.toFixed(4)}-${c.data[d + 1]!.toFixed(4)}-${c.data[d + 2]!.toFixed(4)}`;
        expect(keys.has(key)).toBe(false);
        keys.add(key);
      }
      if (b.isActive(box)) {
        if (i > 10) awake.push(c.count);
      } else {
        if (fellAsleepAt < 0) fellAsleepAt = i;
        asleep.push(c.count);
      }
    }
    expect(fellAsleepAt).toBeGreaterThan(0);
    expect(asleep.length).toBeGreaterThan(30);
    const awakeMax = Math.max(...awake);
    // the step the pair falls asleep (Jolt still fires callbacks) and every later step: same count as awake
    expect(Math.max(...asleep)).toBeLessThanOrEqual(awakeMax);
    expect(Math.min(...asleep)).toBeGreaterThanOrEqual(Math.min(...awake));
    // steady: the asleep count never changes from step to step
    expect(new Set(asleep.slice(1)).size).toBe(1);
    b.dispose();
  });

  it('falling sphere reports its approach speed at impact', async () => {
    const b = await createJoltBackend();
    ground(b);
    const h = 1.5;
    const s = b.createBody(sphere({ position: [0, 0.2 + h, 0], reportContacts: true, linearDamping: 0 }));
    let maxApproach = 0;
    for (let i = 0; i < 90; i++) {
      b.step(FIXED_DT);
      const c = b.contacts;
      for (let k = 0; k < c.count; k++) {
        expect(c.bodyA[k]).toBe(s);
        maxApproach = Math.max(maxApproach, c.data[k * CONTACT_STRIDE + 7]!);
      }
    }
    const expected = Math.sqrt(2 * 9.81 * h);
    expect(Math.abs(maxApproach - expected) / expected).toBeLessThan(0.1);
    b.dispose();
  });
});

describe('jolt backend: queries and stepping', () => {
  it('raycast and sphereCast honour excludeGroup and layers', async () => {
    const b = await createJoltBackend();
    const g = ground(b);
    const blocker = b.createBody(sphere({ name: 'blocker', motion: 'kinematic', layer: 'character', group: 5, position: [0, 1, 0], userData: 42 }));
    const hit = newHit();
    expect(b.raycast([0, 3, 0], [0, -1, 0], 10, null, hit)).toBe(true);
    expect(hit.body).toBe(blocker);
    expect(hit.userData).toBe(42);
    expect(hit.distance).toBeCloseTo(1.8, 3);
    expect(hit.normal[1]).toBeCloseTo(1, 3);
    expect(b.raycast([0, 3, 0], [0, -1, 0], 10, { excludeGroup: 5 }, hit)).toBe(true);
    expect(hit.body).toBe(g);
    expect(hit.distance).toBeCloseTo(3, 3);
    expect(b.raycast([0, 3, 0], [0, -1, 0], 10, { layers: ['world'] }, hit)).toBe(true);
    expect(hit.body).toBe(g);
    expect(b.raycast([3, 3, 0], [0, -1, 0], 10, { layers: ['character'] }, hit)).toBe(false);
    expect(b.raycast([3, 3, 0], [0, -1, 0], 2, null, hit)).toBe(false); // too short

    expect(b.sphereCast([0, 3, 0], 0.1, [0, -1, 0], 10, { excludeGroup: 5 }, hit)).toBe(true);
    expect(hit.body).toBe(g);
    expect(hit.distance).toBeCloseTo(2.9, 2);
    expect(hit.normal[1]).toBeCloseTo(1, 2);
    expect(b.sphereCast([0, 3, 0], 0.1, [0, -1, 0], 10, null, hit)).toBe(true);
    expect(hit.body).toBe(blocker);
    expect(hit.distance).toBeCloseTo(1.7, 2);
    b.dispose();
  });

  it('boostSubsteps bookkeeping', async () => {
    const b = await createJoltBackend({ substeps: 2 });
    b.step(FIXED_DT);
    expect(b.lastSubsteps).toBe(2);
    b.boostSubsteps(8, 3);
    b.boostSubsteps(4, 5); // overlapping: keeps 8 and 5 frames
    const seen: number[] = [];
    for (let i = 0; i < 7; i++) {
      b.step(FIXED_DT);
      seen.push(b.lastSubsteps);
    }
    expect(seen).toEqual([8, 8, 8, 8, 8, 2, 2]);
    b.setSubsteps(3);
    b.step(FIXED_DT);
    expect(b.lastSubsteps).toBe(3);
    b.boostSubsteps(1, 2); // lower than base: base wins
    b.step(FIXED_DT);
    expect(b.lastSubsteps).toBe(3);
    b.dispose();
  });

  it('requestSubsteps raises the base for the next step only; largest call wins; a boost applies on top as a max', async () => {
    const b = await createJoltBackend({ substeps: 2 });
    const seen: number[] = [];
    const stepOnce = (): void => {
      b.step(FIXED_DT);
      seen.push(b.lastSubsteps);
    };
    b.requestSubsteps!(3);
    stepOnce(); // 3
    stepOnce(); // back to 2
    b.requestSubsteps!(5);
    b.requestSubsteps!(4);
    stepOnce(); // 5
    b.requestSubsteps!(1);
    stepOnce(); // below base: 2
    b.requestSubsteps!(NaN);
    b.requestSubsteps!(-4);
    stepOnce(); // ignored: 2
    b.boostSubsteps(8, 2);
    b.requestSubsteps!(3);
    stepOnce(); // boost wins: 8
    b.requestSubsteps!(12);
    stepOnce(); // request wins: 12
    stepOnce(); // nothing left: 2
    expect(seen).toEqual([3, 2, 5, 2, 2, 8, 12, 2]);
    b.dispose();
  });

  it('velocity iterations: base from options, setVelocityIterations at runtime, requestVelocityIterations for one step (max)', async () => {
    const b = await createJoltBackend({ substeps: 2, velocityIterations: 12 });
    const seen: number[] = [];
    const stepOnce = (): void => {
      b.step(FIXED_DT);
      seen.push(b.lastVelocityIterations!);
    };
    stepOnce(); // 12
    b.requestVelocityIterations!(30);
    b.requestVelocityIterations!(25);
    stepOnce(); // 30
    stepOnce(); // 12
    b.requestVelocityIterations!(5);
    stepOnce(); // below base: 12
    b.setVelocityIterations!(40);
    stepOnce(); // 40
    b.setVelocityIterations!(0); // ignored
    b.requestVelocityIterations!(NaN);
    stepOnce(); // 40
    b.boostSubsteps(8, 1);
    stepOnce(); // a boost leaves velocity iterations alone: 40
    expect(b.lastSubsteps).toBe(8);
    expect(seen).toEqual([12, 30, 12, 12, 40, 40, 40]);
    b.dispose();
  });
});
