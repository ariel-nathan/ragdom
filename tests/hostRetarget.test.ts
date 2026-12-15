/**
 * docs/HOSTS.md: the retargeting recipe for a host with its own skeleton. The function in the guide is read out of the
 * markdown and run here, against a real world, so the text cannot drift from what works.
 *
 *  - a toy host built at ragdom's own proportions: every driven bone must land on the simulated joint (this needs the
 *    rest-orientation term: the clavicles have a 90 degree rest orientation);
 *  - the same host at 1.2x proportions: every segment keeps the host's own length, whatever the pose;
 *  - blend and follow bones;
 *  - the axis conversion rule of the guide (position by B, quaternion vector part by det(B) B).
 */
import { readFileSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { describe, expect, it, vi } from 'vitest';
import { POSE_STRIDE, bodyBalanceB, createHumanoid, createWorld, HUMANOID } from '../src/index.js';
import type { Character, RigInfo, World } from '../src/index.js';

vi.setConfig({ testTimeout: 120000 });

type V3 = [number, number, number];
type Q4 = [number, number, number, number];
interface HostBone { parent: number; offset: V3; rest: Q4; part?: number; blend?: [number, number, number]; follow?: true }
interface Out { pos: V3; rot: Q4; motion: Q4 }
type Retarget = (rig: RigInfo, poses: Float32Array, bones: HostBone[], rootOffset: V3, out: Out[]) => void;

const here = dirname(fileURLToPath(import.meta.url));
function loadRetarget(): { retarget: Retarget; qmul: (a: Q4, b: Q4) => Q4; qrot: (q: Q4, v: V3) => V3 } {
  const md = readFileSync(resolve(here, '../docs/HOSTS.md'), 'utf8');
  const start = md.indexOf('// retarget-example');
  expect(start).toBeGreaterThan(0);
  const end = md.indexOf('\n```', start);
  const code = md.slice(start, end);
  return new Function(`${code}\nreturn { retarget, qmul, qrot };`)() as ReturnType<typeof loadRetarget>;
}

const sub = (a: ArrayLike<number>, b: ArrayLike<number>): V3 => [a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!];
const len = (v: ArrayLike<number>): number => Math.hypot(v[0]!, v[1]!, v[2]!);

/** A host skeleton with one bone per part, origin at the joint anchor, scaled by `scale`; the root is at the hip centre. */
function toyHost(rig: RigInfo, scale: number): { bones: HostBone[]; rootOffset: V3; anchors: V3[] } {
  const parts = rig.def.parts;
  const anchor = (i: number): V3 => (parts[i]!.joint ? [...parts[i]!.joint!.anchor] as V3 : [rig.partRestPosition[3 * i]!, rig.partRestPosition[3 * i + 1]!, rig.partRestPosition[3 * i + 2]!]);
  const l = parts.findIndex((p) => p.name === 'thigh_l'), r = parts.findIndex((p) => p.name === 'thigh_r');
  const hip: V3 = [0, 1, 2].map((k) => (anchor(l)[k]! + anchor(r)[k]!) / 2) as V3;
  const pv = rig.pelvis;
  const rootOffset = sub(hip, [rig.partRestPosition[3 * pv]!, rig.partRestPosition[3 * pv + 1]!, rig.partRestPosition[3 * pv + 2]!]).map((x) => x * scale) as V3;
  const bones: HostBone[] = [];
  const anchors: V3[] = [];
  for (let i = 0; i < rig.partCount; i++) {
    const p = rig.partParent[i]!;
    const a = i === pv ? hip : anchor(i);
    anchors.push(a);
    const from = p < 0 ? a : (p === pv ? hip : anchor(p));
    bones.push({ parent: p, offset: sub(a, from).map((x) => x * scale) as V3, rest: [0, 0, 0, 1], part: i });
  }
  return { bones, rootOffset, anchors };
}

async function standingAndPushed(def?: ReturnType<typeof createHumanoid>): Promise<{ world: World; c: Character; poses: Float32Array }> {
  const world = await createWorld({ seed: 5 });
  world.addStatic({ shape: { kind: 'box', halfExtents: [20, 0.5, 20] }, position: [0, -0.5, 0] });
  const c = world.spawnCharacter({ position: [1, 0, -2], heading: 0.7, ...(def ? { definition: def } : {}) });
  c.behaviours.start(bodyBalanceB);
  for (let i = 0; i < 40; i++) world.step();
  c.applyImpulse('spine_upper', [45, 5, 25]);
  for (let i = 0; i < 35; i++) world.step();   // mid-stagger: arms, spine and legs are away from rest
  const poses = new Float32Array(POSE_STRIDE * c.rig.partCount);
  world.backend.readPoses(c.bodies, poses);
  return { world, c, poses };
}

describe.each([['19 parts', undefined], ['21 parts', createHumanoid({ spineSegments: 4 })]])('docs/HOSTS.md retarget, %s', (_n, def) => {
  const { retarget, qmul, qrot } = loadRetarget();

  it('at ragdom proportions every driven bone lands on the simulated joint', async () => {
    const { world, c, poses } = await standingAndPushed(def);
    const rig = c.rig;
    const host = toyHost(rig, 1);
    const out: Out[] = host.bones.map(() => ({ pos: [0, 0, 0], rot: [0, 0, 0, 1], motion: [0, 0, 0, 1] }));
    retarget(rig, poses, host.bones, host.rootOffset, out);
    const R = rig.partRestRotation;
    const restOf = (i: number): V3 => [rig.partRestPosition[3 * i]!, rig.partRestPosition[3 * i + 1]!, rig.partRestPosition[3 * i + 2]!];
    const errorOf = (chain: Out[]): number => {
      let worst = 0;
      for (let i = 0; i < rig.partCount; i++) {
        if (i === rig.pelvis) continue;
        const o = 7 * i;
        const q: Q4 = [poses[o + 3]!, poses[o + 4]!, poses[o + 5]!, poses[o + 6]!];
        const M = qmul(q, [-R[4 * i]!, -R[4 * i + 1]!, -R[4 * i + 2]!, R[4 * i + 3]!]);
        // the joint as the child body carries it: body origin + motion applied to (anchor - rest position)
        const d = qrot(M, sub(host.anchors[i]!, restOf(i)));
        worst = Math.max(worst, len(sub(chain[i]!.pos, [poses[o]! + d[0], poses[o + 1]! + d[1], poses[o + 2]! + d[2]])));
      }
      return worst;
    };
    // the body really is bent: some part has turned well away from the pelvis since the rest pose
    let bent = 0;
    for (let i = 0; i < rig.partCount; i++) {
      const a = out[i]!.motion, b = out[rig.pelvis]!.motion;
      bent = Math.max(bent, 2 * Math.acos(Math.min(1, Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]))));
    }
    expect(bent).toBeGreaterThan(0.3);
    expect(errorOf(out)).toBeLessThan(0.012);            // joint separation of the simulation, accumulated down the chain
    // the same chain with the rest orientation left out (q used as the motion) is far off: the clavicles
    const identity = new Float32Array(R.length).map((_v, k) => (k % 4 === 3 ? 1 : 0));
    const wrongRig = Object.create(rig, { partRestRotation: { value: identity } }) as RigInfo;
    const wrong: Out[] = host.bones.map(() => ({ pos: [0, 0, 0], rot: [0, 0, 0, 1], motion: [0, 0, 0, 1] }));
    retarget(wrongRig, poses, host.bones, host.rootOffset, wrong);
    expect(errorOf(wrong)).toBeGreaterThan(0.05);
    world.dispose();
  });

  it('at 1.2x proportions every segment keeps the host length, in any pose', async () => {
    const { world, c, poses } = await standingAndPushed(def);
    const rig = c.rig;
    const host = toyHost(rig, 1.2);
    const out: Out[] = host.bones.map(() => ({ pos: [0, 0, 0], rot: [0, 0, 0, 1], motion: [0, 0, 0, 1] }));
    retarget(rig, poses, host.bones, host.rootOffset, out);
    for (let k = 0; k < host.bones.length; k++) {
      const b = host.bones[k]!;
      if (b.parent < 0) continue;
      expect(len(sub(out[k]!.pos, out[b.parent]!.pos))).toBeCloseTo(len(b.offset), 5);
    }
    world.dispose();
  });

  it('blend and follow bones', async () => {
    const { world, c, poses } = await standingAndPushed(def);
    const rig = c.rig;
    const host = toyHost(rig, 1);
    const sl = rig.partIndex('spine_lower'), su = rig.partIndex('spine_upper'), hand = rig.partIndex('hand_l');
    const extra: HostBone[] = [
      { parent: sl, offset: [0, 0.1, 0], rest: [0, 0, 0, 1], blend: [sl, su, 0.5] },
      { parent: hand, offset: [0.03, -0.04, 0], rest: [0, 0, 0, 1], follow: true },
    ];
    const bones = [...host.bones, ...extra];
    const out: Out[] = bones.map(() => ({ pos: [0, 0, 0], rot: [0, 0, 0, 1], motion: [0, 0, 0, 1] }));
    retarget(rig, poses, bones, host.rootOffset, out);
    const n = host.bones.length;
    // follow: the bone turns exactly as its parent does
    expect(out[n + 1]!.rot).toEqual(out[hand]!.rot);
    // blend: halfway between the two motions (the half-angle quaternions agree to the normalisation)
    const a = out[sl]!.motion, b = out[su]!.motion, m = out[n]!.motion;
    const dot = (x: Q4, y: Q4): number => Math.abs(x[0] * y[0] + x[1] * y[1] + x[2] * y[2] + x[3] * y[3]);
    expect(dot(a, m)).toBeGreaterThan(Math.min(dot(a, b), 1) - 1e-6);
    expect(dot(b, m)).toBeGreaterThan(Math.min(dot(a, b), 1) - 1e-6);
    world.dispose();
  });
});

describe('docs/HOSTS.md axis conversion', () => {
  const det = (B: number[][]): number =>
    B[0]![0]! * (B[1]![1]! * B[2]![2]! - B[1]![2]! * B[2]![1]!) - B[0]![1]! * (B[1]![0]! * B[2]![2]! - B[1]![2]! * B[2]![0]!)
    + B[0]![2]! * (B[1]![0]! * B[2]![1]! - B[1]![1]! * B[2]![0]!);
  const mul = (B: number[][], v: ArrayLike<number>): V3 => [0, 1, 2].map((r) => B[r]![0]! * v[0]! + B[r]![1]! * v[1]! + B[r]![2]! * v[2]!) as V3;
  const convertQuat = (B: number[][], q: Q4): Q4 => { const s = det(B), v = mul(B, q); return [s * v[0], s * v[1], s * v[2], q[3]]; };
  const { qrot } = loadRetarget();
  const axisAngle = (axis: V3, a: number): Q4 => { const l = len(axis), s = Math.sin(a / 2) / l; return [axis[0] * s, axis[1] * s, axis[2] * s, Math.cos(a / 2)]; };

  // B: columns are where ragdom's +X, +Y, +Z land. Each case: rotate a vector in ragdom, convert; or convert, rotate in host.
  const cases: [string, number[][]][] = [
    ['facing -Z, Y up', [[-1, 0, 0], [0, 1, 0], [0, 0, -1]]],
    ['Z up, facing +Y, left at -X', [[-1, 0, 0], [0, 0, 1], [0, 1, 0]]],
    ['mirror x', [[-1, 0, 0], [0, 1, 0], [0, 0, 1]]],
  ];
  it.each(cases)('%s: converting the rotation turns the converted vectors the same way', (_n, B) => {
    const q = axisAngle([0.3, -0.8, 0.5], 1.1), v: V3 = [0.4, -1.2, 0.7];
    const viaRagdom = mul(B, qrot(q, v));                 // rotate in ragdom, then convert the result
    const viaHost = qrot(convertQuat(B, q), mul(B, v));  // convert both, rotate in the host
    for (let k = 0; k < 3; k++) expect(viaHost[k]!).toBeCloseTo(viaRagdom[k]!, 12);
  });
  it('the documented examples have the documented determinants', () => {
    expect(det(cases[0]![1])).toBe(1);
    expect(det(cases[1]![1])).toBe(1);
    expect(det(cases[2]![1])).toBe(-1);
  });
  it('the humanoid is left = +X and a heading turns +Z toward +X', () => {
    const l = HUMANOID.parts.find((p) => p.name === 'thigh_l')!, r = HUMANOID.parts.find((p) => p.name === 'thigh_r')!;
    expect(l.position[0]).toBeGreaterThan(0);
    expect(r.position[0]).toBeLessThan(0);
    const h = 0.4, f = qrot([0, Math.sin(h / 2), 0, Math.cos(h / 2)], [0, 0, 1]);
    expect(f[0]).toBeCloseTo(Math.sin(h), 12);
    expect(f[2]).toBeCloseTo(Math.cos(h), 12);
  });
});
