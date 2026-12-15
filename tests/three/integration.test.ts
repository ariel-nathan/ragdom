/**
 * Headless integration of the binding: a real world (Jolt) stepped through RagdomSim, skins and debug view attached, no
 * renderer. The skeleton must match the body transforms, interpolation must sit between steps, runs must be deterministic.
 */
import * as THREE from 'three';
import { describe, expect, it, vi } from 'vitest';
import { FIXED_DT } from '../../src/core/types.js';
import { createHumanoid } from '../../src/rig/variants.js';
import {
  CharacterPicker, RagdomDebugView, RagdomSim, RagdomSkin, RagdomSkinSource, addGround, enableGetUp, enableWalking, shoot,
} from '../../src/three/index.js';
import type { RagdomCharacter, RagdomEventType } from '../../src/three/index.js';
import { HASH0, hashFloats, mixamoToy, qangle, qconj, qmul, qrot } from './helpers.js';
import type { Q } from './helpers.js';

// Several of these simulate seconds of physics; on a loaded machine the default 5 s is too tight.
vi.setConfig({ testTimeout: 120000 });

async function makeSim(seed = 1): Promise<RagdomSim> {
  const sim = await RagdomSim.create({ seed });
  addGround(sim.world);
  return sim;
}

/** Bone world matrix (decomposed) of bone `b` of a skin. */
function boneTransform(skin: RagdomSkin, b: number): { pos: number[]; rot: Q } {
  const e = skin.bones[b]!.matrixWorld.elements;
  const m = new THREE.Matrix4().fromArray(e);
  const p = new THREE.Vector3(), q = new THREE.Quaternion(), s = new THREE.Vector3();
  m.decompose(p, q, s);
  return { pos: [p.x, p.y, p.z], rot: [q.x, q.y, q.z, q.w] };
}

describe.each([['19 parts', undefined], ['21 parts', 4 as const]])('skin follows the bodies, %s', (_name, spine) => {
  it('every part bone equals the physics body motion times its fitted rest offset, after the character was pushed around', async () => {
    const sim = await makeSim();
    const hero = sim.spawn({ position: [0, 0, 0], ...(spine ? { spineSegments: spine } : {}) });
    const skin = RagdomSkin.create(hero);
    const debug = new RagdomDebugView(hero);
    expect(hero.partCount).toBe(spine ? 21 : 19);
    for (let i = 0; i < 45; i++) sim.update(FIXED_DT);
    shoot(new CharacterPicker(sim).pickRay([0.05, 1.3, 3], [0, 0, -1])!, { kind: 'blunt', impulse: 60 });
    for (let i = 0; i < 25; i++) sim.update(FIXED_DT);
    sim.step(); // alpha 1: the drawn frame is exactly the last step
    const poses = new Float32Array(hero.partCount * 7);
    sim.world.backend.readPoses(hero.core.bodies, poses);
    for (let i = 0; i < poses.length; i++) expect(hero.frame[i]!).toBeCloseTo(poses[i]!, 6);
    const def = hero.rig.def, fit = skin.fit;
    let checked = 0;
    for (let b = 0; b < fit.boneCount; b++) {
      const p = fit.bonePart[b]!;
      if (p < 0 || fit.boneDriveKind[b] !== 'part') continue;
      const part = def.parts[p]!;
      const A = qmul([poses[p * 7 + 3]!, poses[p * 7 + 4]!, poses[p * 7 + 5]!, poses[p * 7 + 6]!], qconj(part.rotation as unknown as Q));
      const fw = new THREE.Matrix4().fromArray(fit.fitWorld, b * 16);
      const fp = new THREE.Vector3().setFromMatrixPosition(fw);
      const off = qrot(A, [fp.x - part.position[0], fp.y - part.position[1], fp.z - part.position[2]]);
      const t = boneTransform(skin, b);
      for (let k = 0; k < 3; k++) expect(Math.abs(t.pos[k]! - (poses[p * 7 + k]! + off[k]!))).toBeLessThan(2e-4);
      const fr = new THREE.Quaternion().setFromRotationMatrix(fw);
      expect(qangle(t.rot, qmul(A, [fr.x, fr.y, fr.z, fr.w]))).toBeLessThan(5e-4);
      checked++;
    }
    expect(checked).toBe(hero.partCount);
    // the debug view's shapes sit on the bodies
    for (let i = 0; i < hero.partCount; i++) {
      const m = debug.object.children[i] as THREE.Mesh;
      expect(m.position.x).toBeCloseTo(poses[i * 7]!, 5);
      expect(m.position.y).toBeCloseTo(poses[i * 7 + 1]!, 5);
    }
    skin.dispose(); debug.dispose();
    sim.dispose();
  });
});

describe('a loaded model through the binding', () => {
  it('a Mixamo-style skeleton is fitted, drawn and follows the bodies', async () => {
    const sim = await makeSim();
    const hero = sim.spawn({ position: [0, 0, 0] });
    const toy = mixamoToy();
    const source = RagdomSkinSource.fromModel(toy.root, hero.rig.def);
    expect(source.report).toMatch(/driven by parts/);
    const skin = source.instantiate(hero);
    expect(skin.meshes.length).toBe(1);
    for (let i = 0; i < 30; i++) sim.update(FIXED_DT);
    // the hips bone is on the pelvis, the head bone's rotation follows the head body
    const hips = skin.bones[toy.names.indexOf('mixamorig:Hips')]!;
    const p = hero.partIndex('pelvis');
    const a = hero.rig.def.parts[p]!;
    const anchorToCom = [a.position[0], a.position[1], a.position[2]];
    expect(new THREE.Vector3().setFromMatrixPosition(hips.matrixWorld).distanceTo(new THREE.Vector3(...anchorToCom))).toBeLessThan(0.6);
    expect(skin.updateMs).toBeGreaterThanOrEqual(0);
    // a second character wearing the same source shares the baked geometry
    const other = sim.spawn({ position: [1.5, 0, 0] });
    const skin2 = source.instantiate(other);
    expect(skin2.meshes[0]!.geometry).toBe(skin.meshes[0]!.geometry);
    // another rig object is refused with a helpful message
    const s4 = sim.spawn({ spineSegments: 4 });
    expect(() => source.instantiate(s4)).toThrow(/built for rig/);
    skin.dispose(); skin2.dispose();
    source.dispose();
    sim.dispose();
  });
});

describe('interpolation', () => {
  it('the drawn pose sits between the last two steps at the accumulator share, and never ahead of the newest', async () => {
    const sim = await makeSim();
    const hero = sim.spawn({ position: [0, 0, 0] });
    sim.update(FIXED_DT); // one step
    shoot(new CharacterPicker(sim).pickRay([0, 1.0, 3], [0, 0, -1])!, { kind: 'blunt', impulse: 150 });
    sim.update(FIXED_DT * 1.5); // one step, half a step left over
    expect(sim.alpha).toBeCloseTo(0.5, 5);
    const pel = hero.partIndex('pelvis') * 7;
    for (let k = 0; k < 3; k++) {
      const mid = (hero.posePrev[pel + k]! + hero.poseCurr[pel + k]!) / 2;
      expect(hero.frame[pel + k]!).toBeCloseTo(mid, 6);
    }
    expect(Math.abs(hero.poseCurr[pel + 2]! - hero.posePrev[pel + 2]!)).toBeGreaterThan(1e-5); // it did move during that step
    sim.update(0); // no time passes: no step, same pose
    const snap = Float32Array.from(hero.frame);
    sim.update(FIXED_DT * 0.25); // a quarter step: still no step, alpha 0.75
    expect(sim.alpha).toBeCloseTo(0.75, 5);
    for (let k = 0; k < 3; k++) {
      const q3 = hero.posePrev[pel + k]! + 0.75 * (hero.poseCurr[pel + k]! - hero.posePrev[pel + k]!);
      expect(hero.frame[pel + k]!).toBeCloseTo(q3, 6);
    }
    expect(snap.length).toBe(hero.frame.length);
    sim.dispose();
  });

  it('a teleport (reset elsewhere) is not smeared across the screen', async () => {
    const sim = await makeSim();
    const hero = sim.spawn({ position: [0, 0, 0] });
    for (let i = 0; i < 10; i++) sim.update(FIXED_DT);
    hero.reset([20, 0, 0]);
    sim.update(FIXED_DT * 1.5);
    expect(hero.frame[hero.partIndex('pelvis') * 7]!).toBeGreaterThan(19);
    sim.dispose();
  });

  it('many characters and any frame pattern: the same number of fixed steps', async () => {
    const sim = await makeSim();
    sim.spawn({ position: [0, 0, 0] }); sim.spawn({ position: [1.5, 0, 0] });
    let steps = 0;
    for (let i = 0; i < 144; i++) steps += sim.update(1 / 144); // 1 s on a 144 Hz display
    expect(Math.abs(steps - 60)).toBeLessThanOrEqual(1);
    expect(sim.steps).toBe(steps);
    sim.dispose();
  });
});

/** Run a scripted scene and hash the physics poses and the skeleton at the end. */
async function runScene(seed: number, frames: readonly number[]): Promise<{ hash: number; steps: number; bones: number; events: string[] }> {
  const sim = await makeSim(seed);
  const a = sim.spawn({ position: [0, 0, 0] });
  const b = sim.spawn({ position: [1.4, 0, 0.3], spineSegments: 4 });
  const sa = RagdomSkin.create(a), sb = RagdomSkin.create(b);
  const events: string[] = [];
  for (const type of ['wound', 'balanceLost', 'fallStart', 'stage'] as RagdomEventType[]) sim.on(type, (e) => events.push(`${e.character.id}:${type}@${e.time.toFixed(4)}`));
  const picker = new CharacterPicker(sim);
  let stepAt = 0;
  const run = (seconds: number): void => {
    // frames pattern repeated until the time is used up: all patterns add up to the same whole steps
    let left = seconds, i = 0;
    while (left > 1e-9) { const dt = Math.min(frames[i++ % frames.length]!, left); sim.update(dt); left -= dt; }
  };
  run(0.5); stepAt = sim.steps;
  shoot(picker.pickRay([0.03, 1.3, 3], [0, 0, -1])!, { kind: 'bullet', impulse: 25 });
  run(0.5);
  picker.pickRay([-3, 1.0, 0.3], [1, 0, 0]);
  b.push('pelvis', [180, 0, 60]);
  run(1.5);
  sim.step(); // land on a whole step so frame = state
  let h = HASH0;
  for (const c of [a, b] as RagdomCharacter[]) h = hashFloats(h, c.poseCurr);
  for (const s of [sa, sb]) h = hashFloats(h, s.fit.boneWorld);
  void stepAt;
  const out = { hash: h, steps: sim.steps, bones: sa.bones.length + sb.bones.length, events };
  sim.dispose();
  return out;
}

describe('determinism through the binding', () => {
  it('same seed and inputs: the same poses, skeleton and events; also at other frame rates', async () => {
    const r60 = await runScene(5, [1 / 60]);
    const again = await runScene(5, [1 / 60]);
    expect(again.hash).toBe(r60.hash);
    expect(again.events).toEqual(r60.events);
    expect(r60.events.length).toBeGreaterThan(0);
    const r30 = await runScene(5, [1 / 30]);
    const r120 = await runScene(5, [1 / 120]);
    const mixed = await runScene(5, [1 / 30, 1 / 120, 1 / 120, 1 / 40, 1 / 24]);
    for (const r of [r30, r120, mixed]) {
      expect(r.steps).toBe(r60.steps);
      expect(r.hash).toBe(r60.hash);
      expect(r.events).toEqual(r60.events);
    }
  });
});

describe('events', () => {
  it('a hit gives hit + wound + bleedStart events; a lethal one gives death and the stage change', async () => {
    const sim = await makeSim();
    const hero = sim.spawn({ position: [0, 0, 0], injury: { timeScale: 10 } });
    const seen: string[] = [];
    for (const t of ['hit', 'wound', 'bleedStart', 'stage', 'death', 'unconscious', 'fallStart', 'balanceLost'] as RagdomEventType[]) hero.on(t, () => seen.push(t));
    for (let i = 0; i < 30; i++) sim.update(FIXED_DT);
    const h = new CharacterPicker(sim).pickRay([0.02, 1.35, 3], [0, 0, -1])!;
    expect(h.character).toBe(hero);
    shoot(h, { kind: 'bullet', impulse: 30, damage: 1 });
    for (let i = 0; i < 120; i++) sim.update(FIXED_DT);
    expect(seen).toEqual(expect.arrayContaining(['hit', 'wound', 'death']));
    expect(hero.isDead).toBe(true);
    expect(hero.stage).toBe('dead');
    expect(seen.indexOf('hit')).toBeLessThan(seen.indexOf('wound'));
    hero.heal();
    expect(hero.isDead).toBe(false);
    sim.dispose();
  });

  it('a strong shove costs the balance: balanceLost, then a fall that settles', async () => {
    const sim = await makeSim();
    const hero = sim.spawn({ position: [0, 0, 0] });
    const seen: string[] = [];
    for (const t of ['balanceLost', 'fallStart', 'fallSettled'] as RagdomEventType[]) sim.on(t, (e) => seen.push(`${t}:${e.character.id}`));
    for (let i = 0; i < 30; i++) sim.update(FIXED_DT);
    hero.push('spine_upper', [0, 0, 700]);
    for (let i = 0; i < 60 * 6; i++) sim.update(FIXED_DT);
    expect(seen.some((s) => s.startsWith('balanceLost'))).toBe(true);
    expect(seen.some((s) => s.startsWith('fallStart'))).toBe(true);
    expect(seen.some((s) => s.startsWith('fallSettled'))).toBe(true);
    // the pose went down: the pelvis is low
    expect(hero.frame[hero.partIndex('pelvis') * 7 + 1]!).toBeLessThan(0.5);
    sim.dispose();
  });

  it('listeners can be removed; once fires once; character listeners see only their character', async () => {
    const sim = await makeSim();
    const a = sim.spawn({ position: [0, 0, 0] }), b = sim.spawn({ position: [2, 0, 0] });
    let na = 0, nb = 0, once = 0;
    const off = a.on('wound', () => na++);
    b.on('wound', () => nb++);
    sim.once('wound', () => once++);
    for (let i = 0; i < 10; i++) sim.update(FIXED_DT);
    a.hit({ part: 'spine_upper', direction: [0, 0, -1], impulse: 10 });
    sim.update(FIXED_DT);
    off();
    a.hit({ part: 'spine_upper', direction: [0, 0, -1], impulse: 10 });
    b.hit({ part: 'head', direction: [0, 0, -1], impulse: 10 });
    sim.update(FIXED_DT);
    expect([na, nb, once]).toEqual([1, 1, 1]);
    sim.dispose();
  });
});

describe('walking and get-up (opt-in plugins)', () => {
  it('a walking character walks forward with animation; a hard hit hands it to physics (walkTakeover)', async () => {
    const sim = await makeSim();
    const hero = sim.spawn({ position: [0, 0, 0] });
    const walker = enableWalking(hero);
    const takeovers: string[] = [];
    hero.on('walkTakeover', (e) => takeovers.push(e.reason));
    for (let i = 0; i < 90; i++) sim.update(FIXED_DT);
    expect(walker.mode).toBe('animated');
    walker.walk(1.4);
    for (let i = 0; i < 60 * 3; i++) sim.update(FIXED_DT);
    expect(hero.frame[hero.partIndex('pelvis') * 7 + 2]!).toBeGreaterThan(2);
    hero.push('spine_upper', [300, 0, 0]);
    for (let i = 0; i < 30; i++) sim.update(FIXED_DT);
    expect(takeovers.length).toBeGreaterThan(0);
    sim.dispose();
  });

  it('get-up: a fallen character gets up and reports its get-up events', async () => {
    const sim = await makeSim();
    const hero = sim.spawn({ position: [0, 0, 0] });
    const walker = enableWalking(hero);
    enableGetUp(hero, { walker });
    const phases: string[] = [];
    hero.on('getUp', (e) => phases.push(e.phase));
    for (let i = 0; i < 60; i++) sim.update(FIXED_DT);
    hero.push('spine_upper', [0, 0, 700]);
    for (let i = 0; i < 60 * 14; i++) sim.update(FIXED_DT);
    expect(phases).toContain('getUpStart');
    expect(hero.frame[hero.partIndex('pelvis') * 7 + 1]!).toBeGreaterThan(0.6);
    sim.dispose();
  }, 60000);
});

describe('lifecycle', () => {
  it('disposing a character removes it from the world, the sim and its views; the driver role moves on', async () => {
    const sim = await makeSim();
    const a = sim.spawn({ position: [0, 0, 0] }), b = sim.spawn({ position: [2, 0, 0] });
    expect(sim.driver).toBe(a);
    const skin = RagdomSkin.create(b);
    a.update(FIXED_DT); // the driver steps the sim
    expect(sim.steps).toBe(1);
    b.update(FIXED_DT); // not the driver: no step
    expect(sim.steps).toBe(1);
    a.dispose();
    expect(sim.driver).toBe(b);
    expect(sim.world.characters.length).toBe(1);
    expect(sim.characters.length).toBe(1);
    b.update(FIXED_DT);
    expect(sim.steps).toBe(2);
    b.dispose();
    expect(skin.object.parent).toBeNull();
    sim.dispose();
    expect(() => sim.update(FIXED_DT)).toThrow(/disposed/);
  });

  it('a custom rig definition and options reach the world; injury can be switched off', async () => {
    const sim = await makeSim();
    const def = createHumanoid({ spineSegments: 4 });
    const c = sim.spawn({ definition: def, injury: false, balance: false, position: [0, 0, 0], heading: Math.PI / 2 });
    expect(c.rig.def).toBe(def);
    expect(c.director).toBeUndefined();
    expect(() => c.hit({ part: 'head', direction: [0, 0, 1], impulse: 5 })).toThrow(/injury: false/);
    for (let i = 0; i < 10; i++) sim.update(FIXED_DT);
    sim.dispose();
  });
});
