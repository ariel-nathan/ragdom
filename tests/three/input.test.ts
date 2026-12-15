/** Hit conversion: a ray / pointer / mesh hit on the character becomes a ragdom hit, shot or push. */
import * as THREE from 'three';
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import {
  AIM_SLOP_PX, CharacterPicker, DragAim, RagdomSim, RagdomSkin, addGround, distanceToShape, dragImpulse, hitImpulse, push, shoot,
} from '../../src/three/index.js';
import type { RagdomCharacter } from '../../src/three/index.js';

describe('distanceToShape', () => {
  it('capsule, box and sphere signed distances', () => {
    const cap = { kind: 'capsule', halfHeight: 0.2, radius: 0.05 } as const;
    expect(distanceToShape(cap, 0, 0, 0)).toBeCloseTo(-0.05);
    expect(distanceToShape(cap, 0.15, 0, 0)).toBeCloseTo(0.1);
    expect(distanceToShape(cap, 0, 0.3, 0)).toBeCloseTo(0.05); // above the cap's hemisphere centre (0.2) by 0.1, minus 0.05
    const box = { kind: 'box', halfExtents: [0.1, 0.2, 0.3] } as const;
    expect(distanceToShape(box, 0, 0, 0)).toBeCloseTo(-0.1);
    expect(distanceToShape(box, 0.3, 0, 0)).toBeCloseTo(0.2);
    expect(distanceToShape(box, 0.2, 0.3, 0)).toBeCloseTo(Math.hypot(0.1, 0.1));
    expect(distanceToShape({ kind: 'sphere', radius: 0.1 }, 0, 0.25, 0)).toBeCloseTo(0.15);
  });
});

describe('impulse helpers (playground numbers)', () => {
  it('drag impulse is quadratic in the strength with a floor', () => {
    expect(dragImpulse(1)).toBe(300);
    expect(dragImpulse(0.5)).toBe(75);
    expect(dragImpulse(0)).toBe(5);
    expect(dragImpulse(2)).toBe(300);
  });
  it('a click hit is half the kind reference, a drag runs from a tenth to one and a half times it', () => {
    expect(hitImpulse('bullet')).toBe(15);
    expect(hitImpulse('blunt')).toBe(40);
    expect(hitImpulse('bullet', 1)).toBe(45);
    expect(hitImpulse('bullet', 0)).toBe(3);
  });
});

describe('picking and shooting a character', () => {
  let sim: RagdomSim;
  let hero: RagdomCharacter;
  let picker: CharacterPicker;
  beforeAll(async () => {
    sim = await RagdomSim.create({ seed: 1 });
    addGround(sim.world);
    hero = sim.spawn({ position: [0, 0, 0] });
    for (let i = 0; i < 30; i++) sim.update(1 / 60);
    picker = new CharacterPicker(sim);
  });
  afterAll(() => sim.dispose());

  it('a ray at the head hits the head, with the world point and a unit direction', () => {
    const hy = hero.frame[hero.partIndex('head') * 7 + 1]!;
    const h = picker.pickRay([0.0, hy, 3], [0, 0, -2]); // not unit on purpose
    expect(h).not.toBeNull();
    expect(h!.partName).toBe('head');
    expect(h!.part).toBe(hero.partIndex('head'));
    expect(h!.character).toBe(hero);
    expect(h!.direction[2]).toBeCloseTo(-1);
    expect(h!.point[2]).toBeGreaterThan(0); // the front of the head: the ray comes from +Z
    expect(h!.point[2]).toBeLessThan(0.25);
    expect(h!.distance).toBeGreaterThan(2.7);
  });

  it('rays at the ground or at nothing find no character', () => {
    expect(picker.pickRay([2, 3, 2], [0, -1, 0])).toBeNull(); // the floor
    expect(picker.pickRay([0, 5, 3], [0, 1, 0])).toBeNull(); // the sky
    expect(picker.pickRay([0, 1, 3], [0, 0, 0])).toBeNull(); // no direction
  });

  it('a camera and normalised device coordinates give the same pick as the equivalent ray', () => {
    const hy = hero.frame[hero.partIndex('head') * 7 + 1]!;
    const cam = new THREE.PerspectiveCamera(40, 1, 0.1, 100);
    cam.position.set(0, hy, 3);
    cam.lookAt(0, hy, 0);
    cam.updateMatrixWorld(true);
    const h = picker.pickNdc(cam, 0, 0);
    expect(h?.partName).toBe('head');
    expect(picker.pickNdc(cam, 0.95, 0.95)).toBeNull();
  });

  it('pointer coordinates are converted through the element rectangle', () => {
    const hy = hero.frame[hero.partIndex('head') * 7 + 1]!;
    const cam = new THREE.PerspectiveCamera(40, 2, 0.1, 100);
    cam.position.set(0, hy, 3);
    cam.lookAt(0, hy, 0);
    cam.updateMatrixWorld(true);
    const el = { getBoundingClientRect: () => ({ left: 10, top: 20, width: 800, height: 400 }) } as unknown as HTMLElement;
    expect(picker.pickPointer(cam, el, 10 + 400, 20 + 200)?.partName).toBe('head'); // the element's centre
    expect(picker.pickPointer(cam, el, 10 + 5, 20 + 5)).toBeNull(); // its corner
  });

  it('a point near the skin maps to the nearest part, and nothing farther than the limit', () => {
    const f = hero.frame, foot = hero.partIndex('foot_l');
    const h = picker.resolvePoint([f[foot * 7]!, f[foot * 7 + 1]! + 0.02, f[foot * 7 + 2]!], [0, -1, 0]);
    expect(h?.partName).toBe('foot_l');
    expect(h!.direction[1]).toBeCloseTo(-1);
    expect(picker.resolvePoint([3, 1, 3])).toBeNull();
    const near = picker.resolvePoint([f[0]! + 0.3, f[1]!, f[2]!], [0, 0, 1], 1);
    expect(near).not.toBeNull();
  });

  it('a hit on the drawn mesh is mapped to a part', () => {
    const skin = RagdomSkin.create(hero);
    sim.update(1 / 60);
    const hy = hero.frame[hero.partIndex('head') * 7 + 1]!;
    const rc = new THREE.Raycaster(new THREE.Vector3(0, hy, 3), new THREE.Vector3(0, 0, -1));
    const h = picker.pickSkin(rc, [skin]);
    expect(h?.partName).toBe('head');
    skin.dispose();
  });

  it('shoot makes a wound at the picked part and raises the wound event; push moves the body and makes none', () => {
    const wounds: string[] = [];
    const off = hero.on('wound', (e) => wounds.push(e.wound.part));
    const hy = hero.frame[hero.partIndex('spine_upper') * 7 + 1]!;
    const h = picker.pickRay([0.02, hy, 3], [0, 0, -1])!;
    expect(h).not.toBeNull();
    const w = shoot(h, { kind: 'bullet', impulse: 12, damage: 0.4 });
    expect(w.part).toBe(h.partName);
    expect(w.severity).toBeCloseTo(0.4, 5);
    expect(hero.wounds.length).toBe(1);
    sim.update(1 / 60);
    expect(wounds).toEqual([h.partName]);
    off();

    const before = hero.wounds.length;
    const pelvis = hero.partIndex('pelvis');
    const x0 = hero.poseCurr[pelvis * 7]!;
    const hp = picker.pickRay([-1.5, hero.frame[pelvis * 7 + 1]!, 0], [1, 0, 0])!;
    push(hp, 120, [1, 0, 0]);
    for (let i = 0; i < 10; i++) sim.update(1 / 60);
    expect(hero.wounds.length).toBe(before);
    expect(hero.poseCurr[pelvis * 7]! - x0).toBeGreaterThan(0.02);
  });

  it('DragAim: direction and strength from the pointer, slop before a drag, camera plane axes', () => {
    const cam = new THREE.PerspectiveCamera();
    cam.position.set(0, 1, 5);
    cam.updateMatrixWorld(true); // looks down -Z: right +X, up +Y
    const aim = new DragAim(() => 200);
    const hit = { character: hero, part: 0, partName: 'pelvis', point: [0, 1, 0] as [number, number, number], direction: [0, 0, -1] as [number, number, number], distance: 5 };
    aim.begin(hit, 100, 100);
    aim.drag(cam, 100 + AIM_SLOP_PX - 1, 100);
    expect(aim.dragged).toBe(false);
    expect(aim.direction).toEqual([0, 0, -1]); // the camera ray until the drag starts
    aim.drag(cam, 200, 100);
    expect(aim.dragged).toBe(true);
    expect(aim.strength).toBeCloseTo(0.5);
    expect(aim.direction[0]).toBeCloseTo(1);
    aim.drag(cam, 100, 0); // dragged up on screen (y decreases): +Y in the world
    expect(aim.direction[1]).toBeCloseTo(1);
    const end = aim.end()!;
    expect(end.dragged).toBe(true);
    expect(end.hit.partName).toBe('pelvis');
    expect(aim.end()).toBeUndefined();
  });
});
