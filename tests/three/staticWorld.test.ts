/** Static world helpers: Three.js meshes become colliders; characters stand on them. */
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { FIXED_DT } from '../../src/core/types.js';
import { HUMANOID } from '../../src/rig/humanoid.js';
import { RagdomSim, addBoxCollider, addGround, addPlaneCollider, addStaticMeshes, addTrimeshCollider } from '../../src/three/index.js';

const PELVIS_REST_Y = HUMANOID.parts[0]!.position[1];

async function standOn(build: (sim: RagdomSim) => void, spawnY: number, x = 0, z = 0): Promise<number> {
  const sim = await RagdomSim.create({ seed: 1 });
  build(sim);
  const hero = sim.spawn({ position: [x, spawnY, z] });
  for (let i = 0; i < 90; i++) sim.update(FIXED_DT);
  const y = hero.frame[hero.partIndex('pelvis') * 7 + 1]!;
  sim.dispose();
  return y;
}

describe('colliders from meshes', () => {
  it('a rotated, scaled box mesh becomes an oriented box collider (checked through the world)', async () => {
    const sim = await RagdomSim.create({ seed: 1 });
    const crate = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshBasicMaterial());
    crate.scale.set(4, 0.5, 2);
    crate.position.set(3, 0.25, -1);
    crate.rotation.y = Math.PI / 2; // turns the 4 m side onto Z
    crate.updateMatrixWorld(true);
    const id = addBoxCollider(sim.world, crate);
    const view = sim.world.bodyViews.find((b) => b.body === id)!;
    expect(view.role).toBe('static');
    expect(view.shape).toMatchObject({ kind: 'box' });
    // half extents are the local ones (4 x 0.5 x 2 m box -> 2, 0.25, 1); the pose carries the quarter turn about Y
    const h = (view.shape as unknown as { halfExtents: number[] }).halfExtents;
    expect([h[0], h[1], h[2]].map((x) => Math.round(x! * 1e4) / 1e4)).toEqual([2, 0.25, 1]);
    const poses = sim.world.readPoses();
    const i = sim.world.bodyViews.findIndex((b) => b.body === id) * 7;
    expect(Array.from(poses.slice(i, i + 3)).map((x) => Math.round(x * 1e4) / 1e4)).toEqual([3, 0.25, -1]);
    const s2 = Math.SQRT1_2;
    expect(Math.abs(poses[i + 4]!)).toBeCloseTo(s2, 4);
    expect(Math.abs(poses[i + 6]!)).toBeCloseTo(s2, 4);
    sim.dispose();
  });

  it('a box top is standable ground: the character stands on it at its height', async () => {
    const y = await standOn((sim) => {
      const m = new THREE.Mesh(new THREE.BoxGeometry(6, 1, 6), new THREE.MeshBasicMaterial());
      m.position.set(0, 0.5, 0); // top at y = 1
      m.updateMatrixWorld(true);
      addBoxCollider(sim.world, m);
    }, 1);
    expect(y).toBeGreaterThan(1 + PELVIS_REST_Y - 0.12);
    expect(y).toBeLessThan(1 + PELVIS_REST_Y + 0.05);
  });

  it('a PlaneGeometry rotated flat is a floor at its height (the plane is the slab top), like addGround', async () => {
    const ground = await standOn((sim) => addGround(sim.world), 0);
    const y = await standOn((sim) => {
      const m = new THREE.Mesh(new THREE.PlaneGeometry(40, 40), new THREE.MeshBasicMaterial());
      m.rotation.x = -Math.PI / 2;
      m.position.y = 0.3;
      m.updateMatrixWorld(true);
      addPlaneCollider(sim.world, m);
    }, 0.3);
    expect(y - 0.3).toBeCloseTo(ground, 2);
  });

  it('a triangle mesh (indexed or not, with a negative-scale mirror) is a floor too', async () => {
    const quad = (indexed: boolean): THREE.BufferGeometry => {
      const g = new THREE.BufferGeometry();
      const p = [-5, 0, -5, 5, 0, -5, 5, 0, 5, -5, 0, 5];
      if (indexed) { g.setAttribute('position', new THREE.Float32BufferAttribute(p, 3)); g.setIndex([0, 2, 1, 0, 3, 2]); }
      else g.setAttribute('position', new THREE.Float32BufferAttribute([...p.slice(0, 3), ...p.slice(9, 12), ...p.slice(6, 9), ...p.slice(0, 3), ...p.slice(6, 9), ...p.slice(3, 6)], 3));
      return g;
    };
    for (const indexed of [true, false]) {
      const y = await standOn((sim) => {
        const m = new THREE.Mesh(quad(indexed), new THREE.MeshBasicMaterial());
        m.position.y = 0.6;
        m.updateMatrixWorld(true);
        addTrimeshCollider(sim.world, m);
      }, 0.6);
      expect(y - 0.6).toBeGreaterThan(PELVIS_REST_Y - 0.12);
      expect(y - 0.6).toBeLessThan(PELVIS_REST_Y + 0.05);
    }
  });

  it('a whole scene graph: the mode follows the geometry type, userData.ragdom and the filter', async () => {
    const sim = await RagdomSim.create({ seed: 1 });
    const root = new THREE.Group();
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(50, 50), new THREE.MeshBasicMaterial());
    floor.rotation.x = -Math.PI / 2;
    const crate = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshBasicMaterial());
    crate.position.set(4, 0.5, 0);
    const rock = new THREE.Mesh(new THREE.IcosahedronGeometry(1), new THREE.MeshBasicMaterial());
    rock.position.set(-4, 1, 0);
    const decoration = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshBasicMaterial());
    decoration.userData.ragdom = 'ignore';
    const hidden = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshBasicMaterial());
    hidden.visible = false;
    root.add(floor, crate, rock, decoration, hidden);
    const ids = addStaticMeshes(sim.world, root);
    expect(ids.length).toBe(3);
    const kinds = ids.map((id) => sim.world.bodyViews.find((b) => b.body === id)!.shape.kind);
    expect(kinds).toEqual(['box', 'box', 'mesh']); // plane -> slab box, box -> box, icosahedron -> trimesh
    sim.world.removeBody(ids[0]!);
    expect(sim.world.bodyViews.some((b) => b.body === ids[0])).toBe(false);
    sim.dispose();
  });
});
