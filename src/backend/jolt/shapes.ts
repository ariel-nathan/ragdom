/**
 * ShapeDesc -> Jolt shape.
 *
 * Ownership: the returned shape carries exactly ONE reference owned by the caller.
 * The caller creates the body (which adds its own reference) and then calls
 * `shape.Release()`, so the shape is freed together with its last body.
 */
import type Jolt from 'jolt-physics';
import type { ShapeDesc } from '../../core/types.js';
import type { JoltModule } from './loader.js';

/** Build a shape from settings; returns it with one reference held by the caller. */
function fromSettings(J: JoltModule, settings: Jolt.ShapeSettings, what: string): Jolt.Shape {
  settings.AddRef();
  const result = settings.Create();
  if (!result.IsValid()) {
    const msg = result.HasError() ? result.GetError().c_str() : 'unknown error';
    settings.Release();
    throw new Error(`jolt backend: cannot create ${what} shape: ${msg}`);
  }
  const shape = result.Get();
  shape.AddRef(); // ours
  settings.Release(); // frees the settings and the reference held by its cached result
  return shape;
}

export function makeShape(J: JoltModule, s: ShapeDesc, dynamic: boolean): Jolt.Shape {
  let shape: Jolt.Shape;
  switch (s.kind) {
    case 'capsule':
      shape = new J.CapsuleShape(s.halfHeight, s.radius);
      shape.AddRef();
      return shape;
    case 'sphere':
      shape = new J.SphereShape(s.radius);
      shape.AddRef();
      return shape;
    case 'box': {
      const he = new J.Vec3(s.halfExtents[0], s.halfExtents[1], s.halfExtents[2]);
      const convexRadius = Math.min(0.01, 0.5 * Math.min(s.halfExtents[0], s.halfExtents[1], s.halfExtents[2]));
      shape = new J.BoxShape(he, convexRadius);
      J.destroy(he);
      shape.AddRef();
      return shape;
    }
    case 'convexHull': {
      const settings = new J.ConvexHullShapeSettings();
      const v = new J.Vec3(0, 0, 0);
      for (let i = 0; i + 2 < s.points.length; i += 3) {
        v.Set(s.points[i]!, s.points[i + 1]!, s.points[i + 2]!);
        settings.mPoints.push_back(v);
      }
      J.destroy(v);
      shape = fromSettings(J, settings, 'convexHull');
      if (dynamic) {
        // The contract puts the centre of mass at the body origin; Jolt puts it at the hull centroid.
        const com = shape.GetCenterOfMass();
        const ox = com.GetX(), oy = com.GetY(), oz = com.GetZ();
        if (Math.hypot(ox, oy, oz) > 1e-6) {
          const off = new J.Vec3(-ox, -oy, -oz);
          const wrapped = new J.OffsetCenterOfMassShape(shape, off); // takes its own reference to `shape`
          J.destroy(off);
          wrapped.AddRef();
          shape.Release();
          shape = wrapped;
        }
      }
      return shape;
    }
    case 'mesh': {
      if (dynamic) throw new Error('jolt backend: mesh shapes are static only');
      const tris = new J.TriangleList();
      const nTri = Math.floor(s.indices.length / 3);
      tris.reserve(nTri);
      const a = new J.Vec3(0, 0, 0), b = new J.Vec3(0, 0, 0), c = new J.Vec3(0, 0, 0);
      const vtx = s.vertices;
      for (let t = 0; t < nTri; t++) {
        const i0 = s.indices[t * 3]! * 3, i1 = s.indices[t * 3 + 1]! * 3, i2 = s.indices[t * 3 + 2]! * 3;
        a.Set(vtx[i0]!, vtx[i0 + 1]!, vtx[i0 + 2]!);
        b.Set(vtx[i1]!, vtx[i1 + 1]!, vtx[i1 + 2]!);
        c.Set(vtx[i2]!, vtx[i2 + 1]!, vtx[i2 + 2]!);
        const tri = new J.Triangle(a, b, c);
        tris.push_back(tri);
        J.destroy(tri);
      }
      J.destroy(a);
      J.destroy(b);
      J.destroy(c);
      const settings = new J.MeshShapeSettings(tris);
      J.destroy(tris);
      return fromSettings(J, settings, 'mesh');
    }
    case 'heightField': {
      if (dynamic) throw new Error('jolt backend: heightField shapes are static only');
      const n = s.samples;
      if (!(n >= 2) || s.heights.length < n * n) throw new Error('jolt backend: heightField needs samples >= 2 and samples^2 heights');
      const settings = new J.HeightFieldShapeSettings();
      const cell = s.size / (n - 1);
      settings.mOffset.Set(-s.size / 2, 0, -s.size / 2);
      settings.mScale.Set(cell, 1, cell);
      // Jolt needs at least two whole blocks per axis. Keep the original spacing and
      // mark padding as holes so it cannot form a ledge beyond the +X and +Z edges.
      const block = 4;
      const m = Math.max(2 * block, Math.ceil(n / block) * block);
      const hole = J.HeightFieldShapeConstantValues.prototype.cNoCollisionValue;
      settings.mSampleCount = m;
      settings.mBlockSize = block;
      const arr = settings.mHeightSamples;
      arr.clear();
      arr.reserve(m * m);
      // Row-major, row = z, column = x: sample (x, z) sits at local (x*cell - size/2, h, z*cell - size/2).
      for (let z = 0; z < m; z++) {
        for (let x = 0; x < m; x++) arr.push_back(x < n && z < n ? s.heights[z * n + x]! : hole);
      }
      return fromSettings(J, settings, 'heightField');
    }
  }
}
