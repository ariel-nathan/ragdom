import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { POSE_STRIDE as FRAME_STRIDE } from '../../src/core/types';
import { ConvexGeometry } from 'three/examples/jsm/geometries/ConvexGeometry.js';
import type { ShapeDesc } from '../../src/core/types';

/** What the view needs to draw a body. Both the live sim's BodyDesc and the replay's BodyView fit. */
export interface ViewBody {
  readonly id: number;
  readonly name: string;
  readonly role: 'character' | 'static' | 'prop';
  readonly character: number;
  readonly shape: ShapeDesc;
  readonly mass: number;
}

const BACKGROUND = 0x15181d;
// Left blue, right orange, centre green: the sides stay easy to tell apart in motion.
const HUE_LEFT = 0x4aa3ff;
const HUE_RIGHT = 0xff9a3c;
const HUE_CENTRE = 0x5fd08a;
const HUE_PROP = 0xc58bff;
const HUE_STATIC = 0x6b7280;
const MARKER_LIFETIME_MS = 1200;
/** Static boxes with a horizontal half-extent above this are drawn as a ground plane. */
const GROUND_PLANE_THRESHOLD = 20;

/** An extra drawing layer fed the same body list and frames as the View (e.g. sandbox/src/skin). */
export interface ViewLayer {
  setBodies(bodies: readonly ViewBody[]): void;
  update(frame: Float32Array): void;
  dispose(): void;
}

export interface PickResult {
  bodyId: number;
  point: THREE.Vector3;
  direction: THREE.Vector3;
}

interface Marker {
  group: THREE.Group;
  born: number;
  geometries: THREE.BufferGeometry[];
  materials: THREE.Material[];
}

function colourFor(body: ViewBody): number {
  if (body.role === 'static') return HUE_STATIC;
  if (body.role === 'prop') return HUE_PROP;
  if (/_l$/i.test(body.name)) return HUE_LEFT;
  if (/_r$/i.test(body.name)) return HUE_RIGHT;
  return HUE_CENTRE;
}

/** Shapes drawn as faceted meshes (flat shaded, double sided). */
function isFaceted(shape: ShapeDesc): boolean {
  return shape.kind === 'convexHull' || shape.kind === 'mesh' || shape.kind === 'heightField';
}

function boundsBoxGeometry(points: Float32Array): THREE.BufferGeometry {
  let mx = 0.05, my = 0.05, mz = 0.05;
  for (let i = 0; i + 2 < points.length; i += 3) {
    mx = Math.max(mx, Math.abs(points[i]!)); my = Math.max(my, Math.abs(points[i + 1]!)); mz = Math.max(mz, Math.abs(points[i + 2]!));
  }
  return new THREE.BoxGeometry(mx * 2, my * 2, mz * 2);
}

function heightFieldGeometry(samples: number, size: number, heights: Float32Array): THREE.BufferGeometry {
  // Row-major: row r runs along local Z, column c along local X; both span [-size/2, size/2].
  const n = Math.max(2, Math.floor(samples));
  const step = size / (n - 1);
  const pos = new Float32Array(n * n * 3);
  for (let r = 0; r < n; r++) {
    for (let c = 0; c < n; c++) {
      const o = (r * n + c) * 3;
      pos[o] = -size / 2 + c * step;
      pos[o + 1] = heights[r * n + c] ?? 0;
      pos[o + 2] = -size / 2 + r * step;
    }
  }
  const idx = new Uint32Array((n - 1) * (n - 1) * 6);
  let k = 0;
  for (let r = 0; r < n - 1; r++) {
    for (let c = 0; c < n - 1; c++) {
      const a = r * n + c, b = a + 1, d = a + n, e = d + 1;
      idx[k++] = a; idx[k++] = d; idx[k++] = b;
      idx[k++] = b; idx[k++] = d; idx[k++] = e;
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  g.setIndex(new THREE.BufferAttribute(idx, 1));
  g.computeVertexNormals();
  return g;
}

function geometryFor(shape: ShapeDesc): THREE.BufferGeometry {
  switch (shape.kind) {
    case 'capsule': return new THREE.CapsuleGeometry(shape.radius, shape.halfHeight * 2, 6, 16);
    case 'box': return new THREE.BoxGeometry(shape.halfExtents[0] * 2, shape.halfExtents[1] * 2, shape.halfExtents[2] * 2);
    case 'sphere': return new THREE.SphereGeometry(shape.radius, 20, 14);
    case 'convexHull': {
      const pts: THREE.Vector3[] = [];
      for (let i = 0; i + 2 < shape.points.length; i += 3) pts.push(new THREE.Vector3(shape.points[i]!, shape.points[i + 1]!, shape.points[i + 2]!));
      try {
        return new ConvexGeometry(pts);
      } catch {
        return boundsBoxGeometry(shape.points); // degenerate hull: show its bounds
      }
    }
    case 'mesh': {
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(shape.vertices, 3));
      g.setIndex(new THREE.BufferAttribute(shape.indices, 1));
      g.computeVertexNormals();
      return g;
    }
    case 'heightField': return heightFieldGeometry(shape.samples, shape.size, shape.heights);
  }
}

export class View {
  readonly renderer: THREE.WebGLRenderer;
  readonly scene = new THREE.Scene();
  readonly camera = new THREE.PerspectiveCamera(45, 1, 0.05, 300);
  readonly controls: OrbitControls;
  followEnabled = false;

  private meshes: THREE.Mesh[] = [];
  private pickables: THREE.Object3D[] = [];
  private pelvisId = -1;
  private readonly materials = new Map<number, THREE.MeshStandardMaterial>();
  private ownedGeometries: THREE.BufferGeometry[] = [];
  private readonly staticItems: THREE.Object3D[] = [];
  private readonly markers: Marker[] = [];
  private readonly sun = new THREE.DirectionalLight(0xffffff, 2.2);
  private readonly layers: ViewLayer[] = [];
  private characterShapesVisible = true;

  private readonly raycaster = new THREE.Raycaster();
  private readonly ndc = new THREE.Vector2();
  private readonly hits: THREE.Intersection[] = [];
  private readonly pickResult: PickResult = { bodyId: -1, point: new THREE.Vector3(), direction: new THREE.Vector3() };
  private readonly tmp = new THREE.Vector3();
  private readonly resizeHandler = () => this.resize();

  constructor(private readonly canvas: HTMLCanvasElement) {
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    this.scene.background = new THREE.Color(BACKGROUND);
    this.scene.fog = new THREE.Fog(BACKGROUND, 25, 80);

    this.scene.add(new THREE.HemisphereLight(0xcfe3ff, 0x2a2e36, 1.1));
    this.sun.position.set(4, 8, 5);
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    this.sun.shadow.bias = -0.0005;
    this.sun.shadow.normalBias = 0.02;
    this.scene.add(this.sun, this.sun.target);

    const grid = new THREE.GridHelper(100, 100, 0x3d4551, 0x2a3039);
    grid.position.y = 0.002;
    this.staticItems.push(grid);
    this.scene.add(grid);

    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.12;
    this.controls.maxPolarAngle = Math.PI * 0.499;
    this.controls.minDistance = 0.5;
    this.controls.maxDistance = 60;
    this.frameCharacter(0);

    window.addEventListener('resize', this.resizeHandler);
    this.resize();
  }

  /** Rebuild all meshes from the body list. Safe to call again when the sim is re-created. */
  setBodies(bodies: readonly ViewBody[]): void {
    this.clearBodies();
    let maxChar = 0;
    for (const body of bodies) {
      const mesh = this.buildMesh(body);
      this.scene.add(mesh);
      this.meshes[body.id] = mesh;
      if (body.role !== 'static') this.pickables.push(mesh);
      if (this.pelvisId < 0 && body.character === 0 && body.name === 'pelvis') this.pelvisId = body.id;
      maxChar = Math.max(maxChar, body.character);
    }
    if (this.pelvisId < 0) {
      const first = bodies.find((b) => b.character === 0 && b.role !== 'static') ?? bodies.find((b) => b.role !== 'static');
      this.pelvisId = first ? first.id : -1;
    }
    const half = 4 + 1.6 * maxChar;
    const cam = this.sun.shadow.camera;
    cam.left = -half; cam.right = half; cam.top = half; cam.bottom = -half;
    cam.near = 0.5; cam.far = 40;
    cam.updateProjectionMatrix();
    this.sun.target.position.set(0.8 * maxChar, 0, 0);
    this.sun.position.set(0.8 * maxChar + 4, 8, 5);
    for (const l of this.layers) l.setBodies(bodies);
  }

  /** Add a drawing layer (fed every setBodies/update; disposed with the View). */
  addLayer(layer: ViewLayer): void {
    this.layers.push(layer);
  }

  /** Show or hide the character shape meshes (they still move and stay pickable). */
  setCharacterShapesVisible(on: boolean): void {
    this.characterShapesVisible = on;
    for (const m of this.meshes) if (m && m.userData.role === 'character') m.visible = on;
  }

  private buildMesh(body: ViewBody): THREE.Mesh {
    const shape = body.shape;
    let geometry: THREE.BufferGeometry;
    let isGround = false;
    if (body.role === 'static' && shape.kind === 'box' && Math.max(shape.halfExtents[0], shape.halfExtents[2]) > GROUND_PLANE_THRESHOLD) {
      // Draw very large static boxes as a plane lying on the box's top face.
      const size = Math.min(2 * Math.max(shape.halfExtents[0], shape.halfExtents[2]), 400);
      geometry = new THREE.PlaneGeometry(size, size).rotateX(-Math.PI / 2).translate(0, shape.halfExtents[1], 0);
      isGround = true;
    } else {
      geometry = geometryFor(shape);
    }
    this.ownedGeometries.push(geometry);
    const colour = colourFor(body);
    const faceted = isFaceted(shape);
    const matKey = isGround ? -1 : faceted ? colour + 0x1000000 : colour;
    let material = this.materials.get(matKey);
    if (!material) {
      material = isGround
        ? new THREE.MeshStandardMaterial({ color: 0x1f242b, roughness: 1, metalness: 0 })
        : faceted
          ? new THREE.MeshStandardMaterial({ color: colour, roughness: 0.7, metalness: 0.05, flatShading: true, side: THREE.DoubleSide })
          : new THREE.MeshStandardMaterial({ color: colour, roughness: 0.55, metalness: 0.05 });
      this.materials.set(matKey, material);
    }
    const mesh = new THREE.Mesh(geometry, material);
    mesh.castShadow = !isGround;
    mesh.receiveShadow = true;
    mesh.matrixAutoUpdate = true;
    mesh.userData.bodyId = body.id;
    mesh.userData.role = body.role;
    if (body.role === 'character') mesh.visible = this.characterShapesVisible;
    return mesh;
  }

  private clearBodies(): void {
    for (const m of this.meshes) if (m) this.scene.remove(m);
    for (const g of this.ownedGeometries) g.dispose();
    for (const m of this.materials.values()) m.dispose();
    this.meshes = [];
    this.pickables = [];
    this.ownedGeometries = [];
    this.materials.clear();
    this.pelvisId = -1;
  }

  /** Copy transforms from a frame buffer into the meshes. No allocations. */
  update(frame: Float32Array): void {
    const meshes = this.meshes;
    for (let i = 0, n = meshes.length; i < n; i++) {
      const mesh = meshes[i];
      if (!mesh) continue;
      const o = i * FRAME_STRIDE;
      const x = frame[o]!;
      if (x !== x) continue; // skip NaN transforms rather than poisoning the scene
      mesh.position.set(x, frame[o + 1]!, frame[o + 2]!);
      mesh.quaternion.set(frame[o + 3]!, frame[o + 4]!, frame[o + 5]!, frame[o + 6]!);
    }
    for (const l of this.layers) l.update(frame);
    this.expireMarkers(performance.now());
  }

  /** Keep the orbit target on the pelvis, preserving the camera offset. */
  follow(): void {
    if (!this.followEnabled || this.pelvisId < 0) return;
    const mesh = this.meshes[this.pelvisId];
    if (!mesh) return;
    this.tmp.copy(mesh.position).sub(this.controls.target).multiplyScalar(0.25);
    this.controls.target.add(this.tmp);
    this.camera.position.add(this.tmp);
  }

  frameCharacter(index: number): void {
    // Characters are spaced along X; character 0 stands at the origin.
    const cx = index * 1.6;
    this.controls.target.set(cx, 1.1, 0);
    this.camera.position.set(cx + 2.2, 1.6, 3.4);
    this.controls.update();
  }

  /** World-space ray through a client pixel (for world.raycast). Returned vectors are reused. */
  rayFromClient(clientX: number, clientY: number): { origin: THREE.Vector3; direction: THREE.Vector3 } {
    const rect = this.canvas.getBoundingClientRect();
    this.ndc.set(((clientX - rect.left) / rect.width) * 2 - 1, -((clientY - rect.top) / rect.height) * 2 + 1);
    this.raycaster.setFromCamera(this.ndc, this.camera);
    return { origin: this.raycaster.ray.origin, direction: this.raycaster.ray.direction };
  }

  /**
   * Raycast against character/prop meshes. The returned object is reused between
   * calls; copy anything you need to keep.
   */
  pick(clientX: number, clientY: number): PickResult | null {
    const rect = this.canvas.getBoundingClientRect();
    this.ndc.set(((clientX - rect.left) / rect.width) * 2 - 1, -((clientY - rect.top) / rect.height) * 2 + 1);
    this.raycaster.setFromCamera(this.ndc, this.camera);
    this.hits.length = 0;
    this.raycaster.intersectObjects(this.pickables, false, this.hits);
    const hit = this.hits[0];
    if (!hit) return null;
    this.pickResult.bodyId = hit.object.userData.bodyId as number;
    this.pickResult.point.copy(hit.point);
    this.pickResult.direction.copy(this.raycaster.ray.direction);
    return this.pickResult;
  }

  /** Short-lived marker: small sphere at the hit point plus a line along the impulse. */
  addMarker(point: THREE.Vector3, direction: THREE.Vector3, magnitude: number): void {
    const length = 0.15 + 0.6 * Math.min(1, magnitude / 300);
    const sphereGeo = new THREE.SphereGeometry(0.025, 12, 8);
    const sphereMat = new THREE.MeshBasicMaterial({ color: 0xffe066, transparent: true, depthTest: false });
    const sphere = new THREE.Mesh(sphereGeo, sphereMat);
    const lineGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(0, 0, 0),
      direction.clone().normalize().multiplyScalar(length),
    ]);
    const lineMat = new THREE.LineBasicMaterial({ color: 0xffe066, transparent: true, depthTest: false });
    const line = new THREE.Line(lineGeo, lineMat);
    const group = new THREE.Group();
    group.position.copy(point);
    group.renderOrder = 10;
    sphere.renderOrder = 10;
    line.renderOrder = 10;
    group.add(sphere, line);
    this.scene.add(group);
    this.markers.push({ group, born: performance.now(), geometries: [sphereGeo, lineGeo], materials: [sphereMat, lineMat] });
  }

  private expireMarkers(now: number): void {
    for (let i = this.markers.length - 1; i >= 0; i--) {
      const m = this.markers[i]!;
      const age = now - m.born;
      if (age >= MARKER_LIFETIME_MS) {
        this.disposeMarker(m);
        this.markers.splice(i, 1);
      } else {
        const opacity = 1 - age / MARKER_LIFETIME_MS;
        for (const mat of m.materials) mat.opacity = opacity;
      }
    }
  }

  private disposeMarker(m: Marker): void {
    this.scene.remove(m.group);
    for (const g of m.geometries) g.dispose();
    for (const mat of m.materials) mat.dispose();
  }

  render(): void {
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  resize(): void {
    const w = Math.max(1, window.innerWidth);
    const h = Math.max(1, window.innerHeight);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  dispose(): void {
    window.removeEventListener('resize', this.resizeHandler);
    for (const m of this.markers) this.disposeMarker(m);
    this.markers.length = 0;
    for (const l of this.layers) l.dispose();
    this.layers.length = 0;
    this.clearBodies();
    for (const item of this.staticItems) {
      this.scene.remove(item);
      (item as THREE.GridHelper).geometry?.dispose();
      const mat = (item as THREE.GridHelper).material as THREE.Material | THREE.Material[] | undefined;
      if (Array.isArray(mat)) mat.forEach((x) => x.dispose());
      else mat?.dispose();
    }
    this.controls.dispose();
    this.sun.shadow.map?.dispose();
    this.renderer.dispose();
  }
}
