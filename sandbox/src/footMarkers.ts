/**
 * Footstep markers drawn on the ground from behaviour events:
 *   `step`     { foot, x, z, length }  -> hollow ring at the TARGET (cyan)
 *   `footDown` { foot, x, z }          -> filled disc at the ACTUAL landing (orange) joined to its target by a line
 * Live mode feeds events as they happen; replay mode recomputes the set from the recording's events.
 * Markers carry a text label (left/right foot) in their tooltip-less form: L / R letters are encoded by
 * shape (ring = target, disc = landing) and a small bar on the right foot so colour is never the only cue.
 */
import * as THREE from 'three';

const LIFETIME = 5; // simulated seconds
const LIFT = 0.012;

export interface FootEvent {
  readonly type: 'step' | 'footDown';
  readonly foot: 'l' | 'r';
  readonly x: number;
  readonly z: number;
  /** Ground height at (x, z). */
  readonly y: number;
  /** Simulation time of the event (s). */
  readonly time: number;
}

interface Marker {
  readonly time: number;
  readonly objects: THREE.Object3D[];
}

const targetGeo = new THREE.RingGeometry(0.045, 0.065, 24).rotateX(-Math.PI / 2);
const landGeo = new THREE.CircleGeometry(0.04, 20).rotateX(-Math.PI / 2);
const barGeo = new THREE.PlaneGeometry(0.1, 0.012).rotateX(-Math.PI / 2);
const targetMat = new THREE.MeshBasicMaterial({ color: 0x56b4e9, side: THREE.DoubleSide, depthTest: false, transparent: true });
const landMat = new THREE.MeshBasicMaterial({ color: 0xe69f00, side: THREE.DoubleSide, depthTest: false, transparent: true });
const lineMat = new THREE.LineBasicMaterial({ color: 0xffffff, depthTest: false, transparent: true, opacity: 0.7 });

export class FootMarkers {
  private readonly group = new THREE.Group();
  private markers: Marker[] = [];
  private lastTarget: { l?: FootEvent; r?: FootEvent } = {};
  /** Landing error (m) of the most recent footDown with a known target; NaN before the first. */
  lastLandingError = Number.NaN;

  constructor(scene: THREE.Scene) {
    scene.add(this.group);
  }

  /** Show or hide the markers (they keep being collected while hidden). */
  set visible(on: boolean) {
    this.group.visible = on;
  }

  add(e: FootEvent): void {
    const objects: THREE.Object3D[] = [];
    if (e.type === 'step') {
      const ring = new THREE.Mesh(targetGeo, targetMat);
      ring.position.set(e.x, e.y + LIFT, e.z);
      ring.renderOrder = 15;
      objects.push(ring);
      if (e.foot === 'r') objects.push(this.bar(e));
      this.lastTarget[e.foot] = e;
    } else {
      const disc = new THREE.Mesh(landGeo, landMat);
      disc.position.set(e.x, e.y + LIFT, e.z);
      disc.renderOrder = 16;
      objects.push(disc);
      if (e.foot === 'r') objects.push(this.bar(e));
      const t = this.lastTarget[e.foot];
      if (t) {
        const g = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(t.x, t.y + LIFT, t.z), new THREE.Vector3(e.x, e.y + LIFT, e.z)]);
        const line = new THREE.Line(g, lineMat);
        line.renderOrder = 15;
        objects.push(line);
        this.lastLandingError = Math.hypot(e.x - t.x, e.z - t.z);
      }
    }
    for (const o of objects) this.group.add(o);
    this.markers.push({ time: e.time, objects });
  }

  /** The right foot gets a small bar next to its marker so left and right differ by shape, not only position. */
  private bar(e: FootEvent): THREE.Mesh {
    const m = new THREE.Mesh(barGeo, e.type === 'step' ? targetMat : landMat);
    m.position.set(e.x, e.y + LIFT, e.z + 0.085);
    m.renderOrder = 15;
    return m;
  }

  /** Drop markers older than the lifetime. */
  update(simTime: number): void {
    if (this.markers.length === 0) return;
    const keep: Marker[] = [];
    for (const m of this.markers) {
      if (simTime - m.time > LIFETIME || simTime < m.time) this.drop(m);
      else keep.push(m);
    }
    this.markers = keep;
  }

  clear(): void {
    for (const m of this.markers) this.drop(m);
    this.markers = [];
    this.lastTarget = {};
    this.lastLandingError = Number.NaN;
  }

  /** Replay: show exactly the markers of the events in the window ending at `time`. */
  setEvents(events: readonly FootEvent[], time: number): void {
    this.clear();
    for (const e of events) if (e.time <= time && time - e.time <= LIFETIME) this.add(e);
  }

  private drop(m: Marker): void {
    for (const o of m.objects) {
      this.group.remove(o);
      if (o instanceof THREE.Line) o.geometry.dispose();
    }
  }

  dispose(): void {
    this.clear();
    this.group.removeFromParent();
  }
}
