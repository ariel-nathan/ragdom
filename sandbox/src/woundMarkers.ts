/**
 * Wound markers: a small dot on the body where each wound is, following the part. The module's only
 * "blood" (the host game draws the real thing). Bright red while it bleeds, dark red once it has stopped,
 * white when bandaged. Live (from the directors) and in the recording player (from the recorded marks).
 * Shown or hidden by the one "Wounds" switch.
 */
import * as THREE from 'three';
import type { InjuryDirector } from '../../src/behaviours/library/injury/index';
import { recWoundWorld, type RecWound } from './recordedWounds';
import { watchWoundsShown } from './woundsPref';

const geo = new THREE.SphereGeometry(0.02, 12, 8);
const MATS = {
  bleeding: new THREE.MeshBasicMaterial({ color: 0xe0201c }),
  stopped: new THREE.MeshBasicMaterial({ color: 0x5a0d0b }),
  bandaged: new THREE.MeshBasicMaterial({ color: 0xf2efe8 }),
};

export class WoundMarkers {
  private readonly group = new THREE.Group();
  private readonly meshes: THREE.Mesh[] = [];
  private readonly p = new Float64Array(3);
  private readonly unwatch: () => void;

  constructor(scene: THREE.Scene) {
    this.group.renderOrder = 12;
    scene.add(this.group);
    this.unwatch = watchWoundsShown((on) => { this.group.visible = on; });
  }

  /** Live: one dot per wound of every director. */
  update(directors: readonly InjuryDirector[]): void {
    let n = 0;
    for (const d of directors) {
      for (const w of d.wounds) this.put(n++, d.woundWorldPoint(w, this.p), w);
    }
    this.hideFrom(n);
  }

  /** Recording player: dots for the wounds at the playhead, placed with the frame's poses. */
  updateRecorded(wounds: readonly RecWound[], frame: Float32Array): void {
    let n = 0;
    for (const w of wounds) if (recWoundWorld(w, frame, this.p)) this.put(n++, this.p, w);
    this.hideFrom(n);
  }

  private put(i: number, p: Float64Array, w: { bandaged: boolean; bleeding: boolean }): void {
    let m = this.meshes[i];
    if (!m) {
      m = new THREE.Mesh(geo, MATS.bleeding);
      this.meshes.push(m);
      this.group.add(m);
    }
    m.position.set(p[0]!, p[1]!, p[2]!);
    m.material = w.bandaged ? MATS.bandaged : w.bleeding ? MATS.bleeding : MATS.stopped;
    m.visible = true;
  }

  private hideFrom(n: number): void {
    for (let i = n; i < this.meshes.length; i++) this.meshes[i]!.visible = false;
  }

  dispose(): void {
    this.unwatch();
    this.group.removeFromParent();
  }
}
