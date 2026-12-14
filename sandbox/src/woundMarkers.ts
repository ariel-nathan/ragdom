/**
 * Wound markers: a small dot on the body where each wound is, following the part. The module's only
 * "blood" (the host game draws the real thing). Bright red while it bleeds, dark red once it has stopped,
 * white when bandaged.
 */
import * as THREE from 'three';
import type { InjuryDirector } from '../../src/behaviours/library/injury/index';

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

  constructor(scene: THREE.Scene) {
    this.group.renderOrder = 12;
    scene.add(this.group);
  }

  update(directors: readonly InjuryDirector[]): void {
    let n = 0;
    for (const d of directors) {
      for (const w of d.wounds) {
        let m = this.meshes[n];
        if (!m) {
          m = new THREE.Mesh(geo, MATS.bleeding);
          this.meshes.push(m);
          this.group.add(m);
        }
        d.woundWorldPoint(w, this.p);
        m.position.set(this.p[0]!, this.p[1]!, this.p[2]!);
        m.material = w.bandaged ? MATS.bandaged : w.bleeding ? MATS.bleeding : MATS.stopped;
        m.visible = true;
        n++;
      }
    }
    for (let i = n; i < this.meshes.length; i++) this.meshes[i]!.visible = false;
  }

  dispose(): void {
    this.group.removeFromParent();
  }
}
