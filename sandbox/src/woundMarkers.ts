/**
 * Wound markers: a small dot on the body where each wound is, following the part. The module's only
 * "blood" (the host game draws the real thing). Bright red while it bleeds, dark red once it has stopped,
 * white when bandaged. While it bleeds the dot's size follows the bleed class (trickle small ... heavy large) and an
 * arterial bleed pulses fast (about 2 beats a second, on the sim / playback clock). Live (from the directors) and in the recording player (from the recorded marks).
 * Shown or hidden by the one "Wounds" switch.
 * With a skinned Body style (mannequin, model) the dot sits on the drawn skin, which is fuller than the physics shapes
 * (SkinLayer.skinPoint); with the shapes style, on the shape where the hit landed.
 */
import * as THREE from 'three';
import type { InjuryDirector } from '../../src/behaviours/library/injury/index';
import { recWoundWorld, type RecWound } from './recordedWounds';
import { watchWoundsShown } from './woundsPref';

/** The drawn body surface (sandbox/src/skin SkinLayer): body index of a part, and a point moved onto the skin. */
export interface SkinSurface {
  bodyOf(character: number, part: number): number;
  skinPoint(key: string, body: number, p: ArrayLike<number>, out: Float64Array): boolean;
}

const geo = new THREE.SphereGeometry(0.02, 12, 8);
/** Dot scale while bleeding, by bleed class ('' = unknown: older recordings). */
const CLASS_SCALE: Record<string, number> = { none: 0.8, trickle: 0.75, steady: 1, heavy: 1.35, arterial: 1.55, '': 1 };
const PULSE_HZ = 2;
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

  constructor(scene: THREE.Scene, private readonly skin?: SkinSurface) {
    this.group.renderOrder = 12;
    scene.add(this.group);
    this.unwatch = watchWoundsShown((on) => { this.group.visible = on; });
  }

  /** Live: one dot per wound of every director. */
  private time = 0;

  /** `time`: sim seconds (drives the arterial pulse). */
  update(directors: readonly InjuryDirector[], time = 0): void {
    this.time = time;
    let n = 0;
    directors.forEach((d, ci) => {
      for (const w of d.wounds) {
        d.woundWorldPoint(w, this.p);
        const body = this.skin ? this.skin.bodyOf(ci, w.partIndex) : -1;
        if (body >= 0) this.skin!.skinPoint(`L${ci}:${w.id}`, body, this.p, this.p);
        this.put(n++, this.p, w);
      }
    });
    this.hideFrom(n);
  }

  /** Recording player: dots for the wounds at the playhead, placed with the frame's poses. */
  updateRecorded(wounds: readonly RecWound[], frame: Float32Array, time = 0): void {
    this.time = time;
    let n = 0;
    for (const w of wounds) {
      if (!recWoundWorld(w, frame, this.p)) continue;
      this.skin?.skinPoint(`R${w.character}:${w.id}`, w.body, this.p, this.p);
      this.put(n++, this.p, w);
    }
    this.hideFrom(n);
  }

  private put(i: number, p: Float64Array, w: { bandaged: boolean; bleeding: boolean; bleedClass: string }): void {
    let m = this.meshes[i];
    if (!m) {
      m = new THREE.Mesh(geo, MATS.bleeding);
      this.meshes.push(m);
      this.group.add(m);
    }
    m.position.set(p[0]!, p[1]!, p[2]!);
    m.material = w.bandaged ? MATS.bandaged : w.bleeding ? MATS.bleeding : MATS.stopped;
    let k = w.bleeding ? (CLASS_SCALE[w.bleedClass] ?? 1) : 1;
    if (w.bleeding && w.bleedClass === 'arterial') k *= 1 + 0.35 * Math.max(0, Math.sin(2 * Math.PI * PULSE_HZ * this.time));
    m.scale.setScalar(k);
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
