/** Debug overlays for one character: COM + velocity, capture point, support polygon, foot contacts. */
import * as THREE from 'three';
import type { SensorFrame } from '../../src/sensors/types';

const MAX_POLY = 16;

export interface OverlayFlags {
  com: boolean;
  capture: boolean;
  support: boolean;
  feet: boolean;
}

export class Overlays {
  readonly flags: OverlayFlags = { com: true, capture: true, support: true, feet: true };
  private readonly group = new THREE.Group();
  private readonly com = new THREE.Mesh(new THREE.SphereGeometry(0.045, 14, 10), new THREE.MeshBasicMaterial({ color: 0xff4d4d, depthTest: false }));
  private readonly vel = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), 1, 0xff4d4d, 0.08, 0.05);
  private readonly capture = new THREE.Mesh(new THREE.SphereGeometry(0.04, 14, 10), new THREE.MeshBasicMaterial({ color: 0x3dd6ff, depthTest: false }));
  private readonly captureLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]), new THREE.LineBasicMaterial({ color: 0x3dd6ff, depthTest: false }));
  private readonly poly: THREE.LineLoop;
  private readonly polyPos = new Float32Array(MAX_POLY * 3);
  private readonly footL = new THREE.Mesh(new THREE.SphereGeometry(0.03, 10, 8), new THREE.MeshBasicMaterial({ depthTest: false }));
  private readonly footR = new THREE.Mesh(new THREE.SphereGeometry(0.03, 10, 8), new THREE.MeshBasicMaterial({ depthTest: false }));
  private readonly tmp = new THREE.Vector3();

  constructor(scene: THREE.Scene) {
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(this.polyPos, 3));
    g.setDrawRange(0, 0);
    this.poly = new THREE.LineLoop(g, new THREE.LineBasicMaterial({ color: 0xffe066, depthTest: false }));
    this.poly.frustumCulled = false;
    this.captureLine.frustumCulled = false;
    for (const o of [this.com, this.vel, this.capture, this.captureLine, this.poly, this.footL, this.footR]) {
      o.renderOrder = 20;
      this.group.add(o);
    }
    scene.add(this.group);
  }

  update(s: SensorFrame | undefined): void {
    const f = this.flags;
    const ok = s !== undefined;
    this.com.visible = ok && f.com;
    this.vel.visible = ok && f.com;
    this.capture.visible = ok && f.capture;
    this.captureLine.visible = ok && f.capture;
    this.poly.visible = ok && f.support && s.supportCount > 0;
    this.footL.visible = ok && f.feet;
    this.footR.visible = ok && f.feet;
    if (!s) return;
    if (f.com) {
      this.com.position.set(s.com[0]!, s.com[1]!, s.com[2]!);
      const sp = Math.hypot(s.comVel[0]!, s.comVel[1]!, s.comVel[2]!);
      if (sp > 0.02) {
        this.vel.position.copy(this.com.position);
        this.vel.setDirection(this.tmp.set(s.comVel[0]!, s.comVel[1]!, s.comVel[2]!).normalize());
        this.vel.setLength(Math.min(2, sp * 0.5) + 0.01, 0.08, 0.05);
        this.vel.visible = true;
      } else this.vel.visible = false;
    }
    if (f.capture) {
      const c = s.capturePoint;
      const y = Number.isFinite(c[1]!) ? c[1]! : 0;
      this.capture.position.set(c[0]!, y + 0.02, c[2]!);
      const a = this.captureLine.geometry.getAttribute('position') as THREE.BufferAttribute;
      a.setXYZ(0, s.com[0]!, s.com[1]!, s.com[2]!);
      a.setXYZ(1, c[0]!, y + 0.02, c[2]!);
      a.needsUpdate = true;
    }
    if (f.support && s.supportCount > 0) {
      const n = Math.min(MAX_POLY, s.supportCount);
      const gy = (Number.isFinite(s.groundHeight) ? s.groundHeight : 0) + 0.012;
      for (let i = 0; i < n; i++) {
        this.polyPos[i * 3] = s.supportPolygon[i * 2]!;
        this.polyPos[i * 3 + 1] = gy;
        this.polyPos[i * 3 + 2] = s.supportPolygon[i * 2 + 1]!;
      }
      this.poly.geometry.setDrawRange(0, n);
      (this.poly.geometry.getAttribute('position') as THREE.BufferAttribute).needsUpdate = true;
    }
    if (f.feet) {
      for (const [m, foot] of [[this.footL, s.footL], [this.footR, s.footR]] as const) {
        m.position.set(foot.position[0]!, foot.position[1]!, foot.position[2]!);
        (m.material as THREE.MeshBasicMaterial).color.setHex(foot.contact ? 0x4cd964 : 0xff9500);
      }
    }
  }

  dispose(): void {
    this.group.removeFromParent();
    this.group.traverse((o) => {
      const m = o as THREE.Mesh;
      m.geometry?.dispose();
      const mat = m.material as THREE.Material | undefined;
      mat?.dispose();
    });
  }
}
