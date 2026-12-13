/**
 * Push tool: press on a body part, drag to aim (a 3D arrow grows from the hit point, its length shows
 * the impulse), release to apply. With Shift held at press the push is a sustained force while the
 * button is held. A press without a drag shoots along the camera ray (impulse) or pushes along it (Shift).
 */
import * as THREE from 'three';
import type { View } from './view';

export const AIM_SLOP_PX = 6;

export interface AimState {
  readonly bodyId: number;
  readonly point: THREE.Vector3;
  readonly sustained: boolean;
  /** Unit world direction, from the drag (or the camera ray before the drag starts). */
  direction: THREE.Vector3;
  dragged: boolean;
}

export class PushTool {
  private readonly arrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 0.3, 0xffe066, 0.08, 0.05);
  state: AimState | undefined;
  private startX = 0;
  private startY = 0;
  private readonly right = new THREE.Vector3();
  private readonly up = new THREE.Vector3();

  constructor(private readonly view: View) {
    this.arrow.visible = false;
    this.arrow.renderOrder = 20;
    for (const m of [this.arrow.line.material, this.arrow.cone.material] as THREE.Material[]) {
      m.depthTest = false;
      m.transparent = true;
    }
    view.scene.add(this.arrow);
  }

  /** Begin aiming at `point` on body `bodyId`; `cameraDir` is the camera ray direction used until a drag happens. */
  begin(bodyId: number, point: THREE.Vector3, cameraDir: THREE.Vector3, clientX: number, clientY: number, sustained: boolean, magnitude: number): void {
    this.startX = clientX;
    this.startY = clientY;
    this.state = { bodyId, point: point.clone(), sustained, direction: cameraDir.clone().normalize(), dragged: false };
    this.show(magnitude);
  }

  /** Update the aim from the pointer position. */
  drag(clientX: number, clientY: number, magnitude: number): void {
    const s = this.state;
    if (!s) return;
    const dx = clientX - this.startX;
    const dy = clientY - this.startY;
    if (!s.dragged && Math.hypot(dx, dy) < AIM_SLOP_PX) return;
    s.dragged = true;
    const m = this.view.camera.matrixWorld.elements;
    this.right.set(m[0]!, m[1]!, m[2]!);
    this.up.set(m[4]!, m[5]!, m[6]!);
    // Screen y grows downward; pull the arrow the way the pointer moved.
    s.direction.copy(this.right).multiplyScalar(dx).addScaledVector(this.up, -dy).normalize();
    this.show(magnitude);
  }

  /** Re-draw with a new magnitude (slider moved while aiming). */
  show(magnitude: number): void {
    const s = this.state;
    if (!s) return;
    const length = 0.15 + 0.6 * Math.min(1, magnitude / (s.sustained ? 300 : 300));
    this.arrow.position.copy(s.point);
    this.arrow.setDirection(s.direction);
    this.arrow.setLength(length, 0.08, 0.05);
    this.arrow.setColor(s.sustained ? 0xff7f50 : 0xffe066);
    this.arrow.visible = true;
  }

  /** Finish aiming and return the final aim (or undefined if none). */
  end(): AimState | undefined {
    const s = this.state;
    this.state = undefined;
    this.arrow.visible = false;
    return s;
  }

  dispose(): void {
    this.arrow.removeFromParent();
    this.arrow.dispose();
  }
}
