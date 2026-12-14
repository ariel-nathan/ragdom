/**
 * Push gesture: press on a body part, drag to aim, release to push. The arrow grows from the hit point
 * in the drag direction; the drag length sets the strength (arrow length and colour show it). A press
 * without a drag shoots along the camera ray. With Shift held at press the push is a sustained force
 * while the button is held.
 */
import * as THREE from 'three';
import type { View } from './view';

export const AIM_SLOP_PX = 6;

const WEAK = new THREE.Color(0xffe066);
const STRONG = new THREE.Color(0xff4b3a);
const HOLD = new THREE.Color(0xff7f50);
const HIT_WEAK = new THREE.Color(0xf4f1ec);
const HIT_STRONG = new THREE.Color(0xd0101a);

export interface AimState {
  readonly bodyId: number;
  readonly point: THREE.Vector3;
  readonly sustained: boolean;
  /** Unit world direction, from the drag (or the camera ray before the drag starts). */
  direction: THREE.Vector3;
  dragged: boolean;
  /** Drag strength 0..1 (0 until the drag starts). */
  strength: number;
}

/** Drag length (px) for full strength: a share of the smaller window side, so small windows still reach it. */
function fullDragPx(): number {
  return Math.max(120, 0.4 * Math.min(window.innerWidth, window.innerHeight));
}

export class PushTool {
  private readonly arrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 0.3, 0xffe066, 0.08, 0.05);
  state: AimState | undefined;
  /** Hit tool: white-to-red arrow instead of the push's yellow-to-red. */
  hitStyle = false;
  private startX = 0;
  private startY = 0;
  private readonly right = new THREE.Vector3();
  private readonly up = new THREE.Vector3();
  private readonly colour = new THREE.Color();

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
  begin(bodyId: number, point: THREE.Vector3, cameraDir: THREE.Vector3, clientX: number, clientY: number, sustained: boolean): void {
    this.startX = clientX;
    this.startY = clientY;
    this.state = { bodyId, point: point.clone(), sustained, direction: cameraDir.clone().normalize(), dragged: false, strength: 0 };
    this.show();
  }

  /** Update the aim (direction and strength) from the pointer position. */
  drag(clientX: number, clientY: number): void {
    const s = this.state;
    if (!s) return;
    const dx = clientX - this.startX;
    const dy = clientY - this.startY;
    const len = Math.hypot(dx, dy);
    if (!s.dragged && len < AIM_SLOP_PX) return;
    s.dragged = true;
    s.strength = Math.min(1, len / fullDragPx());
    const m = this.view.camera.matrixWorld.elements;
    this.right.set(m[0]!, m[1]!, m[2]!);
    this.up.set(m[4]!, m[5]!, m[6]!);
    // Screen y grows downward; pull the arrow the way the pointer moved.
    s.direction.copy(this.right).multiplyScalar(dx).addScaledVector(this.up, -dy).normalize();
    this.show();
  }

  /** Draw the arrow for the current aim. Before a drag, `clickShare` (0..1) sets its length. */
  show(clickShare = 0.3): void {
    const s = this.state;
    if (!s) return;
    const t = s.dragged ? s.strength : clickShare;
    this.arrow.position.copy(s.point);
    this.arrow.setDirection(s.direction);
    this.arrow.setLength(0.12 + 0.75 * t, 0.08, 0.05);
    this.arrow.setColor(s.sustained ? HOLD : this.hitStyle ? this.colour.copy(HIT_WEAK).lerp(HIT_STRONG, t) : this.colour.copy(WEAK).lerp(STRONG, t));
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
