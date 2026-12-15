/**
 * 3D replay of the recorded clips in the feature panels (lazy chunk: three.js and the library's mannequin, no
 * physics). The same body and light as the live demo. One WebGL renderer is shared by every panel: a panel's frame is
 * rendered off screen and copied into that panel's own 2D canvas, so the page holds two WebGL contexts at most.
 */
import * as THREE from 'three';
import { RagdomSkin, RagdomSkinSource } from '../../../src/three/skin';
import type { RagdomCharacter } from '../../../src/three/character';
import { defaultHumanoid } from '../../../src/rig/variants';
import type { ClipMeta } from '../clipcodec';
import { PART } from '../player2d';
import type { ClipPlayer, Draw3D } from '../player2d';
import { RED, createLook, setupRenderer } from './look';

const FOV = 32;
const ELEVATION = 0.16;

export function createReplay(): Draw3D {
  const glCanvas = document.createElement('canvas');
  const renderer = new THREE.WebGLRenderer({ canvas: glCanvas, antialias: true, powerPreference: 'high-performance' });
  setupRenderer(renderer);
  renderer.setPixelRatio(1);
  const look = createLook(renderer, 1024);
  const camera = new THREE.PerspectiveCamera(FOV, 1, 0.1, 80);

  // the mannequin, posed from clip frames instead of a simulated character
  const def = defaultHumanoid();
  const P = def.parts.length;
  const body = { rig: { def, partCount: P }, addView() {}, removeView() {} } as unknown as RagdomCharacter;
  const skin = new RagdomSkin(body, RagdomSkinSource.mannequin(def), { parent: look.scene }, true);

  const woundGeo = new THREE.SphereGeometry(0.02, 12, 8);
  const woundMat = new THREE.MeshBasicMaterial({ color: RED });
  const haloMat = new THREE.MeshBasicMaterial({ color: RED, transparent: true, opacity: 0.28, depthWrite: false });
  const wounds: THREE.Mesh[] = [];
  const wound = (i: number): THREE.Mesh => {
    let m = wounds[i];
    if (!m) {
      m = new THREE.Mesh(woundGeo, woundMat);
      const halo = new THREE.Mesh(woundGeo, haloMat);
      halo.scale.setScalar(2.2);
      m.add(halo);
      wounds[i] = m;
      look.scene.add(m);
    }
    return m;
  };

  let lost = false;
  glCanvas.addEventListener('webglcontextlost', (e) => { e.preventDefault(); lost = true; });
  glCanvas.addEventListener('webglcontextrestored', () => { lost = false; });

  const target = new THREE.Vector3();
  const right = new THREE.Vector3(), up = new THREE.Vector3(), back = new THREE.Vector3(), v = new THREE.Vector3();
  const tanHalf = Math.tan(THREE.MathUtils.degToRad(FOV / 2));

  /** A still camera that frames the whole clip, or one that tracks the body ('follow'). */
  const place = (player: ClipPlayer, meta: ClipMeta, aspect: number): void => {
    const az = meta.azimuth, b = meta.bounds;
    back.set(Math.sin(az) * Math.cos(ELEVATION), Math.sin(ELEVATION), Math.cos(az) * Math.cos(ELEVATION));
    right.set(Math.cos(az), 0, -Math.sin(az));
    up.crossVectors(back, right);
    let dist: number;
    if (meta.camera === 'follow') {
      target.set(player.follow.x, 0.9, player.follow.z);
      dist = Math.max(5.4, 1.5 / (tanHalf * aspect));
    } else {
      target.set((b[0]! + b[3]!) / 2, Math.max(0.9, b[4]! / 2), (b[2]! + b[5]!) / 2);
      let halfW = 0.6, halfH = 0.95, depth = 0;
      for (let i = 0; i < 8; i++) {
        v.set(i & 1 ? b[3]! : b[0]!, i & 2 ? b[4]! : 0, i & 4 ? b[5]! : b[2]!).sub(target);
        halfW = Math.max(halfW, Math.abs(v.dot(right)));
        halfH = Math.max(halfH, Math.abs(v.dot(up)));
        depth = Math.max(depth, v.dot(back));
      }
      dist = Math.max(halfH / tanHalf, halfW / (tanHalf * aspect)) * 1.06 + depth;
    }
    camera.aspect = aspect;
    camera.updateProjectionMatrix();
    camera.position.copy(target).addScaledVector(back, dist);
    camera.lookAt(target);
    look.fog.density = 0.085 * Math.min(1, 5.0 / dist);
    look.aim(target);
    // the shadow covers the ground the clip crosses
    const reach = meta.camera === 'follow' ? 2.6 : Math.max(2.6, (b[3]! - b[0]!) / 2 + 1.2, (b[5]! - b[2]!) / 2 + 1.2);
    const sc = look.key.shadow.camera;
    if (sc.right !== reach) { sc.left = -reach; sc.right = reach; sc.top = reach; sc.bottom = -reach; sc.updateProjectionMatrix(); }
  };

  return (player, ctx, meta, pose, markers) => {
    const W = ctx.canvas.width, H = ctx.canvas.height;
    if (lost || W < 2 || H < 2) return;
    if (glCanvas.width !== W || glCanvas.height !== H) renderer.setSize(W, H, false);
    place(player, meta, W / H);
    skin.update(pose);
    for (let k = 0; k < wounds.length || k < markers; k++) {
      const m = wound(k);
      m.visible = k < markers;
      if (m.visible) { const o = P * PART + k * 3; m.position.set(pose[o]!, pose[o + 1]!, pose[o + 2]!); }
    }
    renderer.render(look.scene, camera);
    ctx.clearRect(0, 0, W, H);
    ctx.drawImage(glCanvas, 0, 0);
  };
}
