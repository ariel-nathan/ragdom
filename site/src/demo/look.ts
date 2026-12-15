/**
 * The look shared by the live demo (hero.ts) and the 3D replays of the feature panels (replay.ts): renderer settings,
 * lights, floor. Three.js only, so the replays do not pull in the physics.
 */
import * as THREE from 'three';

export const INK = 0x0c0b0a;
export const RED = 0xe5484d;

/** A faint 1 m grid on the floor, drawn into a canvas (no image files). */
function gridTexture(): THREE.CanvasTexture {
  const size = 256;
  const c = document.createElement('canvas');
  c.width = c.height = size;
  const g = c.getContext('2d')!;
  g.fillStyle = '#16130f';
  g.fillRect(0, 0, size, size);
  g.strokeStyle = 'rgba(238,220,192,0.10)';
  g.lineWidth = 2;
  g.strokeRect(0, 0, size, size);
  g.strokeStyle = 'rgba(238,220,192,0.04)';
  g.lineWidth = 1;
  g.beginPath(); g.moveTo(size / 2, 0); g.lineTo(size / 2, size); g.moveTo(0, size / 2); g.lineTo(size, size / 2); g.stroke();
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

/** A soft radial pool of light under the character (additive), also canvas-drawn. */
function poolTexture(): THREE.CanvasTexture {
  const size = 256;
  const c = document.createElement('canvas');
  c.width = c.height = size;
  const g = c.getContext('2d')!;
  const grad = g.createRadialGradient(size / 2, size / 2, 0, size / 2, size / 2, size / 2);
  grad.addColorStop(0, 'rgba(255,226,190,0.22)');
  grad.addColorStop(0.45, 'rgba(255,226,190,0.08)');
  grad.addColorStop(1, 'rgba(255,226,190,0)');
  g.fillStyle = grad;
  g.fillRect(0, 0, size, size);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

export function setupRenderer(renderer: THREE.WebGLRenderer): void {
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.05;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
}

export interface Look {
  readonly scene: THREE.Scene;
  readonly fog: THREE.FogExp2;
  readonly key: THREE.DirectionalLight;
  readonly floor: THREE.Mesh<THREE.PlaneGeometry, THREE.MeshStandardMaterial>;
  /** Move the lights and the pool of light to a point the camera looks at. */
  aim(target: THREE.Vector3): void;
}

/** Scene with a warm key light (the shadow), a cool rim from behind, a low fill, and the gridded floor. */
export function createLook(renderer: THREE.WebGLRenderer, shadowMap = 2048): Look {
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(INK);
  const fog = new THREE.FogExp2(INK, 0.085);
  scene.fog = fog;

  scene.add(new THREE.HemisphereLight(0xc9d6ff, 0x1c1510, 0.55));
  const key = new THREE.DirectionalLight(0xffe0bd, 2.9);
  key.castShadow = true;
  key.shadow.mapSize.set(shadowMap, shadowMap);
  key.shadow.camera.left = -2.6; key.shadow.camera.right = 2.6; key.shadow.camera.top = 2.6; key.shadow.camera.bottom = -2.6;
  key.shadow.camera.near = 0.5; key.shadow.camera.far = 16;
  key.shadow.bias = -0.0004; key.shadow.normalBias = 0.025;
  key.shadow.radius = 3;
  scene.add(key, key.target);
  const rim = new THREE.DirectionalLight(0x9fb8ff, 1.6);
  scene.add(rim, rim.target);
  const fill = new THREE.DirectionalLight(0xffc89a, 0.35);
  scene.add(fill, fill.target);

  const floorTex = gridTexture();
  floorTex.repeat.set(60, 60);
  floorTex.anisotropy = renderer.capabilities.getMaxAnisotropy();
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(60, 60), new THREE.MeshStandardMaterial({ map: floorTex, roughness: 0.94, metalness: 0 }));
  floor.rotation.x = -Math.PI / 2;
  floor.receiveShadow = true;
  scene.add(floor);
  const pool = new THREE.Mesh(new THREE.PlaneGeometry(7, 7), new THREE.MeshBasicMaterial({ map: poolTexture(), transparent: true, depthWrite: false, blending: THREE.AdditiveBlending }));
  pool.rotation.x = -Math.PI / 2;
  pool.position.y = 0.002;
  scene.add(pool);

  const aim = (target: THREE.Vector3): void => {
    key.position.set(target.x + 2.6, 6, target.z + 3.4); key.target.position.copy(target).setY(0);
    rim.position.set(target.x - 3.5, 3.2, target.z - 4.2); rim.target.position.copy(target);
    fill.position.set(target.x - 3, 1, target.z + 2); fill.target.position.copy(target);
    pool.position.x = target.x; pool.position.z = target.z;
  };
  return { scene, fog, key, floor, aim };
}
