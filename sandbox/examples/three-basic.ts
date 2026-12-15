/**
 * Minimal Three.js example: ground, one character, click to shoot, P to push, W to walk.
 * Uses only the public binding (src/three), no model: the character is drawn with the built-in mannequin.
 */
import * as THREE from 'three';
import {
  CharacterPicker, RagdomDebugView, RagdomSim, RagdomSkin, addGround, enableGetUp, enableWalking, push, shoot,
} from '../../src/three/index';

async function main(): Promise<void> {
  const canvas = document.getElementById('view') as HTMLCanvasElement;
  const status = document.getElementById('status') as HTMLElement;

  // Three.js scene
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x1b1f26);
  const camera = new THREE.PerspectiveCamera(40, 1, 0.1, 100);
  camera.position.set(2.4, 1.5, 4.2);
  camera.lookAt(0, 0.9, 0);
  scene.add(new THREE.HemisphereLight(0xdde8ff, 0x303642, 1.2));
  const sun = new THREE.DirectionalLight(0xffffff, 2.2);
  sun.position.set(3, 6, 4);
  sun.castShadow = true;
  scene.add(sun);
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(60, 60), new THREE.MeshStandardMaterial({ color: 0x59606b }));
  floor.rotation.x = -Math.PI / 2;
  floor.receiveShadow = true;
  scene.add(floor);

  // ragdom: a world with a ground collider and one character
  const sim = await RagdomSim.create({ seed: 1 });
  addGround(sim.world); // a flat collider at y = 0 (the floor mesh above is only the picture)
  const hero = sim.spawn({ position: [0, 0, 0] });
  const walker = enableWalking(hero);
  enableGetUp(hero, { walker });
  const skin = RagdomSkin.create(hero, undefined, { parent: scene }); // no model given: the built-in mannequin
  const debug = new RagdomDebugView(hero, { parent: scene });
  debug.object.visible = false;
  const picker = new CharacterPicker(sim);

  hero.on('wound', (e) => { status.textContent = `wound: ${e.wound.part}`; });
  hero.on('balanceLost', () => { status.textContent = 'balance lost'; });
  hero.on('fallSettled', () => { status.textContent = 'down'; });
  hero.on('getUp', (e) => { status.textContent = `get up: ${e.phase}`; });
  hero.on('death', () => { status.textContent = 'dead (R to reset)'; });

  // input
  canvas.addEventListener('pointerdown', (ev) => {
    const hit = picker.pickPointer(camera, canvas, ev.clientX, ev.clientY);
    if (hit) shoot(hit, { kind: 'bullet' });
  });
  let walking = false;
  addEventListener('keydown', (ev) => {
    const key = ev.key.toLowerCase();
    if (key === 'p') {
      // shove from the camera side: the character is pushed away from the viewer
      const hit = picker.pickPointer(camera, canvas, innerWidth / 2, innerHeight * 0.45);
      const d = new THREE.Vector3().subVectors(new THREE.Vector3(0, 1, 0), camera.position).setY(0).normalize();
      if (hit) push(hit, 120, [d.x, 0.1, d.z]);
      else hero.push('spine_upper', [d.x * 120, 10, d.z * 120]);
    } else if (key === 'w') {
      walking = !walking;
      if (walking) walker.walk(1.3); else walker.stop();
      status.textContent = walking ? 'walking' : 'standing';
    } else if (key === 'r') {
      hero.reset([0, 0, 0], 0);
      walking = false;
      status.textContent = 'reset';
    } else if (key === 'd') {
      debug.object.visible = !debug.object.visible;
      skin.visible = !debug.object.visible;
    }
  });

  const resize = (): void => {
    renderer.setSize(innerWidth, innerHeight, false);
    camera.aspect = innerWidth / innerHeight;
    camera.updateProjectionMatrix();
  };
  addEventListener('resize', resize);
  resize();

  // one call per frame: fixed steps, render interpolation, skin and debug view updates
  let last = performance.now();
  renderer.setAnimationLoop((now: number) => {
    const dt = Math.min((now - last) / 1000, 0.1);
    last = now;
    hero.update(dt);
    renderer.render(scene, camera);
  });
}

void main();
