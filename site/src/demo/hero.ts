/**
 * The live demo in the hero (lazy chunk: three.js, the library, Jolt). One character with the binding's standard setup
 * (balance, injury, protective falls, walking and get-up, as in sandbox/examples/three-basic.ts), drawn with the
 * built-in ivory mannequin. Two tools on the body (shoot, shove), and buttons to drop it, make it walk and reset.
 *
 * Runs only while the hero is on screen and the tab is visible; the render quality (pixel ratio, shadows) follows the
 * measured frame time.
 */
import * as THREE from 'three';
import {
  CharacterPicker, DragAim, RagdomSim, RagdomSkin, addGround, dragImpulse, enableGetUp, enableWalking, push, shoot,
} from '../../../src/three/index';
import type { RagdomCharacter } from '../../../src/three/index';
import { partPointToWorld } from '../../../src/behaviours/bodyFrame';
import { POSE_STRIDE } from '../../../src/core/types';
import { RED, createLook, setupRenderer } from './look';

export interface HeroHost {
  readonly stage: HTMLElement;
  readonly live: HTMLElement;
  readonly hud: HTMLElement;
  readonly coarse: boolean;
  onReady(): void;
  onLost(why: string): void;
}

const SHOVE = 45;          // N·s: a click with the shove tool; a stagger the body recovers from (drag for more)
const WALK_SPEED = 1.3;    // m/s
const WALK_RADIUS = 2.4;   // the walk circles the origin at about this radius

const PART_WORDS: Record<string, string> = {
  pelvis: 'pelvis', spine_lumbar: 'lower back', spine_lower: 'abdomen', spine_thoracic: 'upper back', spine_upper: 'chest', neck: 'neck', head: 'head', clavicle: 'shoulder',
  upperarm: 'upper arm', forearm: 'forearm', hand: 'hand', thigh: 'thigh', shin: 'shin', foot: 'foot',
};
function partLabel(name: string): string {
  const side = name.endsWith('_l') ? 'left ' : name.endsWith('_r') ? 'right ' : '';
  const base = name.replace(/_(l|r)$/, '');
  return side + (PART_WORDS[base] ?? base);
}

export async function startHero(host: HeroHost): Promise<void> {
  const canvas = document.createElement('canvas');
  canvas.setAttribute('aria-label', 'Live simulation of a physically simulated mannequin. Use the buttons below to interact.');
  canvas.setAttribute('role', 'img');
  host.live.append(canvas);

  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' });
  setupRenderer(renderer);
  const look = createLook(renderer);
  const { scene, fog, key, floor } = look;
  const camera = new THREE.PerspectiveCamera(32, 1, 0.1, 80);

  // ---- ragdom ----
  const sim = await RagdomSim.create({ seed: (Date.now() % 100000) + 1 });
  addGround(sim.world);
  const hero: RagdomCharacter = sim.spawn({ position: [0, 0, 0], injury: { timeScale: 6 } });
  const walker = enableWalking(hero);
  enableGetUp(hero, { walker });
  RagdomSkin.create(hero, undefined, { parent: scene });
  const picker = new CharacterPicker(sim);
  const aim = new DragAim();

  // ---- wound markers and hit flashes ----
  const woundGeo = new THREE.SphereGeometry(0.02, 12, 8);
  const woundMat = new THREE.MeshBasicMaterial({ color: RED });
  const haloMat = new THREE.MeshBasicMaterial({ color: RED, transparent: true, opacity: 0.28, depthWrite: false });
  const woundGroup = new THREE.Group();
  scene.add(woundGroup);
  const woundMeshes: THREE.Mesh[] = [];
  const wp = new Float64Array(3);
  const updateWounds = (): void => {
    const ws = hero.wounds;
    for (let i = 0; i < ws.length; i++) {
      let m = woundMeshes[i];
      if (!m) {
        m = new THREE.Mesh(woundGeo, woundMat);
        const halo = new THREE.Mesh(woundGeo, haloMat);
        halo.scale.setScalar(2.2);
        m.add(halo);
        woundMeshes.push(m); woundGroup.add(m);
      }
      const w = ws[i]!;
      partPointToWorld(hero.rig, hero.frame, w.partIndex, w.local, wp, POSE_STRIDE);
      m.position.set(wp[0]!, wp[1]!, wp[2]!);
      m.visible = true;
    }
    for (let i = ws.length; i < woundMeshes.length; i++) woundMeshes[i]!.visible = false;
  };

  const flashes: { mesh: THREE.Mesh; age: number }[] = [];
  const ringGeo = new THREE.RingGeometry(0.03, 0.045, 32);
  const flash = (p: ArrayLike<number>, color = RED): void => {
    const mesh = new THREE.Mesh(ringGeo, new THREE.MeshBasicMaterial({ color, transparent: true, depthWrite: false, side: THREE.DoubleSide }));
    mesh.position.set(p[0]!, p[1]!, p[2]!);
    mesh.quaternion.copy(camera.quaternion);
    scene.add(mesh);
    flashes.push({ mesh, age: 0 });
  };

  const arrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.5, 0xeedcc0, 0.12, 0.07);
  arrow.visible = false;
  scene.add(arrow);

  // ---- HUD ----
  const hud = host.hud;
  const $ = (id: string): HTMLElement => document.getElementById(id)!;
  const status = $('status'), blood = $('blood');
  const walkBtn = hud.querySelector<HTMLButtonElement>('[data-act="walk"]')!;
  const log = (text: string, kind = ''): void => { status.textContent = text; status.dataset.kind = kind; };
  hero.on('hit', (e) => { if (e.kind === 'bullet') log(`shot: ${partLabel(e.part)}`, 'hit'); });
  hero.on('balanceLost', () => log('balance lost'));
  hero.on('balanceRecovered', () => log('balance recovered'));
  hero.on('fallStart', () => { if (getUpPlaying) return; log('falling'); });
  hero.on('fallSettled', () => log('down'));
  hero.on('stage', (e) => { if (e.to !== 'healthy') log(e.to, 'hit'); });
  hero.on('death', () => log('dead', 'hit'));
  hero.on('walkTakeover', () => log('physics takes over'));
  hero.on('walkResumed', (e) => { if (e.time > 1) log(walking ? 'walking' : 'standing'); });
  let getUpPlaying = false;
  let refused = '';
  hero.on('getUp', (e) => {
    if (e.phase === 'getUpStart') { getUpPlaying = true; refused = ''; log('getting up'); }
    else if (e.phase === 'getUpHandover' || e.phase === 'getUpInterrupted' || e.phase === 'getUpFailed') { getUpPlaying = false; if (e.phase === 'getUpHandover') log('standing'); }
    else if (e.phase === 'getUpRefused' && refused !== String(e.detail.reason)) { refused = String(e.detail.reason); log('stays down'); }
  });
  let lastBlood = -1;
  const updateHud = (): void => {
    const b = Math.round(hero.bloodShare * 100);
    if (b === lastBlood) return;
    lastBlood = b;
    blood.hidden = b <= 0;
    (blood.firstElementChild as HTMLElement).style.width = `${b}%`;
  };

  // ---- camera ----
  const target = new THREE.Vector3(0, 0.95, 0);
  const pelvisPos = new THREE.Vector3();
  let azimuth = 0.62, elevation = 0.16;
  const pel = hero.partIndex('pelvis');
  const tmp3: number[] = [0, 0, 0];
  const placeCamera = (dt: number): void => {
    hero.partPosition(pel, tmp3);
    pelvisPos.set(tmp3[0]!, tmp3[1]!, tmp3[2]!);
    const k = 1 - Math.exp(-dt * 3);
    target.x += (pelvisPos.x - target.x) * k;
    target.z += (pelvisPos.z - target.z) * k;
    const ty = THREE.MathUtils.clamp(pelvisPos.y * 0.75 + 0.25, 0.65, 3.2);
    target.y += (ty - target.y) * (1 - Math.exp(-dt * 2));
    // keep about 2.6 m of floor across the view on narrow screens
    const halfH = Math.tan(THREE.MathUtils.degToRad(camera.fov / 2));
    const dist = Math.max(5.0, 1.3 / (halfH * camera.aspect));
    fog.density = 0.085 * Math.min(1, 5.0 / dist);
    camera.position.set(
      target.x + Math.sin(azimuth) * Math.cos(elevation) * dist,
      target.y + Math.sin(elevation) * dist + 0.15,
      target.z + Math.cos(azimuth) * Math.cos(elevation) * dist,
    );
    camera.lookAt(target);
    look.aim(target);
  };

  // ---- quality ----
  const maxRatio = Math.min(window.devicePixelRatio || 1, 2);
  const RATIOS = [maxRatio, Math.min(maxRatio, 1.5), Math.min(maxRatio, 1.25), 1, 0.85, 0.7].filter((v, i, a) => a.indexOf(v) === i);
  let quality = 0;
  let shadows = true;
  let frameAvg = 1 / 60;
  let slowFor = 0, fastFor = 0;
  // levels 0 .. RATIOS.length - 1 lower the pixel ratio; one more level turns the shadows off
  const applyQuality = (): void => {
    renderer.setPixelRatio(RATIOS[Math.min(quality, RATIOS.length - 1)]!);
    const wantShadows = quality < RATIOS.length;
    if (wantShadows !== shadows) {
      shadows = wantShadows;
      key.castShadow = shadows;
      floor.material.needsUpdate = true;
    }
    resize();
  };
  const adapt = (dt: number): void => {
    frameAvg += (dt - frameAvg) * 0.05;
    if (frameAvg > 1 / 42) { slowFor += dt; fastFor = 0; } else if (frameAvg < 1 / 57) { fastFor += dt; slowFor = 0; } else { slowFor = 0; fastFor = 0; }
    if (slowFor > 1.5 && quality < RATIOS.length) { quality++; slowFor = 0; frameAvg = 1 / 50; applyQuality(); }
    if (fastFor > 8 && quality > 0) { quality--; fastFor = 0; applyQuality(); }
  };

  const resize = (): void => {
    const w = host.live.clientWidth, h = host.live.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    // put the figure right of the copy on wide screens, below it on narrow ones
    if (w / h > 1.15) camera.setViewOffset(w, h, -w * 0.16, h * 0.02, w, h);
    else camera.setViewOffset(w, h, 0, -h * 0.14, w, h);
    camera.updateProjectionMatrix();
  };
  const ro = new ResizeObserver(resize);
  ro.observe(host.live);

  // ---- actions ----
  let walking = false;
  let walkTimer = 0;
  const setWalking = (on: boolean): void => {
    walking = on;
    walkBtn.setAttribute('aria-pressed', String(on));
    if (on) { steer(); log('walking'); } else { walker.stop(); log('standing'); }
  };
  const steer = (): void => {
    hero.partPosition(pel, tmp3);
    const x = tmp3[0]!, z = tmp3[2]!;
    const r = Math.hypot(x, z);
    const ang = r > 0.05 ? Math.atan2(x, z) : 0;
    const heading = ang + Math.PI / 2 + THREE.MathUtils.clamp((r - WALK_RADIUS) * 0.9, -0.8, 0.8);
    walker.walk(WALK_SPEED, r > 0.05 ? heading : walker.walkHeading);
  };
  const drop = (h: number): void => {
    hero.partPosition(pel, tmp3);
    if (walking) setWalking(false);
    clearFlashes();
    hero.reset([tmp3[0]!, h, tmp3[2]!], walker.walkHeading);
    log(`dropped from ${h} m`);
  };
  const reset = (): void => {
    if (walking) setWalking(false);
    clearFlashes();
    hero.reset([0, 0, 0], 0);
    target.set(0, 0.95, 0);
    log('standing');
  };
  const clearFlashes = (): void => { for (const f of flashes) { scene.remove(f.mesh); (f.mesh.material as THREE.Material).dispose(); } flashes.length = 0; };

  const acts: Record<string, () => void> = { drop1: () => drop(1), drop3: () => drop(3), walk: () => setWalking(!walking), reset };
  for (const b of hud.querySelectorAll<HTMLButtonElement>('[data-act]')) b.addEventListener('click', () => acts[b.dataset.act!]?.());

  // the tool the pointer uses on the body
  let tool: 'shoot' | 'shove' = 'shoot';
  const toolBtns = [...hud.querySelectorAll<HTMLButtonElement>('[data-tool]')];
  const setTool = (t: 'shoot' | 'shove'): void => {
    tool = t;
    canvas.dataset.tool = t;
    for (const b of toolBtns) b.setAttribute('aria-pressed', String(b.dataset.tool === t));
  };
  for (const b of toolBtns) b.addEventListener('click', () => setTool(b.dataset.tool === 'shove' ? 'shove' : 'shoot'));
  setTool('shoot');

  // pointer: press on the body = the tool (shoot; shove: a click pushes away from the viewer, a drag aims); press elsewhere = orbit (mouse/pen)
  let orbit: { id: number; x: number; az: number } | undefined;
  const away = new THREE.Vector3();
  canvas.addEventListener('pointerdown', (e) => {
    if (e.button !== 0) return;
    const hit = picker.pickPointer(camera, canvas, e.clientX, e.clientY);
    if (hit && tool === 'shoot') {
      shoot(hit, { kind: 'bullet' });
      flash(hit.point);
    } else if (hit) {
      aim.begin(hit, e.clientX, e.clientY);
      canvas.setPointerCapture(e.pointerId);
    } else if (e.pointerType !== 'touch') {
      orbit = { id: e.pointerId, x: e.clientX, az: azimuth };
      canvas.setPointerCapture(e.pointerId);
      canvas.classList.add('grab');
    }
  });
  canvas.addEventListener('pointermove', (e) => {
    if (aim.active) {
      aim.drag(camera, e.clientX, e.clientY);
      if (aim.dragged) {
        arrow.visible = true;
        arrow.position.set(aim.hit.point[0], aim.hit.point[1], aim.hit.point[2]);
        arrow.setDirection(new THREE.Vector3(aim.direction[0], aim.direction[1], aim.direction[2]));
        arrow.setLength(0.25 + aim.strength * 0.9, 0.12, 0.07);
      }
    } else if (orbit && orbit.id === e.pointerId) {
      azimuth = orbit.az - (e.clientX - orbit.x) * 0.006;
    }
  });
  const endPointer = (e: PointerEvent, cancelled: boolean): void => {
    if (aim.active) {
      const a = aim.end()!;
      arrow.visible = false;
      if (!cancelled) {
        if (a.dragged) push(a.hit, dragImpulse(a.strength), a.direction);
        else {
          away.subVectors(target, camera.position).setY(0).normalize();
          push(a.hit, SHOVE, [away.x, 0.06, away.z]);
        }
        flash(a.hit.point, 0xeedcc0);
        log(`shoved: ${partLabel(a.hit.partName)}`);
      }
    }
    if (orbit && orbit.id === e.pointerId) { orbit = undefined; canvas.classList.remove('grab'); }
  };
  canvas.addEventListener('pointerup', (e) => endPointer(e, false));
  canvas.addEventListener('pointercancel', (e) => endPointer(e, true));

  // ---- loop: only while on screen and the tab is visible ----
  let onScreen = true;
  let running = false;
  let last = performance.now();
  const frame = (now: number): void => {
    const dt = Math.min((now - last) / 1000, 0.1);
    last = now;
    adapt(dt);
    if (walking) {
      walkTimer -= dt;
      if (walkTimer <= 0) { walkTimer = 0.2; if (walker.mode === 'animated') steer(); }
    }
    hero.update(dt);
    updateWounds();
    for (let i = flashes.length - 1; i >= 0; i--) {
      const f = flashes[i]!;
      f.age += dt;
      const s = 1 + f.age * 14;
      f.mesh.scale.setScalar(s);
      (f.mesh.material as THREE.MeshBasicMaterial).opacity = Math.max(0, 1 - f.age / 0.45);
      if (f.age > 0.45) { scene.remove(f.mesh); (f.mesh.material as THREE.Material).dispose(); flashes.splice(i, 1); }
    }
    placeCamera(dt);
    updateHud();
    renderer.render(scene, camera);
  };
  const setRunning = (): void => {
    const want = onScreen && !document.hidden && !lost;
    if (want === running) return;
    running = want;
    if (want) { last = performance.now(); renderer.setAnimationLoop(frame); }
    else renderer.setAnimationLoop(null);
  };
  const io = new IntersectionObserver((es) => { onScreen = es.some((e) => e.isIntersecting); setRunning(); }, { threshold: 0.02 });
  io.observe(host.stage);
  document.addEventListener('visibilitychange', setRunning);

  let lost = false;
  canvas.addEventListener('webglcontextlost', (e) => {
    e.preventDefault();
    lost = true;
    setRunning();
    host.onLost('The graphics context was lost (the GPU was reset or reclaimed by the browser).');
  });

  resize();
  applyQuality();
  placeCamera(1);
  // first frame, then reveal
  hero.update(1 / 60);
  updateHud();
  renderer.render(scene, camera);
  hud.hidden = false;
  log('standing');
  host.onReady();
  setRunning();
}
