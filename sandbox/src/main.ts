import './style.css';
import * as THREE from 'three';
import { POSE_STRIDE } from '../../src/core/types';
import type { QueryHit } from '../../src/backend/types';
import type { BodyView } from '../../src/world/types';
import { createWorld } from '../../src/world/index';
import { ALL_SCENARIOS } from '../../src/harness/scenarios/index';
import { runScenario } from '../../src/harness/runner';
import { encodeRecording } from '../../src/harness/serialize';
import type { Recording } from '../../src/harness/types';
import { Loop } from './loop';
import { LiveSession, WALK_TURN, parseArms, parseFalls } from './liveWorld';
import { BehavioursPanel } from './behavioursPanel';
import { FootMarkers } from './footMarkers';
import { PushTool } from './pushTool';
import { LIVE_SERIES, StripChart } from './stripChart';
import { parseBalanceImpl, setBalanceImpl } from '../../src/harness/scenarios/phase2/balanceImpl';
import type { BalanceImpl } from '../../src/harness/scenarios/phase2/balanceImpl';
import { TERRAIN_PRESETS } from '../../src/harness/scenarios/terrain';
import type { TerrainPreset } from '../../src/harness/scenarios/terrain';
import { Overlays } from './overlays';
import { SPEEDS, Ui } from './ui';
import { KIND_WORDS, TOOLS, partWord, severityWord, strengthWord } from './words';
import { WoundMarkers } from './woundMarkers';
import { HandsPlay } from './handsPanel';
import { setWoundsShown, woundsShown } from './woundsPref';
import { View } from './view';
import { installBodySkins, skinLayerOf } from './skin/index';
import { ReplayApp, installDropTarget, liveUrl, loadRecording } from './replay';
import type { LoadedRecording, ReplaySource } from './replay';

const params = new URLSearchParams(location.search);
const intParam = (name: string, fallback: number): number => {
  const v = Number.parseInt(params.get(name) ?? '', 10);
  return Number.isFinite(v) && v > 0 ? v : fallback;
};

const CLICK_SLOP_PX = 4;
const HUD_INTERVAL_MS = 200;

function showBannerText(message: string, detail?: string): void {
  const banner = document.getElementById('banner');
  if (!banner) return;
  banner.replaceChildren(document.createTextNode(message));
  if (detail) {
    const small = document.createElement('small');
    small.textContent = detail;
    banner.appendChild(small);
  }
  banner.hidden = false;
}

let replayApp: ReplayApp | undefined;

/** Switch the page to replay mode showing `loaded`. `beforeShow` runs first (e.g. to stop the live sim). */
function showReplay(canvas: HTMLCanvasElement, view: View, loaded: LoadedRecording, beforeShow?: () => void): void {
  beforeShow?.();
  replayApp ??= new ReplayApp(canvas, view, () => { location.href = liveUrl(); });
  const banner = document.getElementById('banner');
  if (banner) banner.hidden = true;
  replayApp.show(loaded);
}

/** Load a recording from a source and switch to replay mode (the source is decoded before `beforeShow`). */
async function enterReplay(canvas: HTMLCanvasElement, view: View, source: ReplaySource, beforeShow?: () => void): Promise<void> {
  showReplay(canvas, view, await loadRecording(source), beforeShow);
}

/** `?replay=<url>`: no live sim at all. */
async function runReplayOnly(canvas: HTMLCanvasElement, url: string): Promise<void> {
  const view = new View(canvas);
  installBodySkins(view);
  window.addEventListener('pagehide', () => view.dispose());
  installDropTarget((file) => { enterReplay(canvas, view, { file }).catch((e) => showBannerText('Could not load recording', String(e instanceof Error ? e.message : e))); });
  try {
    await enterReplay(canvas, view, { url });
  } catch (err) {
    console.error(err);
    showBannerText('Could not load recording', err instanceof Error ? err.message : String(err));
  }
}

function download(name: string, bytes: Uint8Array): void {
  const url = URL.createObjectURL(new Blob([bytes as BlobPart], { type: 'application/octet-stream' }));
  const a = document.createElement('a');
  a.href = url;
  a.download = name;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

async function main(): Promise<void> {
  const canvas = document.getElementById('view') as HTMLCanvasElement;
  const replayUrl = params.get('replay');
  if (replayUrl) {
    await runReplayOnly(canvas, replayUrl);
    return;
  }

  const toneParam = Number.parseFloat(params.get('tone') ?? params.get('muscle') ?? '');
  const initialTone = Number.isFinite(toneParam) ? Math.min(2, Math.max(0, toneParam)) : 1;
  const seed = intParam('seed', 1);
  const terrainParam = params.get('terrain') ?? 'flat';
  const terrain = (TERRAIN_PRESETS as readonly string[]).includes(terrainParam) ? (terrainParam as TerrainPreset) : 'flat';
  const balanceParam = (params.get('balance') ?? 'B').trim();
  const balance = balanceParam !== '0';
  const balanceImpl: BalanceImpl = parseBalanceImpl(balanceParam) ?? 'B';
  setBalanceImpl(balanceImpl); // the panel's scenario runner uses the same implementation

  let selected = 0;
  const togglePause = (): void => { if (!stopped) { loop.paused = !loop.paused; ui.setPaused(loop.paused); } };
  /** One frame forward; pauses first when running (stepping only makes sense while paused). */
  const stepFrame = (): void => {
    if (stopped) return;
    if (!loop.paused) { loop.paused = true; ui.setPaused(true); }
    loop.stepOnce();
  };
  const resetAll = (): void => { if (!stopped) { session.reset(); markers.clear(); strip.clear(); loop.clearTimings(); ui.setWalkCommand(0); } };
  /** Walk the selected character along its walk heading at `v` m/s (0 = stop; A / D turn it). */
  const walkAt = (v: number): void => { if (stopped || !session.walking) return; session.setWalk(selected, v); ui.setWalkCommand(v); };
  const setSpeed = (s: number): void => { loop.timeScale = s; ui.setSpeed(s); };
  const ui = new Ui(
    {
      onTogglePause: togglePause,
      onStep: stepFrame,
      onReset: resetAll,
      onTimeScale: setSpeed,
      onFollow: (on) => { view.followEnabled = on; },
      onTone: (t) => session.setTone(t),
      onPin: (on) => session.setPinned(on),
      onSelect: (i) => { selected = i; },
      onOverlay: (f) => Object.assign(overlays.flags, f),
      onFootsteps: (on) => { markers.visible = on; },
      onBandage: () => { if (!stopped) session.bandage(selected); },
      onHeal: () => { if (!stopped) session.heal(selected); },
      onBleedTimeScale: (x) => session.setBleedTimeScale(x),
      onFreezeInjury: (on) => session.setInjuryFrozen(on),
      onFalls: (choice) => { const f = parseFalls(choice); if (f && !stopped) { session.setFalls(f); markers.clear(); strip.clear(); } },
      onWalking: (on) => { if (stopped) return; session.setWalking(on); ui.setWalking(session.walking); ui.setWalkCommand(0); markers.clear(); strip.clear(); },
      onWalk: (v) => walkAt(v),
      onDrop: (h) => { if (!stopped) { session.drop(selected, h); markers.clear(); strip.clear(); ui.setWalkCommand(0); } },
      onTire: (on) => { if (!stopped) session.setTire(on); },
      onGetUp: (on) => { if (!stopped) session.setGetUp(on); },
      onArms: (choice) => { const a = parseArms(choice); if (a && !stopped) session.setArms(a); },
      onRecordToggle: () => toggleRecording(),
      onRecordReplay: () => { if (lastRecording) showReplay(canvas, view, { recording: lastRecording, label: 'live session', approximatedBodies: [] }, stopLive); },
      onRecordDownload: () => { if (lastRecording) download('live-session.rec', encodeRecording(lastRecording)); },
      onRunScenario: (name, s) => { void runFromPanel(name, s); },
      onBalance: (choice) => {
        const u = new URL(location.href);
        u.searchParams.set('balance', choice);
        location.href = u.toString(); // restarts the world with the other implementation
      },
      onTerrain: (preset) => {
        const u = new URL(location.href);
        u.searchParams.set('terrain', preset);
        location.href = u.toString(); // rebuilds the world on the new terrain
      },
    },
    ALL_SCENARIOS,
    TERRAIN_PRESETS,
    terrain,
    balance ? balanceImpl : '0',
    params.get('dev') === '1',
  );

  let session: LiveSession;
  try {
    const arms = parseArms(params.get('arms')) ?? parseArms(ui.storedArms) ?? 'natural';
    const falls = parseFalls(params.get('falls')) ?? parseFalls(ui.storedFalls) ?? 'protective';
    const walking = params.has('walking') ? params.get('walking') === '1' : ui.storedWalking;
    const tire = params.has('tire') ? params.get('tire') === '1' : ui.storedTire;
    const getUp = params.has('getup') ? params.get('getup') === '1' : ui.storedGetUp;
    session = await LiveSession.create({ characters: intParam('characters', 1), seed, tone: initialTone, pin: params.get('pin') === '1', terrain, balance, balanceImpl, arms, falls, walking, tire, getUp, spine: params.get('spine') === '4' ? 4 : 2, gait: params.get('gait') === 'procedural' ? 'procedural' : 'clip' });
    ui.setArms(arms);
    ui.setFalls(falls);
    ui.setWalking(session.walking);
    ui.setWalkCommand(0);
    ui.setTire(session.tire, balance && balanceImpl === 'B');
    ui.setGetUp(session.getUp);
  } catch (err) {
    console.error(err);
    ui.showBanner('Could not create the world', err instanceof Error ? err.message : String(err));
    return;
  }
  ui.setTone(initialTone);
  ui.setPin(params.get('pin') === '1');
  ui.setCharacters(session.characters.length);
  const behaviours = new BehavioursPanel(() => session, () => selected);

  const view = new View(canvas);
  installBodySkins(view);
  const overlays = new Overlays(view.scene);
  const loop = new Loop(session.world);
  const markers = new FootMarkers(view.scene);
  const strip = new StripChart(document.getElementById('strip') as HTMLCanvasElement, LIVE_SERIES);
  const push = new PushTool(view);
  const wounds = new WoundMarkers(view.scene, skinLayerOf(view));
  // Hands (src/hands): off unless chosen; a reset must let go first (it moves the bodies) and rebuild after
  const hands = new HandsPlay(() => session, view.scene, document.getElementById('chk-getup')?.closest('.row')?.parentElement ?? null);
  const sessionReset = session.reset.bind(session);
  session.reset = (lift) => { hands.release(); sessionReset(lift); hands.rebuild(); }; // pass the drop's lift through
  const restored = ui.overlayChoice;
  Object.assign(overlays.flags, restored.flags);
  markers.visible = restored.steps;
  loop.beforeStep = () => session.beforeStep();
  let stripCounter = 0;
  loop.afterStep = () => {
    session.afterStep();
    hands.afterStep();
    if (++stripCounter % 3 === 0) {
      const v = session.stripSample(selected);
      if (v) strip.push(session.world.time, v);
    }
  };
  loop.onError = (err) => {
    console.error('world.step failed:', err);
    session.discardRecording();
    ui.setRecording(false, 0);
    ui.setPaused(true);
    ui.showBanner('Simulation error — paused', err instanceof Error ? err.message : String(err));
  };

  let stopped = false; // set when replay mode replaces the live sim
  let lastRecording: Recording | undefined;

  // --- Bodies: rebuild meshes whenever the world's body list changes ---
  let bodiesVersion = -1;
  let frame = new Float32Array(0);
  let bodyById = new Map<number, BodyView>();
  const syncBodies = (): void => {
    const w = session.world;
    if (w.bodiesVersion === bodiesVersion) return;
    bodiesVersion = w.bodiesVersion;
    const views = w.bodyViews;
    view.setBodies(views.map((b, i) => ({ id: i, name: b.name, role: b.role, character: b.character, shape: b.shape, mass: b.mass })));
    frame = new Float32Array(views.length * POSE_STRIDE);
    bodyById = new Map(views.map((b) => [b.body, b]));
  };
  syncBodies();
  view.followEnabled = true;
  ui.setFollow(true);

  const stopLive = (): void => {
    if (stopped) return;
    stopped = true;
    ui.hideTooltip();
    overlays.update(undefined);
    markers.dispose();
    push.dispose();
    wounds.dispose();
    hands.dispose();
    session.dispose();
  };

  // --- Recording ---
  const toggleRecording = (): void => {
    if (stopped) return;
    if (!session.recording) {
      session.startRecording();
      lastRecording = undefined;
      ui.setRecordingReady(false);
      ui.setRecording(true, 0);
    } else {
      lastRecording = session.stopRecording();
      ui.setRecording(false, 0);
      ui.setRecordingReady(lastRecording !== undefined, lastRecording ? `${lastRecording.steps} steps (${(lastRecording.steps * lastRecording.dt).toFixed(1)} s)` : 'nothing recorded');
    }
  };

  // --- Scenario runner: runs in this page with a fresh real world, then replays it ---
  const runFromPanel = async (name: string, runSeed: number): Promise<void> => {
    const scenario = ALL_SCENARIOS.find((s) => s.name === name);
    if (!scenario || stopped) return;
    ui.setRunStatus(`running ${name} (seed ${runSeed})...`);
    await new Promise((r) => setTimeout(r, 30)); // let the status paint
    try {
      const [res] = await runScenario(scenario, (s) => createWorld({ seed: s }), { seeds: [runSeed] });
      if (!res) throw new Error('no result');
      const failed = res.checks.filter((c) => !c.pass).length;
      ui.setRunStatus(`${res.pass ? 'PASS' : 'FAIL'}: ${res.checks.length - failed}/${res.checks.length} checks, ${res.wallMs.toFixed(0)} ms`);
      showReplay(canvas, view, { recording: res.recording, label: `${scenario.name} (seed ${runSeed})`, approximatedBodies: [], checks: res.checks }, stopLive);
    } catch (err) {
      console.error(err);
      ui.setRunStatus('');
      ui.showBanner('Scenario run failed', err instanceof Error ? err.message : String(err));
    }
  };

  // --- Pointer: click-to-shoot via world.raycast → partOf → applyImpulse; hover tooltip ---
  const hit: QueryHit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 0, 0] };
  const cast = (x: number, y: number): { body: number; dir: THREE.Vector3 } | null => {
    const ray = view.rayFromClient(x, y);
    const o = ray.origin;
    const d = ray.direction;
    if (!session.world.raycast([o.x, o.y, o.z], [d.x, d.y, d.z], 100, hit)) return null;
    return { body: hit.body, dir: d.clone() };
  };
  let hoverX = 0, hoverY = 0, hoverDirty = false, hoverInside = false;
  let aiming: { owner: { character: import('../../src/world/types').Character; part: number | string }; shotPoint: [number, number, number]; skin?: { body: number; local: THREE.Vector3 } } | undefined;

  /** Sustained force for the current aim: Shift-click uses a medium force, Shift-drag scales it with the drag. */
  const holdForceNow = (): number => ui.holdForce(push.state?.dragged ? push.state.strength : undefined);
  const sustainedVector = (dir: THREE.Vector3): [number, number, number] => { const f = holdForceNow(); return [dir.x * f, dir.y * f, dir.z * f]; };
  /** Impulse the current aim would apply on release. */
  const impulseNow = (): number => (push.state?.dragged ? ui.dragImpulse(push.state.strength) : ui.clickImpulse);
  /** Hit tool: impulse of the current aim (click: the kind's typical hit; drag: scaled by the drag). */
  const hitImpulseNow = (): number => ui.hitImpulse(push.state?.dragged ? push.state.strength : undefined);
  const aimLabel = (): string => {
    const s = push.state;
    if (!s) return '';
    if (ui.tool === 'hit') {
      const j = hitImpulseNow();
      return `${KIND_WORDS[ui.kind].toLowerCase()} \u00b7 ${severityWord(ui.severityOf(j))} \u00b7 ${j} N\u00b7s`;
    }
    if (s.sustained) return `hold ${holdForceNow()} N`;
    const m = impulseNow();
    return `${strengthWord(m)} push \u00b7 ${m} N\u00b7s`;
  };

  // Press on a body part: orbit is suspended and an aim arrow appears; release applies the push.
  canvas.addEventListener('pointerdown', (e) => {
    ui.hideTooltip();
    ui.toggleHelp(false);
    if (e.button !== 0 || stopped) return;
    const c = cast(e.clientX, e.clientY);
    const owner = c ? session.world.partOf(c.body) : undefined;
    if (!c || !owner) return; // ground / props / sky: plain orbit
    view.controls.enabled = false;
    const point = new THREE.Vector3(hit.point[0], hit.point[1], hit.point[2]);
    aiming = { owner, shotPoint: [point.x, point.y, point.z] };
    // with a drawn skin: where the pointer is on the skin, so the wound dot sits under the click
    const sl = skinLayerOf(view);
    const sb = sl && typeof owner.part === 'number' ? sl.bodyOf(owner.character.id, owner.part) : -1;
    const ray = view.rayFromClient(e.clientX, e.clientY);
    const local = sl && sb >= 0 ? sl.skinLocalOnRay(sb, ray.origin.toArray(), ray.direction.toArray(), hit.point) : null;
    if (local) aiming.skin = { body: sb, local };
    const sustained = e.shiftKey && ui.tool === 'push';
    push.hitStyle = ui.tool === 'hit';
    push.begin(c.body, point, c.dir, e.clientX, e.clientY, sustained);
    canvas.style.cursor = ui.tool === 'hit' ? 'crosshair' : 'grabbing';
    if (sustained) session.setSustained({ character: owner.character, part: owner.part, vector: sustainedVector(c.dir) });
    canvas.setPointerCapture(e.pointerId);
  });
  const finishAim = (e: PointerEvent, cancel: boolean): void => {
    if (!aiming) return;
    const a = aiming;
    aiming = undefined;
    view.controls.enabled = true;
    session.setSustained(null);
    const mag = impulseNow();
    const hitJ = hitImpulseNow();
    const aim = push.end();
    ui.hideTooltip();
    canvas.style.cursor = '';
    if (canvas.hasPointerCapture(e.pointerId)) canvas.releasePointerCapture(e.pointerId);
    if (cancel || !aim || stopped || aim.sustained) {
      if (aim?.sustained) session.mark('hold-end', { character: a.owner.character.id });
      return;
    }
    const d = aim.direction;
    ui.pushed();
    selected = a.owner.character.id;
    ui.setSelected(selected);
    if (ui.tool === 'hit') {
      // The exact surface point under the pointer, travelling along the camera ray (click) or the drag.
      const w = session.hit(selected, a.owner.part as number, a.shotPoint, [d.x, d.y, d.z], hitJ, ui.kind, ui.hitDamage);
      const sl = skinLayerOf(view);
      if (w && a.skin && sl && sl.bodyOf(selected, w.partIndex) === a.skin.body) sl.pinSkinPoint(`L${selected}:${w.id}`, a.skin.local);
      return;
    }
    a.owner.character.applyImpulse(a.owner.part, [d.x * mag, d.y * mag, d.z * mag], a.shotPoint);
    view.addMarker(aim.point, d, mag);
    session.mark('shot', { character: a.owner.character.id, part: a.owner.character.rig.partNames[a.owner.part as number] ?? String(a.owner.part), magnitude: mag, aimed: aim.dragged });
  };
  canvas.addEventListener('pointerup', (e) => { if (e.button === 0) finishAim(e, false); });
  canvas.addEventListener('pointercancel', (e) => finishAim(e, true));
  canvas.addEventListener('pointermove', (e) => {
    hoverX = e.clientX; hoverY = e.clientY; hoverInside = true;
    hoverDirty = e.buttons === 0;
    if (e.buttons !== 0) ui.hideTooltip();
    if (aiming) {
      const sust = push.state?.sustained ?? false;
      push.drag(e.clientX, e.clientY);
      if (push.state?.dragged) ui.showTooltip(aimLabel(), e.clientX, e.clientY);
      if (sust && push.state) session.setSustained({ character: aiming.owner.character, part: aiming.owner.part, vector: sustainedVector(push.state.direction) });
    }
  });
  canvas.addEventListener('pointerleave', () => { hoverInside = false; hoverDirty = false; if (!aiming) { ui.hideTooltip(); canvas.style.cursor = ''; } });

  // --- Keyboard ---
  window.addEventListener('keydown', (e) => {
    if (stopped || e.ctrlKey || e.metaKey || e.altKey) return;
    if (e.target instanceof HTMLSelectElement || e.target instanceof HTMLInputElement || e.target instanceof HTMLTextAreaElement) return;
    switch (e.key) {
      case ' ': e.preventDefault(); if (!e.repeat) togglePause(); break;
      case '.': case 'ArrowRight': e.preventDefault(); stepFrame(); break;
      case 'r': case 'R': resetAll(); break;
      case 'f': case 'F': view.followEnabled = !view.followEnabled; ui.setFollow(view.followEnabled); break;
      case '1': case '2': case '3': case '4': setSpeed(SPEEDS[Number(e.key) - 1]!); break;
      case '`': case '~': ui.toggleDev(); break;
      case '?': ui.toggleHelp(); break;
      case 'b': case 'B': session.bandage(selected); break;
      case 'o': case 'O': setWoundsShown(!woundsShown()); break;
      case 'w': case 'W': if (session.walking) walkAt(ui.walkSpeed); break;
      case 's': case 'S': if (session.walking) walkAt(0); break;
      case 'a': case 'A': if (session.walking) session.turnWalk(selected, WALK_TURN); break;
      case 'd': case 'D': if (session.walking) session.turnWalk(selected, -WALK_TURN); break;
      case 'Escape': ui.toggleHelp(false); break;
      default: {
        const t = TOOLS.find((x) => x.key === e.key.toLowerCase());
        if (t) ui.setTool(t.id);
      }
    }
  });

  // Dropping a .rec file replaces the live sim with replay mode (the View is reused).
  installDropTarget((file) => {
    enterReplay(canvas, view, { file }, stopLive).catch((e) => ui.showBanner('Could not load recording', e instanceof Error ? e.message : String(e)));
  });

  // --- Teardown ---
  let disposed = false;
  const teardown = (): void => {
    if (disposed) return;
    disposed = true;
    view.dispose();
    if (!stopped) try { session.dispose(); } catch (err) { console.error('world.dispose failed:', err); }
  };
  window.addEventListener('pagehide', teardown);
  window.addEventListener('beforeunload', teardown);

  // --- Frame loop ---
  let lastHud = performance.now();
  let framesSinceHud = 0;
  const frameFn = (now: number): void => {
    if (disposed || stopped) return;
    requestAnimationFrame(frameFn);
    loop.advance(now);
    syncBodies();
    view.update(session.world.readPoses(frame));
    overlays.update(session.characters[selected]?.sensors);
    for (const fe of session.takeFootEvents()) markers.add(fe);
    markers.update(session.world.time);
    if (ui.devOpen) strip.draw();
    if (push.state) push.show(ui.tool === 'hit' ? 0.58 : ui.clickShare);
    wounds.update(session.injuries, session.world.time);
    hands.updateFingers();
    ui.setInjury(session.injured(selected), session.bloodShare(selected));
    if (aiming && push.state?.sustained) session.setSustained({ character: aiming.owner.character, part: aiming.owner.part, vector: sustainedVector(push.state.direction) });
    // Follow the selected character's root rather than always character 0.
    view.follow();

    if (hoverDirty && hoverInside) {
      hoverDirty = false;
      const c = cast(hoverX, hoverY);
      const b = c && session.world.partOf(c.body) ? bodyById.get(c.body) : undefined;
      if (b) ui.showTooltip(ui.devOpen ? `${partWord(b.name)}  \u00b7  ${b.name}  \u00b7  ${b.mass.toFixed(2)} kg` : partWord(b.name), hoverX, hoverY);
      else ui.hideTooltip();
      canvas.style.cursor = b ? (ui.tool === 'hit' ? 'crosshair' : 'grab') : '';
    }

    ui.setState(session.stateOf(selected));
    ui.setConditions(session.conditionsOf(selected));
    ui.setFlags({ paused: loop.paused, speed: loop.timeScale, balance: session.balanceChoice, arms: session.arms, falls: session.fallsMode, walking: session.walking, tone: session.tone.tone, pinned: session.pinned });

    view.render();

    framesSinceHud++;
    if (session.recording) ui.setRecording(true, session.recordedSteps);
    if (ui.devOpen && now - lastHud >= HUD_INTERVAL_MS) {
      ui.updateHud({
        characters: session.characters.length,
        bodies: session.world.bodyViews.length,
        simTime: loop.simTime,
        stepMs: loop.meanStepMs(),
        fps: (framesSinceHud * 1000) / (now - lastHud),
        sensors: session.sensorsText(selected),
        timings: session.timingsText(),
        diagnostics: session.diagnosticsText(selected, now),
        events: session.eventLog.join('\n'),
        injury: session.injuryText(selected),
      });
      behaviours.refresh();
      lastHud = now;
      framesSinceHud = 0;
    } else if (!ui.devOpen && now - lastHud >= HUD_INTERVAL_MS) {
      lastHud = now;
      framesSinceHud = 0;
    }
  };
  requestAnimationFrame(frameFn);

  // Exposed for debugging from the console.
  (window as unknown as Record<string, unknown>).sandbox = { session, loop, view, overlays, markers, strip, push, behaviours, ui, wounds };
}

main().catch((err) => {
  console.error(err);
  showBannerText(`Sandbox failed to start: ${err instanceof Error ? err.message : String(err)}`);
});
