/**
 * Landing shell: no three.js and no physics here. It runs the compatibility gate, plays the recorded clips, and loads
 * the live demo (src/demo/hero.ts, a separate chunk with the WebAssembly beside it) only when the device can run it,
 * right away on capable desktops, on a tap elsewhere. With WebGL the clips are drawn in 3D with the demo's own body
 * (src/demo/replay.ts, three.js without the physics, loaded when the first panel comes near); without it, in 2D.
 */
import './style.css';
import manifestJson from './gen/clips.json';
import type { ClipManifest } from './clipcodec';
import { assess } from './gate';
import type { GateResult } from './gate';
import { ClipPlayer, captionAt } from './player2d';
import type { Draw3D } from './player2d';

const manifest = manifestJson as unknown as ClipManifest;
const reducedMotion = matchMedia('(prefers-reduced-motion: reduce)');
const $ = <T extends HTMLElement = HTMLElement>(id: string): T => document.getElementById(id) as T;

// ---- masthead ----------------------------------------------------------------------------------------------------
const masthead = document.querySelector<HTMLElement>('.masthead')!;
const onScroll = (): void => { masthead.classList.toggle('scrolled', window.scrollY > 24); };
addEventListener('scroll', onScroll, { passive: true });
onScroll();

// ---- hero: recorded fallback first, live demo when the gate allows -----------------------------------------------
const stage = $('stage');
const fallbackCanvas = $<HTMLCanvasElement>('stage-fallback');
const narrow = matchMedia('(max-width: 900px)');
const heroFrame = (): { x: number; y: number; height: number } =>
  narrow.matches ? { x: 0.5, y: 0.86, height: 0.36 } : { x: 0.7, y: 0.8, height: 0.5 };
const fallback = new ClipPlayer(fallbackCanvas, manifest, { hero: heroFrame, hold: 1.2 });
void fallback.setClip('push-100').then(() => { if (!reducedMotion.matches) fallback.play(); else fallback.seek(1.3); });

const gateCard = $('gate-card'), gateTitle = $('gate-title'), gateActions = $('gate-actions');

function showGate(title: string, actions: HTMLElement[] = [], busy = false): void {
  gateCard.hidden = false;
  gateTitle.replaceChildren();
  if (busy) { const s = document.createElement('span'); s.className = 'spinner'; s.setAttribute('aria-hidden', 'true'); gateTitle.append(s); }
  gateTitle.append(title);
  gateActions.replaceChildren(...actions);
  if (busy) { const bar = document.createElement('div'); bar.className = 'loadbar'; bar.innerHTML = '<span></span>'; gateActions.replaceChildren(bar); gateActions.style.display = 'block'; }
  else gateActions.style.display = '';
}

function button(label: string, primary: boolean, onClick: () => void): HTMLButtonElement {
  const b = document.createElement('button');
  b.type = 'button';
  b.className = primary ? 'btn btn-primary' : 'btn';
  b.textContent = label;
  b.addEventListener('click', onClick);
  return b;
}

const DEMO_SIZE = document.documentElement.dataset.demoMb ?? '';

let starting = false;
async function startLive(gate: GateResult): Promise<void> {
  if (starting) return;
  starting = true;
  showGate('Loading the demo', [], true);
  try {
    const mod = await import('./demo/hero');
    await mod.startHero({
      stage, live: $('stage-live'), hud: $('hud'), coarse: gate.coarse,
      onReady: () => {
        stage.dataset.state = 'live';
        gateCard.hidden = true;
        fallback.pause();
      },
      onLost: (why: string) => {
        stage.dataset.state = 'fallback';
        $('hud').hidden = true;
        fallback.play();
        console.warn('[ragdom] live demo stopped:', why);
        showGate('The demo stopped', [button('Reload', true, () => location.reload())]);
      },
    });
  } catch (err) {
    console.warn('[ragdom] live demo failed', err);
    stage.dataset.state = 'fallback';
    showGate('The live demo could not start here. This is a recording.');
    starting = false;
  }
}

let webgl = false;
function runGate(): void {
  const gate = assess();
  webgl = gate.verdict !== 'none';
  stage.dataset.verdict = gate.verdict;
  if (gate.verdict === 'auto') {
    // let the page paint and settle first
    const go = (): void => { void startLive(gate); };
    if ('requestIdleCallback' in window) (window as Window & { requestIdleCallback: (cb: () => void, o?: { timeout: number }) => void }).requestIdleCallback(go, { timeout: 1200 });
    else setTimeout(go, 300);
  } else if (gate.verdict === 'tap') {
    stage.dataset.state = 'fallback';
    showGate(`Live demo, about ${DEMO_SIZE || '1'} MB`, [button('Start', true, () => { void startLive(gate); })]);
  } else {
    stage.dataset.state = 'fallback';
    showGate('This device cannot run the live demo. This is a recording.');
  }
}
runGate();

// ---- feature panels ------------------------------------------------------------------------------------------------
const PLAY_ICON = '<svg viewBox="0 0 16 16" aria-hidden="true"><path fill="currentColor" d="M4 2.5v11l9-5.5z"/></svg>';
const PAUSE_ICON = '<svg viewBox="0 0 16 16" aria-hidden="true"><path fill="currentColor" d="M3.5 2.5h3v11h-3zM9.5 2.5h3v11h-3z"/></svg>';
const REPLAY_ICON = '<svg viewBox="0 0 16 16" aria-hidden="true"><path fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" d="M3 8a5 5 0 1 0 1.6-3.7M3 2.5v2.8h2.8"/></svg>';

// the 3D drawing of the panels: fetched once, when the first panel comes near; the panels are 2D until it arrives
const players: ClipPlayer[] = [];
let draw3d: Draw3D | undefined;
let loading3d = false;
function load3d(): void {
  if (!webgl || loading3d) return;
  loading3d = true;
  import('./demo/replay').then((mod) => {
    draw3d = mod.createReplay();
    for (const p of players) { p.draw3d = draw3d; p.draw(); }
  }).catch((err: unknown) => { console.warn('[ragdom] 3D replays unavailable, drawing in 2D', err); });
}

function setupFeature(article: HTMLElement): void {
  const figure = article.querySelector<HTMLElement>('.player')!;
  const ids = (article.dataset.clips ?? '').split(',');
  figure.innerHTML = `
    <div class="player-screen">
      <canvas aria-hidden="true"></canvas>
      <button type="button" class="player-play" hidden aria-label="Play">${PLAY_ICON}</button>
    </div>
    <div class="player-bar">
      <button type="button" class="player-btn" aria-label="Pause">${PAUSE_ICON}</button>
      <div>
        <p class="player-caption" aria-live="polite"></p>
        <div class="timeline" role="slider" tabindex="0" aria-label="Clip time" aria-valuemin="0"><div class="timeline-fill"></div></div>
      </div>
    </div>`;
  const canvas = figure.querySelector('canvas')!;
  const caption = figure.querySelector<HTMLElement>('.player-caption')!;
  const timeline = figure.querySelector<HTMLElement>('.timeline')!;
  const fill = figure.querySelector<HTMLElement>('.timeline-fill')!;
  const ppBtn = figure.querySelector<HTMLButtonElement>('.player-btn')!;
  const bigPlay = figure.querySelector<HTMLButtonElement>('.player-play')!;
  const choices = [...article.querySelectorAll<HTMLButtonElement>('.choices button')];
  let lastCaption = '';

  const player = new ClipPlayer(canvas, manifest, {
    hold: 1.2,
    onTime: (t, meta) => {
      const d = (meta.frames - 1) / meta.fps;
      fill.style.width = `${(100 * t) / d}%`;
      timeline.setAttribute('aria-valuenow', t.toFixed(1));
      timeline.setAttribute('aria-valuetext', `${t.toFixed(1)} of ${d.toFixed(1)} seconds`);
      const ev = captionAt(meta.events, t);
      const key = ev ? ev.t + ev.text : '';
      if (key !== lastCaption) {
        lastCaption = key;
        caption.dataset.kind = ev?.kind ?? '';
        caption.textContent = ev ? ev.text : 'standing';
      }
      syncButtons();
    },
  });

  const syncButtons = (): void => {
    ppBtn.innerHTML = player.playing ? PAUSE_ICON : player.t >= player.duration - 1e-3 ? REPLAY_ICON : PLAY_ICON;
    ppBtn.setAttribute('aria-label', player.playing ? 'Pause' : 'Play');
    bigPlay.hidden = player.playing || player.t > 0.01;
  };

  const ticks = (): void => {
    const meta = player.meta;
    if (meta) timeline.setAttribute('aria-valuemax', ((meta.frames - 1) / meta.fps).toFixed(1));
  };

  const choose = async (id: string, play: boolean): Promise<void> => {
    for (const b of choices) b.setAttribute('aria-pressed', String(b.dataset.clip === id));
    lastCaption = '-';
    await player.setClip(id);
    ticks();
    if (play) player.play(); else { player.pause(); player.seek(0); }
    syncButtons();
  };

  for (const b of choices) b.addEventListener('click', () => { void choose(b.dataset.clip!, true); });
  ppBtn.addEventListener('click', () => { if (player.playing) player.pause(); else player.play(); syncButtons(); });
  bigPlay.addEventListener('click', () => { player.play(); syncButtons(); });
  const seekFrom = (e: PointerEvent): void => {
    const r = timeline.getBoundingClientRect();
    player.seek(((e.clientX - r.left) / r.width) * player.duration);
  };
  timeline.addEventListener('pointerdown', (e) => { timeline.setPointerCapture(e.pointerId); player.pause(); seekFrom(e); syncButtons(); });
  timeline.addEventListener('pointermove', (e) => { if (timeline.hasPointerCapture(e.pointerId)) seekFrom(e); });
  timeline.addEventListener('keydown', (e) => {
    const step = e.shiftKey ? 1 : 0.2;
    if (e.key === 'ArrowRight') { player.pause(); player.seek(player.t + step); e.preventDefault(); }
    else if (e.key === 'ArrowLeft') { player.pause(); player.seek(player.t - step); e.preventDefault(); }
    else if (e.key === 'Home') { player.seek(0); e.preventDefault(); }
    else if (e.key === 'End') { player.seek(player.duration); e.preventDefault(); }
    else return;
    syncButtons();
  });

  players.push(player);
  player.draw3d = draw3d;
  // load the first clip when the panel comes near the viewport; autoplay unless reduced motion
  const io = new IntersectionObserver((es) => {
    if (!es.some((e) => e.isIntersecting)) return;
    io.disconnect();
    load3d();
    void choose(ids[0]!, !reducedMotion.matches);
  }, { rootMargin: '300px' });
  io.observe(article);
}

for (const a of document.querySelectorAll<HTMLElement>('.feature')) setupFeature(a);

// ---- copy buttons ------------------------------------------------------------------------------------------------
for (const b of document.querySelectorAll<HTMLButtonElement>('.copy')) {
  b.addEventListener('click', async () => {
    const pre = document.getElementById(b.dataset.copy!);
    if (!pre) return;
    try {
      await navigator.clipboard.writeText(pre.textContent ?? '');
      b.textContent = 'Copied';
    } catch {
      b.textContent = 'Select and copy';
    }
    setTimeout(() => { b.textContent = 'Copy'; }, 1600);
  });
}

// ---- reveal on scroll ----------------------------------------------------------------------------------------------
if (!reducedMotion.matches && 'IntersectionObserver' in window) {
  const els = document.querySelectorAll<HTMLElement>('.feature, .code');
  const io = new IntersectionObserver((es) => {
    for (const e of es) if (e.isIntersecting) { e.target.classList.add('in'); io.unobserve(e.target); }
  }, { rootMargin: '0px 0px -8% 0px' });
  for (const el of els) { el.classList.add('reveal'); io.observe(el); }
}
