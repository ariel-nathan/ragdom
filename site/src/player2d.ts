/**
 * Player of a recorded clip (see clipcodec.ts and site/scripts/record.ts): the clock, the sampling and the camera
 * target. The picture comes from `draw3d` when the page has set one (demo/replay.ts: the same mannequin and light as
 * the live demo), and otherwise from the 2D drawing below: each physics body as a rounded segment with its real size,
 * in perspective, depth-sorted, over a floor grid with soft contact shadows. Canvas 2D only, so it runs without WebGL.
 */
import { decodeClip } from './clipcodec';
import type { ClipEvent, ClipManifest, ClipMeta } from './clipcodec';

/** Numbers per part in a clip frame: position (3) and quaternion (4). */
export const PART = 7;

/** Draws one frame of a clip into the player's canvas (set as `ClipPlayer.draw3d`). */
export type Draw3D = (player: ClipPlayer, ctx: CanvasRenderingContext2D, meta: ClipMeta, pose: Float32Array, markers: number) => void;

const cache = new Map<string, Promise<Float32Array>>();

export function loadClip(manifest: ClipManifest, meta: ClipMeta): Promise<Float32Array> {
  let p = cache.get(meta.id);
  if (!p) {
    const channels = manifest.parts.length * PART + meta.markers * 3;
    p = fetch(meta.file)
      .then((r) => { if (!r.ok) throw new Error(`${meta.file}: HTTP ${r.status}`); return r.arrayBuffer(); })
      .then((b) => decodeClip(new Uint8Array(b), meta.frames, channels));
    p.catch(() => cache.delete(meta.id));
    cache.set(meta.id, p);
  }
  return p;
}

export interface PlayerOptions {
  /** Restart at the end (after `hold` seconds on the last frame). Default true. */
  readonly loop?: boolean;
  readonly hold?: number;
  /** Hero framing: the figure stands at this share of the width (default: centred, fitted to the clip). */
  readonly hero?: () => { x: number; y: number; height: number };
  /** Called on every drawn frame with the clip time (s). */
  readonly onTime?: (t: number, meta: ClipMeta) => void;
}

interface Cam { tx: number; ty: number; tz: number; s: number; cx: number; cy: number }

const EL = 0.17;          // camera elevation (rad)
const DIST = 7;           // perspective distance (m)
const IVORY: [number, number, number] = [238, 220, 192];
const SHADE: [number, number, number] = [142, 128, 110];

export class ClipPlayer {
  meta: ClipMeta | undefined;
  t = 0;
  playing = false;
  private data: Float32Array | undefined;
  /** When set, draws the frame instead of the 2D drawing. */
  draw3d: Draw3D | undefined;
  /** Where a 'follow' camera looks (the smoothed pelvis position on the ground plane). */
  readonly follow = { x: 0, z: 0, init: false };
  private pose = new Float32Array(0);
  private frame = new Float32Array(0);
  private visible = false;
  private raf = 0;
  private last = 0;
  private holdLeft = 0;
  private cam: Cam = { tx: 0, ty: 0.9, tz: 0, s: 100, cx: 0, cy: 0 };
  private readonly ctx: CanvasRenderingContext2D;
  private readonly ro: ResizeObserver;
  private readonly io: IntersectionObserver;
  private dpr = 1;
  private loadToken = 0;
  private order: number[] = [];
  private depth = new Float32Array(0);
  private proj = new Float32Array(0);

  constructor(readonly canvas: HTMLCanvasElement, readonly manifest: ClipManifest, private readonly opts: PlayerOptions = {}) {
    this.ctx = canvas.getContext('2d', { alpha: true })!;
    this.ro = new ResizeObserver(() => { this.resize(); this.draw(); });
    this.ro.observe(canvas);
    this.io = new IntersectionObserver((es) => {
      this.visible = es.some((e) => e.isIntersecting);
      this.kick();
    }, { rootMargin: '80px' });
    this.io.observe(canvas);
    document.addEventListener('visibilitychange', () => this.kick());
    const P = manifest.parts.length;
    this.order = Array.from({ length: P }, (_, i) => i);
    this.depth = new Float32Array(P);
    this.proj = new Float32Array(P * 6);
  }

  get duration(): number { return this.meta ? (this.meta.frames - 1) / this.meta.fps : 0; }
  get loaded(): boolean { return !!this.data; }

  async setClip(id: string): Promise<void> {
    const meta = this.manifest.clips[id];
    if (!meta) throw new Error(`unknown clip ${id}`);
    const token = ++this.loadToken;
    const data = await loadClip(this.manifest, meta);
    if (token !== this.loadToken) return;
    this.meta = meta;
    this.data = data;
    const P = this.manifest.parts.length;
    this.pose = new Float32Array(P * PART + meta.markers * 3);
    this.frame = new Float32Array(P * 6 + meta.markers * 3);
    this.t = 0;
    this.holdLeft = 0;
    this.follow.init = false;
    this.resize();
    this.draw();
    this.kick();
  }

  play(): void { if (this.t >= this.duration) this.t = 0; this.playing = true; this.kick(); }
  pause(): void { this.playing = false; this.kick(); }
  seek(t: number): void { this.t = Math.max(0, Math.min(this.duration, t)); this.holdLeft = 0; this.follow.init = false; this.draw(); }

  destroy(): void { this.ro.disconnect(); this.io.disconnect(); cancelAnimationFrame(this.raf); this.raf = 0; }

  /** Start or stop the frame loop as playing / visibility / page visibility say. */
  private kick(): void {
    const run = this.playing && this.visible && !document.hidden && !!this.data;
    if (run && !this.raf) { this.last = performance.now(); this.raf = requestAnimationFrame(this.tick); }
    if (!run && this.raf) { cancelAnimationFrame(this.raf); this.raf = 0; }
  }

  private readonly tick = (now: number): void => {
    this.raf = 0;
    const dt = Math.min(0.1, (now - this.last) / 1000);
    this.last = now;
    if (this.holdLeft > 0) {
      this.holdLeft -= dt;
      if (this.holdLeft <= 0) { this.t = 0; this.follow.init = false; }
    } else {
      this.t += dt;
      if (this.t >= this.duration) {
        this.t = this.duration;
        if (this.opts.loop ?? true) this.holdLeft = this.opts.hold ?? 1.6;
        else this.playing = false;
      }
    }
    this.draw();
    this.kick();
  };

  private resize(): void {
    const r = this.canvas.getBoundingClientRect();
    this.dpr = Math.min(2, window.devicePixelRatio || 1);
    const w = Math.max(1, Math.round(r.width * this.dpr)), h = Math.max(1, Math.round(r.height * this.dpr));
    if (this.canvas.width !== w || this.canvas.height !== h) { this.canvas.width = w; this.canvas.height = h; }
    this.fit();
  }

  /** Still camera framing the whole clip (or the hero framing). */
  private fit(): void {
    const m = this.meta;
    if (!m) return;
    const W = this.canvas.width, H = this.canvas.height;
    const b = m.bounds;
    const az = m.azimuth;
    const rx = Math.cos(az), rz = -Math.sin(az);
    const c = this.cam;
    if (this.opts.hero) {
      const f = this.opts.hero();
      c.tx = (b[0]! + b[3]!) / 2; c.tz = (b[2]! + b[5]!) / 2; c.ty = 0.9;
      c.s = (H * f.height) / 1.8;
      c.cx = W * f.x; c.cy = H * f.y;
      return;
    }
    if (m.camera === 'follow') {
      c.ty = 0.95;
      c.s = Math.min((H * 0.62) / 1.9, (W * 0.5) / 1.9);
      c.cx = W / 2; c.cy = H * 0.52;
      return;
    }
    // project the 8 corners (orthographic estimate) and fit them with a margin
    let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
    const cxw = (b[0]! + b[3]!) / 2, cyw = (b[1]! + b[4]!) / 2, czw = (b[2]! + b[5]!) / 2;
    const bx = Math.sin(az) * Math.cos(EL), by = Math.sin(EL), bz = Math.cos(az) * Math.cos(EL);
    const upx = by * rz, uy = bz * rx - bx * rz, upz = -by * rx; // up = b x r
    for (let i = 0; i < 8; i++) {
      const px = (i & 1 ? b[3]! : b[0]!) - cxw, py = (i & 2 ? b[4]! : Math.min(0, b[1]!)) - cyw, pz = (i & 4 ? b[5]! : b[2]!) - czw;
      const sx = px * rx + pz * rz;
      const sy = px * upx + py * uy + pz * upz;
      x0 = Math.min(x0, sx); x1 = Math.max(x1, sx); y0 = Math.min(y0, sy); y1 = Math.max(y1, sy);
    }
    const w = Math.max(1.6, x1 - x0), h = Math.max(1.95, y1 - y0);
    c.s = Math.min((W * 0.84) / w, (H * 0.84) / h);
    c.tx = cxw; c.ty = cyw; c.tz = czw;
    c.cx = W / 2 - ((x0 + x1) / 2) * c.s;
    c.cy = H * 0.52 + ((y0 + y1) / 2) * c.s;
  }

  /** Interpolated channels at time t into `out`. */
  private sample(t: number, out: Float32Array): void {
    const m = this.meta!, d = this.data!, n = out.length;
    const f = Math.max(0, Math.min(m.frames - 1, t * m.fps));
    const i0 = Math.floor(f), i1 = Math.min(m.frames - 1, i0 + 1), a = f - i0;
    const o0 = i0 * n, o1 = i1 * n;
    for (let c = 0; c < n; c++) out[c] = d[o0 + c]! + (d[o1 + c]! - d[o0 + c]!) * a;
    const P = this.manifest.parts.length;
    for (let i = 0; i < P; i++) {
      const o = i * PART + 3;
      const l = Math.hypot(out[o]!, out[o + 1]!, out[o + 2]!, out[o + 3]!) || 1;
      out[o] = out[o]! / l; out[o + 1] = out[o + 1]! / l; out[o + 2] = out[o + 2]! / l; out[o + 3] = out[o + 3]! / l;
    }
  }

  /** The 2D drawing's segments (two end points per part, then the wound points) from a sampled pose. */
  private segments(pose: Float32Array, out: Float32Array): void {
    const parts = this.manifest.parts, P = parts.length;
    for (let i = 0; i < P; i++) {
      const o = i * PART, part = parts[i]!;
      const qx = pose[o + 3]!, qy = pose[o + 4]!, qz = pose[o + 5]!, qw = pose[o + 6]!;
      for (let e = 0; e < 2; e++) {
        const v = e ? part.b : part.a;
        const vx = v[0]!, vy = v[1]!, vz = v[2]!;
        const tx = 2 * (qy * vz - qz * vy), ty = 2 * (qz * vx - qx * vz), tz = 2 * (qx * vy - qy * vx);
        const w = i * 6 + e * 3;
        out[w] = pose[o]! + vx + qw * tx + (qy * tz - qz * ty);
        out[w + 1] = pose[o + 1]! + vy + qw * ty + (qz * tx - qx * tz);
        out[w + 2] = pose[o + 2]! + vz + qw * tz + (qx * ty - qy * tx);
      }
    }
    for (let c = P * PART, w = P * 6; c < pose.length; c++, w++) out[w] = pose[c]!;
  }

  draw(): void {
    const ctx = this.ctx, W = this.canvas.width, H = this.canvas.height;
    const m = this.meta;
    if (!m || !this.data) { ctx.clearRect(0, 0, W, H); return; }
    this.sample(this.t, this.pose);
    const P = this.manifest.parts.length;
    const c = this.cam;
    const az = m.azimuth;
    if (m.camera === 'follow' && !this.opts.hero) {
      // the pelvis is part 0
      const px = this.pose[0]!, pz = this.pose[2]!;
      if (!this.follow.init) { this.follow.x = px; this.follow.z = pz; this.follow.init = true; }
      this.follow.x += (px - this.follow.x) * 0.08; this.follow.z += (pz - this.follow.z) * 0.08;
      c.tx = this.follow.x; c.tz = this.follow.z;
    }
    if (this.draw3d) {
      let shown = 0;
      for (let k = 0; k < m.markers; k++) if (this.t * m.fps >= m.markerFrames[k]!) shown = k + 1;
      this.draw3d(this, ctx, m, this.pose, shown);
      this.opts.onTime?.(this.t, m);
      return;
    }
    ctx.clearRect(0, 0, W, H);
    this.segments(this.pose, this.frame);
    const sa = Math.sin(az), ca = Math.cos(az), ce = Math.cos(EL), se = Math.sin(EL);
    const bx = sa * ce, by = se, bz = ca * ce;           // toward the camera
    const rx = ca, rz = -sa;                              // right
    const ux = by * rz, uy = bz * rx - bx * rz, uz = -by * rx; // up = b x r
    const dpr = this.dpr;
    const project = (x: number, y: number, z: number, out: Float32Array, o: number): void => {
      const px = x - c.tx, py = y - c.ty, pz = z - c.tz;
      const sx = px * rx + pz * rz, sy = px * ux + py * uy + pz * uz, sz = px * bx + py * by + pz * bz;
      const k = DIST / (DIST - Math.min(sz, DIST * 0.8));
      out[o] = c.cx + sx * k * c.s; out[o + 1] = c.cy - sy * k * c.s; out[o + 2] = k;
    };
    const tmp = new Float32Array(3);
    const tmp2 = new Float32Array(3);

    // floor grid around the target
    ctx.lineWidth = 1 * dpr;
    const gx = Math.round(c.tx * 2) / 2, gz = Math.round(c.tz * 2) / 2;
    const R = 4.5;
    for (let i = -9; i <= 9; i++) {
      for (const axis of [0, 1]) {
        const off = i * 0.5;
        const a = 0.075 * Math.max(0, 1 - Math.abs(off) / R);
        if (a <= 0.004) continue;
        ctx.strokeStyle = `rgba(238,220,192,${a.toFixed(3)})`;
        ctx.beginPath();
        for (let j = 0; j <= 12; j++) {
          const u = -R + (2 * R * j) / 12;
          const x = axis ? gx + off : gx + u, z = axis ? gz + u : gz + off;
          project(x, 0, z, tmp, 0);
          if (j === 0) ctx.moveTo(tmp[0]!, tmp[1]!); else ctx.lineTo(tmp[0]!, tmp[1]!);
        }
        ctx.stroke();
      }
    }
    // fade the grid toward the edges of the panel
    const fade = ctx.createRadialGradient(W / 2, H * 0.55, Math.min(W, H) * 0.2, W / 2, H * 0.55, Math.max(W, H) * 0.65);
    fade.addColorStop(0, 'rgba(0,0,0,0)');
    fade.addColorStop(1, 'rgba(13,12,11,0.9)');

    // contact shadows: every segment dropped onto the floor, fading with height
    ctx.lineCap = 'round';
    for (let i = 0; i < P; i++) {
      const o = i * 6, f = this.frame;
      const hgt = (f[o + 1]! + f[o + 4]!) / 2;
      const a = 0.42 * Math.max(0, 1 - hgt / 1.6);
      if (a <= 0.01) continue;
      project(f[o]!, 0, f[o + 2]!, tmp, 0);
      project(f[o + 3]!, 0, f[o + 5]!, tmp2, 0);
      const r = this.manifest.parts[i]!.r * c.s * tmp[2]!;
      ctx.strokeStyle = `rgba(0,0,0,${a.toFixed(3)})`;
      ctx.lineWidth = r * 2.6;
      ctx.beginPath(); ctx.moveTo(tmp[0]!, tmp[1]!); ctx.lineTo(tmp2[0]!, tmp2[1]!); ctx.stroke();
    }
    ctx.fillStyle = fade;
    ctx.fillRect(0, 0, W, H);

    // the body, far parts first
    const pr = this.proj, dep = this.depth, f = this.frame;
    for (let i = 0; i < P; i++) {
      const o = i * 6;
      project(f[o]!, f[o + 1]!, f[o + 2]!, pr, i * 6);
      project(f[o + 3]!, f[o + 4]!, f[o + 5]!, pr, i * 6 + 3);
      const mx = (f[o]! + f[o + 3]!) / 2 - c.tx, my = (f[o + 1]! + f[o + 4]!) / 2 - c.ty, mz = (f[o + 2]! + f[o + 5]!) / 2 - c.tz;
      dep[i] = mx * bx + my * by + mz * bz;
    }
    const order = this.order;
    order.sort((a, b) => dep[a]! - dep[b]!);
    for (const i of order) {
      const r = this.manifest.parts[i]!.r * c.s * pr[i * 6 + 2]!;
      const ax = pr[i * 6]!, ay = pr[i * 6 + 1]!, bx2 = pr[i * 6 + 3]!, by2 = pr[i * 6 + 4]!;
      const near = Math.max(0, Math.min(1, (dep[i]! + 0.45) / 0.9));
      const col = IVORY.map((v, k) => Math.round(SHADE[k]! + (v - SHADE[k]!) * (0.55 + 0.45 * near)));
      if (Math.abs(ax - bx2) + Math.abs(ay - by2) < 0.5) {
        ctx.fillStyle = '#0c0b0a';
        ctx.beginPath(); ctx.arc(ax, ay, r + 1.1 * dpr, 0, Math.PI * 2); ctx.fill();
        ctx.fillStyle = `rgb(${col[0]},${col[1]},${col[2]})`;
        ctx.beginPath(); ctx.arc(ax, ay, r, 0, Math.PI * 2); ctx.fill();
        ctx.fillStyle = 'rgba(255,249,238,0.32)';
        ctx.beginPath(); ctx.arc(ax - r * 0.32, ay - r * 0.36, r * 0.35, 0, Math.PI * 2); ctx.fill();
        continue;
      }
      ctx.strokeStyle = '#0c0b0a';
      ctx.lineWidth = r * 2 + 2.2 * dpr;
      ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx2, by2); ctx.stroke();
      ctx.strokeStyle = `rgb(${col[0]},${col[1]},${col[2]})`;
      ctx.lineWidth = r * 2;
      ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx2, by2); ctx.stroke();
      // a soft highlight from the upper left
      ctx.strokeStyle = 'rgba(255,249,238,0.32)';
      ctx.lineWidth = r * 0.7;
      const hx = -r * 0.32, hy = -r * 0.36;
      ctx.beginPath(); ctx.moveTo(ax + hx, ay + hy); ctx.lineTo(bx2 + hx, by2 + hy); ctx.stroke();
    }

    // wounds
    const frameNo = this.t * m.fps;
    for (let k = 0; k < m.markers; k++) {
      if (frameNo < m.markerFrames[k]!) continue;
      const o = P * 6 + k * 3;
      project(f[o]!, f[o + 1]!, f[o + 2]!, tmp, 0);
      ctx.fillStyle = 'rgba(229,72,77,0.28)';
      ctx.beginPath(); ctx.arc(tmp[0]!, tmp[1]!, 7 * dpr, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = '#ff5a5f';
      ctx.beginPath(); ctx.arc(tmp[0]!, tmp[1]!, 3 * dpr, 0, Math.PI * 2); ctx.fill();
    }
    this.opts.onTime?.(this.t, m);
  }
}

/** The caption at time t: the latest event that is not a footstep. */
export function captionAt(events: readonly ClipEvent[], t: number): ClipEvent | undefined {
  let cur: ClipEvent | undefined;
  for (const e of events) { if (e.t > t + 1e-6) break; if (e.kind !== 'step') cur = e; }
  return cur;
}
