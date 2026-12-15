/**
 * Brand assets drawn from code at build time (no fonts, no images): the "ragdom" wordmark as a monoline stroke font,
 * and a chronophotograph (overlaid frames) of a recorded fall. Writes og.png (1200x630), apple-touch-icon.png (180x180)
 * and favicon.svg. A tiny SDF rasteriser and a PNG encoder (node:zlib) keep it dependency-free.
 */
import { writeFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { deflateSync } from 'node:zlib';

type Pt = [number, number];

// ---- the wordmark: cubic paths in a unit x-height box, y up ----------------------------------------------------------

type Seg = { m: Pt } | { l: Pt } | { c: [Pt, Pt, Pt] };
interface Glyph { width: number; paths: Seg[][]; dot?: Pt }

const GLYPHS: Record<string, Glyph> = {
  s: { width: 0.72, paths: [[{ m: [0.7, 0.84] }, { c: [[0.6, 1.02], [0.04, 1.04], [0.04, 0.74]] }, { c: [[0.04, 0.48], [0.7, 0.56], [0.7, 0.26]] }, { c: [[0.7, -0.04], [0.1, -0.06], [0.0, 0.16]] }]] },
  i: { width: 0, paths: [[{ m: [0, 0] }, { l: [0, 1] }]], dot: [0, 1.42] },
  n: { width: 0.7, paths: [[{ m: [0, 0] }, { l: [0, 1] }], [{ m: [0, 0.58] }, { c: [[0, 1.06], [0.7, 1.06], [0.7, 0.58]] }, { l: [0.7, 0] }]] },
  e: { width: 0.78, paths: [[{ m: [0.02, 0.5] }, { l: [0.76, 0.5] }, { c: [[0.76, 1.04], [0.02, 1.04], [0.02, 0.5]] }, { c: [[0.02, -0.04], [0.62, -0.06], [0.76, 0.16]] }]] },
  // ragdom: a, d and g share the o's bowl with a stem at its right edge; the o carries the red dot (a joint)
  r: { width: 0.5, paths: [[{ m: [0, 0] }, { l: [0, 1] }], [{ m: [0, 0.56] }, { c: [[0, 0.92], [0.28, 1.06], [0.5, 0.95]] }]] },
  a: { width: 0.76, paths: [[{ m: [0.39, 1.02] }, { c: [[-0.1, 1.02], [-0.1, -0.02], [0.39, -0.02]] }, { c: [[0.88, -0.02], [0.88, 1.02], [0.39, 1.02]] }], [{ m: [0.76, 1] }, { l: [0.76, 0] }]] },
  g: { width: 0.76, paths: [[{ m: [0.39, 1.02] }, { c: [[-0.1, 1.02], [-0.1, -0.02], [0.39, -0.02]] }, { c: [[0.88, -0.02], [0.88, 1.02], [0.39, 1.02]] }], [{ m: [0.76, 1] }, { l: [0.76, -0.2] }, { c: [[0.76, -0.52], [0.2, -0.54], [0.06, -0.34]] }]] },
  d: { width: 0.76, paths: [[{ m: [0.39, 1.02] }, { c: [[-0.1, 1.02], [-0.1, -0.02], [0.39, -0.02]] }, { c: [[0.88, -0.02], [0.88, 1.02], [0.39, 1.02]] }], [{ m: [0.76, 1.45] }, { l: [0.76, 0] }]] },
  o: { width: 0.78, paths: [[{ m: [0.39, 1.02] }, { c: [[-0.1, 1.02], [-0.1, -0.02], [0.39, -0.02]] }, { c: [[0.88, -0.02], [0.88, 1.02], [0.39, 1.02]] }]], dot: [0.39, 0.5] },
  m: { width: 1.1, paths: [[{ m: [0, 0] }, { l: [0, 1] }], [{ m: [0, 0.58] }, { c: [[0, 1.06], [0.55, 1.06], [0.55, 0.58]] }, { l: [0.55, 0] }], [{ m: [0.55, 0.58] }, { c: [[0.55, 1.06], [1.1, 1.06], [1.1, 0.58]] }, { l: [1.1, 0] }]] },
  w: { width: 1.04, paths: [[{ m: [0, 1] }, { l: [0.24, 0] }, { l: [0.52, 0.78] }, { l: [0.8, 0] }, { l: [1.04, 1] }]] },
};
const TRACK = 0.3;

function flatten(path: Seg[]): Pt[] {
  const out: Pt[] = [];
  let cur: Pt = [0, 0];
  for (const s of path) {
    if ('m' in s) { cur = s.m; out.push(cur); }
    else if ('l' in s) { cur = s.l; out.push(cur); }
    else {
      const [a, b, c] = s.c;
      for (let i = 1; i <= 24; i++) {
        const t = i / 24, u = 1 - t;
        out.push([u * u * u * cur[0] + 3 * u * u * t * a[0] + 3 * u * t * t * b[0] + t * t * t * c[0], u * u * u * cur[1] + 3 * u * u * t * a[1] + 3 * u * t * t * b[1] + t * t * t * c[1]]);
      }
      cur = c;
    }
  }
  return out;
}

/** Polylines (x-height units, y up) and dot centres of a word. */
export function wordStrokes(word: string): { lines: Pt[][]; dots: Pt[]; width: number } {
  const lines: Pt[][] = [];
  const dots: Pt[] = [];
  let x = 0;
  for (const ch of word) {
    const g = GLYPHS[ch];
    if (!g) throw new Error(`no glyph ${ch}`);
    for (const p of g.paths) lines.push(flatten(p).map(([px, py]) => [px + x, py] as Pt));
    if (g.dot) dots.push([g.dot[0] + x, g.dot[1]]);
    x += g.width + TRACK;
  }
  return { lines, dots, width: x - TRACK };
}

// ---- raster ---------------------------------------------------------------------------------------------------------

class Raster {
  readonly rgb: Float32Array;
  constructor(readonly w: number, readonly h: number) { this.rgb = new Float32Array(w * h * 3); }

  fill(fn: (x: number, y: number) => [number, number, number]): void {
    for (let y = 0; y < this.h; y++) for (let x = 0; x < this.w; x++) {
      const c = fn(x, y), o = (y * this.w + x) * 3;
      this.rgb[o] = c[0]; this.rgb[o + 1] = c[1]; this.rgb[o + 2] = c[2];
    }
  }

  /** Coverage mask (max over capsules) of a set of capsules in pixel space. */
  mask(caps: { a: Pt; b: Pt; r: number }[]): Float32Array {
    const m = new Float32Array(this.w * this.h);
    for (const { a, b, r } of caps) {
      const x0 = Math.max(0, Math.floor(Math.min(a[0], b[0]) - r - 1)), x1 = Math.min(this.w - 1, Math.ceil(Math.max(a[0], b[0]) + r + 1));
      const y0 = Math.max(0, Math.floor(Math.min(a[1], b[1]) - r - 1)), y1 = Math.min(this.h - 1, Math.ceil(Math.max(a[1], b[1]) + r + 1));
      const dx = b[0] - a[0], dy = b[1] - a[1], ll = dx * dx + dy * dy;
      for (let y = y0; y <= y1; y++) for (let x = x0; x <= x1; x++) {
        const px = x + 0.5 - a[0], py = y + 0.5 - a[1];
        const t = ll > 0 ? Math.max(0, Math.min(1, (px * dx + py * dy) / ll)) : 0;
        const d = Math.hypot(px - t * dx, py - t * dy) - r;
        const cov = Math.max(0, Math.min(1, 0.5 - d));
        const o = y * this.w + x;
        if (cov > m[o]!) m[o] = cov;
      }
    }
    return m;
  }

  paint(mask: Float32Array, color: [number, number, number] | ((x: number, y: number) => [number, number, number]), alpha = 1): void {
    for (let y = 0; y < this.h; y++) for (let x = 0; x < this.w; x++) {
      const i = y * this.w + x, a = mask[i]! * alpha;
      if (a <= 0) continue;
      const c = typeof color === 'function' ? color(x, y) : color;
      const o = i * 3;
      this.rgb[o] = this.rgb[o]! * (1 - a) + c[0] * a;
      this.rgb[o + 1] = this.rgb[o + 1]! * (1 - a) + c[1] * a;
      this.rgb[o + 2] = this.rgb[o + 2]! * (1 - a) + c[2] * a;
    }
  }

  png(): Buffer {
    const { w, h } = this;
    const raw = Buffer.alloc((w * 3 + 1) * h);
    for (let y = 0; y < h; y++) {
      raw[y * (w * 3 + 1)] = 0;
      for (let x = 0; x < w; x++) {
        for (let k = 0; k < 3; k++) {
          // ordered dither against banding in the dark gradient
          const v = this.rgb[(y * w + x) * 3 + k]! * 255 + (((x * 7 + y * 13) % 8) / 8 - 0.5);
          raw[y * (w * 3 + 1) + 1 + x * 3 + k] = Math.max(0, Math.min(255, Math.round(v)));
        }
      }
    }
    const chunk = (type: string, data: Buffer): Buffer => {
      const len = Buffer.alloc(4); len.writeUInt32BE(data.length);
      const td = Buffer.concat([Buffer.from(type, 'ascii'), data]);
      const crc = Buffer.alloc(4); crc.writeUInt32BE(crc32(td));
      return Buffer.concat([len, td, crc]);
    };
    const ihdr = Buffer.alloc(13);
    ihdr.writeUInt32BE(w, 0); ihdr.writeUInt32BE(h, 4); ihdr[8] = 8; ihdr[9] = 2; ihdr[10] = 0; ihdr[11] = 0; ihdr[12] = 0;
    return Buffer.concat([Buffer.from([0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a]), chunk('IHDR', ihdr), chunk('IDAT', deflateSync(raw, { level: 9 })), chunk('IEND', Buffer.alloc(0))]);
  }
}

const CRC_TABLE = (() => {
  const t = new Uint32Array(256);
  for (let n = 0; n < 256; n++) { let c = n; for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1; t[n] = c >>> 0; }
  return t;
})();
function crc32(buf: Buffer): number {
  let c = 0xffffffff;
  for (let i = 0; i < buf.length; i++) c = CRC_TABLE[(c ^ buf[i]!) & 0xff]! ^ (c >>> 8);
  return (c ^ 0xffffffff) >>> 0;
}

const hex = (h: number): [number, number, number] => [((h >> 16) & 255) / 255, ((h >> 8) & 255) / 255, (h & 255) / 255];
const INK = hex(0x0c0b0a);
const IVORY = hex(0xeedcc0);
const RED = hex(0xe5484d);

function background(r: Raster, cx: number, cy: number): void {
  const a = hex(0x1d1916), b = INK;
  const R = Math.hypot(r.w, r.h) * 0.62;
  r.fill((x, y) => {
    const t = Math.min(1, Math.hypot(x - cx, y - cy) / R);
    const s = t * t * (3 - 2 * t);
    return [a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s, a[2] + (b[2] - a[2]) * s];
  });
}

function drawWord(r: Raster, word: string, x: number, baseline: number, xh: number, stroke: number): void {
  const { lines, dots } = wordStrokes(word);
  const caps: { a: Pt; b: Pt; r: number }[] = [];
  for (const l of lines) for (let i = 1; i < l.length; i++) caps.push({ a: [x + l[i - 1]![0] * xh, baseline - l[i - 1]![1] * xh], b: [x + l[i]![0] * xh, baseline - l[i]![1] * xh], r: stroke });
  r.paint(r.mask(caps), IVORY);
  const dotCaps = dots.map((d) => ({ a: [x + d[0] * xh, baseline - d[1] * xh] as Pt, b: [x + d[0] * xh, baseline - d[1] * xh] as Pt, r: stroke * 1.25 }));
  r.paint(r.mask(dotCaps), RED);
}

export function renderBrandAssets(
  publicDir: string, parts: readonly { name: string; r: number }[], data: Float32Array, frames: number, channels: number,
): void {
  // ---- og.png: wordmark left, chronophotograph of the recorded fall right ----
  const og = new Raster(1200, 630);
  background(og, 840, 300);
  const floorY = 520;
  // floor line, fading at the ends
  const floorMask = og.mask([{ a: [560, floorY + 2], b: [1160, floorY + 2], r: 0.8 }]);
  og.paint(floorMask, (x) => { const t = Math.min(1, Math.min(x - 560, 1160 - x) / 120); return [IVORY[0] * t * 0.35 + INK[0], IVORY[1] * t * 0.35 + INK[1], IVORY[2] * t * 0.35 + INK[2]]; }, 0.6);

  // side view: screen x = world z, screen y = -world y
  const P = parts.length;
  const scale = 205;
  // frames from just before the push to the body at rest, sampled where the body moves most
  let groundFrame = frames - 1;
  const pelvisY = (f: number): number => (data[f * channels + 1]! + data[f * channels + 4]!) / 2;
  for (let f = 12; f < frames; f++) if (pelvisY(f) < 0.3) { groundFrame = f; break; }
  const picks: number[] = [];
  const first = 9, last = groundFrame;
  const N0 = 5;
  for (let i = 0; i < N0; i++) picks.push(Math.round(first + (last - first) * (i / (N0 - 1))));
  picks.push(Math.min(frames - 1, groundFrame + 8));
  let minZ = Infinity, maxZ = -Infinity;
  for (const f of picks) for (let i = 0; i < P * 2; i++) { const z = data[f * channels + i * 3 + 2]!; minZ = Math.min(minZ, z); maxZ = Math.max(maxZ, z); }
  const N = picks.length;
  const x0 = 905 - ((minZ + maxZ) / 2) * scale;
  picks.forEach((f, k) => {
    const caps: { a: Pt; b: Pt; r: number }[] = [];
    for (let i = 0; i < P; i++) {
      const o = f * channels + i * 6;
      caps.push({ a: [x0 + data[o + 2]! * scale, floorY - data[o + 1]! * scale], b: [x0 + data[o + 5]! * scale, floorY - data[o + 4]! * scale], r: parts[i]!.r * scale * 0.92 });
    }
    const lastOne = k === N - 1;
    const alpha = lastOne ? 1 : 0.14 + 0.36 * (k / (N - 1));
    og.paint(og.mask(caps), (x, y) => {
      const t = Math.max(0, Math.min(1, (floorY - y) / 380));
      const s = 0.82 + 0.18 * t;
      return [IVORY[0] * s, IVORY[1] * s, IVORY[2] * s];
    }, alpha);
  });
  drawWord(og, 'ragdom', 86, 318, 112, 9.5);
  writeFileSync(resolve(publicDir, 'og.png'), og.png());

  // ---- apple-touch-icon.png: the "r" with a red dot, on ink ----
  const icon = new Raster(180, 180);
  background(icon, 90, 70);
  {
    const { lines } = wordStrokes('r');
    const xh = 92, sx = 90 - 0.42 * xh, base = 90 + xh / 2;
    const caps: { a: Pt; b: Pt; r: number }[] = [];
    for (const l of lines) for (let i = 1; i < l.length; i++) caps.push({ a: [sx + l[i - 1]![0] * xh, base - l[i - 1]![1] * xh], b: [sx + l[i]![0] * xh, base - l[i]![1] * xh], r: 9 });
    icon.paint(icon.mask(caps), IVORY);
    icon.paint(icon.mask([{ a: [sx + 0.8 * xh, base - 0.12 * xh], b: [sx + 0.8 * xh, base - 0.12 * xh], r: 11 }]), RED);
  }
  writeFileSync(resolve(publicDir, 'apple-touch-icon.png'), icon.png());

  // ---- favicon.svg ----
  {
    const { lines } = wordStrokes('r');
    const xh = 17, sx = 16 - 0.42 * xh, base = 16 + xh / 2;
    const d = lines.map((l) => 'M' + l.filter((_, i) => i % 3 === 0 || i === l.length - 1).map((p) => `${(sx + p[0] * xh).toFixed(2)} ${(base - p[1] * xh).toFixed(2)}`).join(' L')).join(' ');
    const svg = `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 32 32"><rect width="32" height="32" rx="7" fill="#0c0b0a"/><path d="${d}" fill="none" stroke="#eedcc0" stroke-width="3.4" stroke-linecap="round" stroke-linejoin="round"/><circle cx="${(sx + 0.8 * xh).toFixed(2)}" cy="${(base - 0.12 * xh).toFixed(2)}" r="2.3" fill="#e5484d"/></svg>\n`;
    writeFileSync(resolve(publicDir, 'favicon.svg'), svg);
  }
  console.log('[brand] og.png, apple-touch-icon.png, favicon.svg');
}
