/**
 * Recorded clips: the real simulation, captured at build time (site/scripts/record.ts) and replayed by the
 * landing page. A clip is `frames` frames of `channels` numbers (per part its position in metres and its quaternion,
 * 7 numbers, then 3 per wound point),
 * quantised to QUANTUM, delta-coded frame to frame and written as zigzag varints. Shared by the recorder (encode) and
 * the page (decode); no dependencies.
 */
export const QUANTUM = 0.002;

export interface ClipEvent {
  /** Seconds from the start of the clip. */
  readonly t: number;
  /** Short label, e.g. "balance lost". */
  readonly text: string;
  /** 'hit' | 'fall' | 'rest' | 'up' | 'stage' | 'walk' | 'info' */
  readonly kind: string;
}

export interface ClipMeta {
  readonly id: string;
  /** Served path of the binary (hashed file name). */
  readonly file: string;
  readonly bytes: number;
  readonly fps: number;
  readonly frames: number;
  /** Number of wound markers (each 3 channels after the parts). */
  readonly markers: number;
  /** Frame at which each marker appears. */
  readonly markerFrames: readonly number[];
  /** [minX, minY, minZ, maxX, maxY, maxZ] over the whole clip. */
  readonly bounds: readonly number[];
  /** 'fit': a still camera framing the whole clip; 'follow': the camera tracks the pelvis. */
  readonly camera: 'fit' | 'follow';
  /** Azimuth of the camera around +Y, radians from +Z toward +X. */
  readonly azimuth: number;
  readonly events: readonly ClipEvent[];
}

export interface ClipManifest {
  /** Per rig part: name, and for the 2D drawing a segment in the part's frame (end points a, b) with its radius (m). */
  readonly parts: readonly { readonly name: string; readonly r: number; readonly a: readonly number[]; readonly b: readonly number[] }[];
  readonly clips: Record<string, ClipMeta>;
}

export function encodeClip(values: Float32Array, frames: number, channels: number): Uint8Array {
  const out: number[] = [];
  const prev = new Int32Array(channels);
  for (let f = 0; f < frames; f++) {
    for (let c = 0; c < channels; c++) {
      const q = Math.round(values[f * channels + c]! / QUANTUM);
      const d = q - prev[c]!;
      prev[c] = q;
      let z = d >= 0 ? d * 2 : -d * 2 - 1; // zigzag
      while (z >= 0x80) { out.push((z & 0x7f) | 0x80); z = Math.floor(z / 128); }
      out.push(z);
    }
  }
  return Uint8Array.from(out);
}

export function decodeClip(bytes: Uint8Array, frames: number, channels: number): Float32Array {
  const out = new Float32Array(frames * channels);
  const prev = new Int32Array(channels);
  let p = 0;
  for (let f = 0; f < frames; f++) {
    for (let c = 0; c < channels; c++) {
      let z = 0, mul = 1, b: number;
      do { b = bytes[p++]!; z += (b & 0x7f) * mul; mul *= 128; } while (b & 0x80);
      const d = z & 1 ? -(z + 1) / 2 : z / 2;
      const q = prev[c]! + d;
      prev[c] = q;
      out[f * channels + c] = q * QUANTUM;
    }
  }
  return out;
}
