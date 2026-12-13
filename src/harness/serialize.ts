/**
 * Binary `.rec` format for `Recording`s. Works in Node and in the browser (only
 * typed arrays, DataView, TextEncoder/TextDecoder).
 *
 *   bytes 0..3    magic "ARRC"
 *   bytes 4..7    u32 LE  format version (1)
 *   bytes 8..11   u32 LE  header length H in bytes
 *   bytes 12..    H bytes of UTF-8 JSON header, then zero padding to a multiple of 4
 *   then raw little-endian blocks, in the order the header lists them:
 *     poses (f32 x posesLength), each track (f32 x steps), then every "blob" (f32 or u32)
 *
 * The header holds metadata, bodies (shape typed arrays are replaced by blob
 * references), run-length-encoded postures, events, track names and block sizes,
 * so the file is self-describing. Non-finite numbers inside the JSON (event data)
 * are written as {"$f":"NaN"} and restored.
 *
 * Shapes: convexHull / mesh / heightField arrays round-trip exactly by default.
 * A single shape larger than `maxShapeBytes` (default 8 MiB) is replaced by its
 * axis-aligned bounding box (a `box` shape) and listed in
 * `DecodedRecording.approximatedBodies`.
 *
 * Size: poses cost 28 bytes per body per step (1.68 KB per body per simulated
 * second at 60 Hz); tracks cost 4 bytes per track per step (about 3.1 KB/s for the
 * 13 tracks the recorder writes). No quantisation or decimation.
 */
import { POSE_STRIDE } from '../core/types.js';
import type { ShapeDesc } from '../core/types.js';
import type { Posture } from '../sensors/types.js';
import type { BodyView } from '../world/types.js';
import { POSTURES, STANDARD_TRACKS } from './postures.js';
import type { RecordedEvent, Recording, RecordingTracks } from './types.js';

export const REC_MAGIC = 'ARRC';
export const REC_VERSION = 1;
export const DEFAULT_MAX_SHAPE_BYTES = 8 * 1024 * 1024;

export interface EncodeOptions {
  /** Shapes whose typed arrays exceed this many bytes are stored as a bounding box. */
  readonly maxShapeBytes?: number;
}

export interface DecodedRecording {
  readonly recording: Recording;
  readonly version: number;
  /** Indices into `recording.bodies` whose shape was replaced by a bounding box on encode. */
  readonly approximatedBodies: readonly number[];
}

const LITTLE_ENDIAN = new Uint8Array(new Uint16Array([1]).buffer)[0] === 1;

type Blob = Float32Array | Uint32Array;
interface BlobInfo {
  readonly type: 'f32' | 'u32';
  readonly length: number;
}
interface BodyHeader {
  readonly body: number;
  readonly name: string;
  readonly role: BodyView['role'];
  readonly character: number;
  readonly part: number;
  readonly mass: number;
  readonly shape: Record<string, unknown>;
  readonly approximated?: true;
}

function jsonReplacer(_k: string, v: unknown): unknown {
  return typeof v === 'number' && !Number.isFinite(v) ? { $f: String(v) } : v;
}
function jsonReviver(_k: string, v: unknown): unknown {
  if (v !== null && typeof v === 'object' && '$f' in v && typeof (v as { $f: unknown }).$f === 'string') return Number((v as { $f: string }).$f);
  return v;
}

function writeFloats(dst: Uint8Array, offset: number, src: Float32Array | Uint32Array): void {
  if (LITTLE_ENDIAN) {
    dst.set(new Uint8Array(src.buffer, src.byteOffset, src.byteLength), offset);
    return;
  }
  const dv = new DataView(dst.buffer, dst.byteOffset, dst.byteLength);
  if (src instanceof Float32Array) for (let i = 0; i < src.length; i++) dv.setFloat32(offset + i * 4, src[i]!, true);
  else for (let i = 0; i < src.length; i++) dv.setUint32(offset + i * 4, src[i]!, true);
}

function readF32(bytes: Uint8Array, offset: number, length: number): Float32Array {
  if (LITTLE_ENDIAN) return new Float32Array(bytes.slice(offset, offset + length * 4).buffer);
  const out = new Float32Array(length);
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  for (let i = 0; i < length; i++) out[i] = dv.getFloat32(offset + i * 4, true);
  return out;
}

function readU32(bytes: Uint8Array, offset: number, length: number): Uint32Array {
  if (LITTLE_ENDIAN) return new Uint32Array(bytes.slice(offset, offset + length * 4).buffer);
  const out = new Uint32Array(length);
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  for (let i = 0; i < length; i++) out[i] = dv.getUint32(offset + i * 4, true);
  return out;
}

function boundsBox(points: Float32Array, stride: number): ShapeDesc {
  let mx = 0;
  let my = 0;
  let mz = 0;
  for (let i = 0; i + 2 < points.length; i += stride) {
    mx = Math.max(mx, Math.abs(points[i]!));
    my = Math.max(my, Math.abs(points[i + 1]!));
    mz = Math.max(mz, Math.abs(points[i + 2]!));
  }
  return { kind: 'box', halfExtents: [mx, my, mz] };
}

function shapeToHeader(shape: ShapeDesc, blobs: Blob[], infos: BlobInfo[], maxBytes: number): { shape: Record<string, unknown>; approximated: boolean } {
  const addBlob = (b: Blob): number => {
    blobs.push(b);
    infos.push({ type: b instanceof Float32Array ? 'f32' : 'u32', length: b.length });
    return blobs.length - 1;
  };
  switch (shape.kind) {
    case 'convexHull':
      if (shape.points.byteLength > maxBytes) return { shape: boundsBox(shape.points, 3) as unknown as Record<string, unknown>, approximated: true };
      return { shape: { kind: 'convexHull', points: addBlob(shape.points) }, approximated: false };
    case 'mesh':
      if (shape.vertices.byteLength + shape.indices.byteLength > maxBytes) {
        return { shape: boundsBox(shape.vertices, 3) as unknown as Record<string, unknown>, approximated: true };
      }
      return { shape: { kind: 'mesh', vertices: addBlob(shape.vertices), indices: addBlob(shape.indices) }, approximated: false };
    case 'heightField':
      if (shape.heights.byteLength > maxBytes) {
        let m = 0;
        for (let i = 0; i < shape.heights.length; i++) m = Math.max(m, Math.abs(shape.heights[i]!));
        return { shape: { kind: 'box', halfExtents: [shape.size / 2, m, shape.size / 2] }, approximated: true };
      }
      return { shape: { kind: 'heightField', samples: shape.samples, size: shape.size, heights: addBlob(shape.heights) }, approximated: false };
    default:
      return { shape: { ...shape }, approximated: false };
  }
}

export function encodeRecording(rec: Recording, options: EncodeOptions = {}): Uint8Array {
  const maxBytes = options.maxShapeBytes ?? DEFAULT_MAX_SHAPE_BYTES;
  const blobs: Blob[] = [];
  const blobInfos: BlobInfo[] = [];
  const bodies: BodyHeader[] = rec.bodies.map((b) => {
    const { shape, approximated } = shapeToHeader(b.shape, blobs, blobInfos, maxBytes);
    const h: BodyHeader = { body: b.body, name: b.name, role: b.role, character: b.character, part: b.part, mass: b.mass, shape };
    return approximated ? { ...h, approximated: true } : h;
  });

  const trackNames: string[] = [...STANDARD_TRACKS, ...Object.keys(rec.tracks.extra)];
  const trackData: Float32Array[] = [
    ...STANDARD_TRACKS.map((n) => rec.tracks[n]),
    ...Object.keys(rec.tracks.extra).map((n) => rec.tracks.extra[n]!),
  ];

  const runs: [number, number][] = [];
  for (const p of rec.posture) {
    const code = Math.max(0, POSTURES.indexOf(p));
    const last = runs[runs.length - 1];
    if (last && last[0] === code) last[1]++;
    else runs.push([code, 1]);
  }

  const header = {
    format: 'active-ragdoll-recording',
    version: REC_VERSION,
    scenario: rec.scenario,
    seed: rec.seed,
    dt: rec.dt,
    steps: rec.steps,
    posesLength: rec.poses.length,
    poseStride: POSE_STRIDE,
    bodies,
    postureNames: POSTURES,
    postureRuns: runs,
    events: rec.events,
    ...(rec.meta ? { meta: rec.meta } : {}),
    tracks: trackNames,
    blobs: blobInfos,
  };
  const headerBytes = new TextEncoder().encode(JSON.stringify(header, jsonReplacer));
  const headerEnd = 12 + headerBytes.length;
  const dataStart = (headerEnd + 3) & ~3;
  let total = dataStart + rec.poses.length * 4;
  for (const t of trackData) total += t.length * 4;
  for (const b of blobs) total += b.length * 4;

  const out = new Uint8Array(total);
  const dv = new DataView(out.buffer);
  for (let i = 0; i < 4; i++) out[i] = REC_MAGIC.charCodeAt(i);
  dv.setUint32(4, REC_VERSION, true);
  dv.setUint32(8, headerBytes.length, true);
  out.set(headerBytes, 12);
  let o = dataStart;
  writeFloats(out, o, rec.poses);
  o += rec.poses.length * 4;
  for (const t of trackData) {
    writeFloats(out, o, t);
    o += t.length * 4;
  }
  for (const b of blobs) {
    writeFloats(out, o, b);
    o += b.length * 4;
  }
  return out;
}

export function decodeRecordingDetailed(input: Uint8Array | ArrayBuffer): DecodedRecording {
  const bytes = input instanceof Uint8Array ? input : new Uint8Array(input);
  if (bytes.length < 12) throw new Error('Not a recording: file is too short');
  for (let i = 0; i < 4; i++) {
    if (bytes[i] !== REC_MAGIC.charCodeAt(i)) throw new Error('Not a recording: bad magic (expected "ARRC")');
  }
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const version = dv.getUint32(4, true);
  if (version !== REC_VERSION) throw new Error(`Unsupported recording version ${version} (this build reads version ${REC_VERSION})`);
  const headerLen = dv.getUint32(8, true);
  if (12 + headerLen > bytes.length) throw new Error('Corrupt recording: header runs past the end of the file');
  const header = JSON.parse(new TextDecoder().decode(bytes.subarray(12, 12 + headerLen)), jsonReviver) as {
    scenario: string;
    seed: number;
    dt: number;
    steps: number;
    posesLength: number;
    bodies: BodyHeader[];
    postureNames: string[];
    postureRuns: [number, number][];
    events: RecordedEvent[];
    meta?: Recording['meta'];
    tracks: string[];
    blobs: BlobInfo[];
  };
  let o = (12 + headerLen + 3) & ~3;
  const need = (floats: number): void => {
    if (o + floats * 4 > bytes.length) throw new Error('Corrupt recording: data block runs past the end of the file');
  };
  need(header.posesLength);
  const poses = readF32(bytes, o, header.posesLength);
  o += header.posesLength * 4;

  const tracksByName = new Map<string, Float32Array>();
  for (const name of header.tracks) {
    need(header.steps);
    tracksByName.set(name, readF32(bytes, o, header.steps));
    o += header.steps * 4;
  }
  const blobs: Blob[] = [];
  for (const info of header.blobs) {
    need(info.length);
    blobs.push(info.type === 'f32' ? readF32(bytes, o, info.length) : readU32(bytes, o, info.length));
    o += info.length * 4;
  }

  const f32 = (i: unknown): Float32Array => blobs[i as number] as Float32Array;
  const approximated: number[] = [];
  const bodies: BodyView[] = header.bodies.map((b, idx) => {
    const s = b.shape;
    let shape: ShapeDesc;
    switch (s.kind) {
      case 'convexHull':
        shape = { kind: 'convexHull', points: f32(s.points) };
        break;
      case 'mesh':
        shape = { kind: 'mesh', vertices: f32(s.vertices), indices: blobs[s.indices as number] as Uint32Array };
        break;
      case 'heightField':
        shape = { kind: 'heightField', samples: s.samples as number, size: s.size as number, heights: f32(s.heights) };
        break;
      default:
        shape = s as unknown as ShapeDesc;
    }
    if (b.approximated) approximated.push(idx);
    return { body: b.body, name: b.name, role: b.role, character: b.character, part: b.part, shape, mass: b.mass };
  });

  const posture: Posture[] = [];
  for (const [code, count] of header.postureRuns) {
    const name = (header.postureNames[code] ?? 'other') as Posture;
    for (let i = 0; i < count; i++) posture.push(name);
  }
  if (posture.length !== header.steps) throw new Error('Corrupt recording: posture count does not match step count');

  const get = (n: string): Float32Array => tracksByName.get(n) ?? new Float32Array(header.steps).fill(Number.NaN);
  const extra: Record<string, Float32Array> = {};
  for (const [name, arr] of tracksByName) if (!(STANDARD_TRACKS as readonly string[]).includes(name)) extra[name] = arr;
  const tracks: RecordingTracks = {
    comHeight: get('comHeight'),
    comSpeed: get('comSpeed'),
    uprightness: get('uprightness'),
    stabilityMargin: get('stabilityMargin'),
    maxPartSpeed: get('maxPartSpeed'),
    maxJointSeparation: get('maxJointSeparation'),
    maxLimitViolationDeg: get('maxLimitViolationDeg'),
    assistForce: get('assistForce'),
    stepMs: get('stepMs'),
    extra,
  };
  const recording: Recording = {
    scenario: header.scenario,
    seed: header.seed,
    dt: header.dt,
    steps: header.steps,
    bodies,
    poses,
    posture,
    tracks,
    events: header.events,
    ...(header.meta ? { meta: header.meta } : {}),
  };
  return { recording, version, approximatedBodies: approximated };
}

export function decodeRecording(input: Uint8Array | ArrayBuffer): Recording {
  return decodeRecordingDetailed(input).recording;
}
