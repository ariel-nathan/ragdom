/**
 * Minimal glTF 2.0 reader for the clip bake (scripts/anim-bake.ts): .glb (binary container) or .gltf with external
 * .bin buffers. Reads only what the bake needs: the node tree (name, parent, rest TRS), skins (joint list) and
 * animations (per-channel keyframes: translation / rotation / scale, LINEAR or STEP). Data URIs and images are ignored.
 * The file is treated as data only: nothing in it is executed.
 */
import { readFileSync } from 'node:fs';
import { dirname, join } from 'node:path';

export interface GltfNode {
  readonly name: string;
  readonly parent: number;
  readonly children: readonly number[];
  readonly t: [number, number, number];
  /** xyzw */
  readonly r: [number, number, number, number];
  readonly s: [number, number, number];
}

export interface GltfChannel {
  readonly node: number;
  readonly path: 'translation' | 'rotation' | 'scale' | 'weights';
  readonly interpolation: 'LINEAR' | 'STEP' | 'CUBICSPLINE';
  readonly times: Float32Array;
  /** Flat values, 3 or 4 per key (CUBICSPLINE: in-tangent, value, out-tangent per key). */
  readonly values: Float32Array;
}

export interface GltfAnimation {
  readonly name: string;
  readonly duration: number;
  readonly channels: readonly GltfChannel[];
}

export interface GltfDoc {
  readonly nodes: readonly GltfNode[];
  readonly skins: readonly { readonly name: string; readonly joints: readonly number[] }[];
  readonly animations: readonly GltfAnimation[];
  readonly scenes: readonly { readonly nodes: readonly number[] }[];
}

interface Json {
  nodes?: { name?: string; children?: number[]; translation?: number[]; rotation?: number[]; scale?: number[]; matrix?: number[] }[];
  skins?: { name?: string; joints: number[] }[];
  animations?: { name?: string; channels: { sampler: number; target: { node?: number; path: string } }[]; samplers: { input: number; output: number; interpolation?: string }[] }[];
  accessors?: { bufferView?: number; byteOffset?: number; componentType: number; count: number; type: string; normalized?: boolean }[];
  bufferViews?: { buffer: number; byteOffset?: number; byteLength: number; byteStride?: number }[];
  buffers?: { uri?: string; byteLength: number }[];
  scenes?: { nodes?: number[] }[];
}

const NCOMP: Record<string, number> = { SCALAR: 1, VEC2: 2, VEC3: 3, VEC4: 4, MAT4: 16 };

export function readGltf(path: string): GltfDoc {
  const file = readFileSync(path);
  let json: Json;
  const buffers: Buffer[] = [];
  if (file.readUInt32LE(0) === 0x46546c67) {
    // GLB: 12-byte header, then chunks (length, type, data)
    let o = 12;
    let bin: Buffer | undefined;
    json = {};
    while (o + 8 <= file.length) {
      const len = file.readUInt32LE(o), type = file.readUInt32LE(o + 4);
      const data = file.subarray(o + 8, o + 8 + len);
      if (type === 0x4e4f534a) json = JSON.parse(data.toString('utf8')) as Json;
      else if (type === 0x004e4942) bin = data;
      o += 8 + len;
    }
    for (const b of json.buffers ?? []) {
      if (b.uri === undefined) buffers.push(bin ?? Buffer.alloc(0));
      else buffers.push(readFileSync(join(dirname(path), decodeURIComponent(b.uri))));
    }
  } else {
    json = JSON.parse(file.toString('utf8')) as Json;
    for (const b of json.buffers ?? []) {
      if (!b.uri || b.uri.startsWith('data:')) throw new Error('readGltf: embedded data URIs are not supported');
      buffers.push(readFileSync(join(dirname(path), decodeURIComponent(b.uri))));
    }
  }
  const accessor = (i: number): Float32Array => {
    const a = json.accessors![i]!;
    const nc = NCOMP[a.type]!;
    const out = new Float32Array(a.count * nc);
    if (a.bufferView === undefined) return out;
    const bv = json.bufferViews![a.bufferView]!;
    const buf = buffers[bv.buffer]!;
    const base = (bv.byteOffset ?? 0) + (a.byteOffset ?? 0);
    const csize = a.componentType === 5126 || a.componentType === 5125 ? 4 : a.componentType === 5123 || a.componentType === 5122 ? 2 : 1;
    const stride = bv.byteStride ?? nc * csize;
    for (let k = 0; k < a.count; k++) {
      for (let c = 0; c < nc; c++) {
        const p = base + k * stride + c * csize;
        let v: number;
        switch (a.componentType) {
          case 5126: v = buf.readFloatLE(p); break;
          case 5125: v = buf.readUInt32LE(p); break;
          case 5123: v = buf.readUInt16LE(p); if (a.normalized) v /= 65535; break;
          case 5122: v = buf.readInt16LE(p); if (a.normalized) v = Math.max(v / 32767, -1); break;
          case 5121: v = buf.readUInt8(p); if (a.normalized) v /= 255; break;
          case 5120: v = buf.readInt8(p); if (a.normalized) v = Math.max(v / 127, -1); break;
          default: throw new Error(`readGltf: component type ${a.componentType}`);
        }
        out[k * nc + c] = v;
      }
    }
    return out;
  };
  const jn = json.nodes ?? [];
  const parent = new Array<number>(jn.length).fill(-1);
  jn.forEach((n, i) => { for (const c of n.children ?? []) parent[c] = i; });
  const nodes: GltfNode[] = jn.map((n, i) => {
    if (n.matrix) throw new Error(`readGltf: node ${n.name ?? i} uses a matrix (not supported)`);
    const t = n.translation ?? [0, 0, 0], r = n.rotation ?? [0, 0, 0, 1], s = n.scale ?? [1, 1, 1];
    return { name: n.name ?? `node${i}`, parent: parent[i]!, children: n.children ?? [], t: [t[0]!, t[1]!, t[2]!], r: [r[0]!, r[1]!, r[2]!, r[3]!], s: [s[0]!, s[1]!, s[2]!] };
  });
  const animations: GltfAnimation[] = (json.animations ?? []).map((a, i) => {
    let duration = 0;
    const channels: GltfChannel[] = [];
    for (const ch of a.channels) {
      if (ch.target.node === undefined) continue;
      const smp = a.samplers[ch.sampler]!;
      const times = accessor(smp.input);
      if (times.length) duration = Math.max(duration, times[times.length - 1]!);
      channels.push({ node: ch.target.node, path: ch.target.path as GltfChannel['path'], interpolation: (smp.interpolation ?? 'LINEAR') as GltfChannel['interpolation'], times, values: accessor(smp.output) });
    }
    return { name: a.name ?? `anim${i}`, duration, channels };
  });
  return {
    nodes,
    skins: (json.skins ?? []).map((s, i) => ({ name: s.name ?? `skin${i}`, joints: s.joints })),
    animations,
    scenes: (json.scenes ?? []).map((s) => ({ nodes: s.nodes ?? [] })),
  };
}

/** Sample one channel at time t into out (3 or 4 values at o); rotations are nlerped on the short arc (LINEAR) or held (STEP). */
export function sampleChannel(ch: GltfChannel, t: number, out: Float64Array, o: number): void {
  const n = ch.path === 'rotation' ? 4 : 3;
  const T = ch.times, V = ch.values, K = T.length;
  const cubic = ch.interpolation === 'CUBICSPLINE';
  const val = (k: number, c: number): number => (cubic ? V[(3 * k + 1) * n + c]! : V[k * n + c]!);
  if (K === 1 || t <= T[0]!) { for (let c = 0; c < n; c++) out[o + c] = val(0, c); return; }
  if (t >= T[K - 1]!) { for (let c = 0; c < n; c++) out[o + c] = val(K - 1, c); return; }
  let lo = 0, hi = K - 1;
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (T[m]! <= t) lo = m; else hi = m; }
  const u = ch.interpolation === 'STEP' ? 0 : (t - T[lo]!) / (T[hi]! - T[lo]!);
  if (n === 4) {
    let d = 0;
    for (let c = 0; c < 4; c++) d += val(lo, c) * val(hi, c);
    const sgn = d < 0 ? -1 : 1;
    // slerp
    const dd = Math.min(1, Math.abs(d));
    let a = 1 - u, b = u;
    if (dd < 0.9995) { const th = Math.acos(dd), s = Math.sin(th); a = Math.sin((1 - u) * th) / s; b = Math.sin(u * th) / s; }
    let l = 0;
    for (let c = 0; c < 4; c++) { out[o + c] = a * val(lo, c) + b * sgn * val(hi, c); l += out[o + c]! * out[o + c]!; }
    l = Math.sqrt(l);
    for (let c = 0; c < 4; c++) out[o + c] = out[o + c]! / l;
  } else {
    for (let c = 0; c < n; c++) out[o + c] = val(lo, c) + u * (val(hi, c) - val(lo, c));
  }
}
