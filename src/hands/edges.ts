/**
 * Grabbable edges a host registers: bars, rails and ledge lips as world-space segments. A character's Hands catch the
 * nearest one within reach (Hands.tryCatch) and grab with a hinge about the segment. Pure geometry, allocation-free
 * queries.
 */
import type { Vec3 } from '../core/types.js';
import type { BodyId } from '../backend/types.js';

export type EdgeKind = 'bar' | 'ledge';

export interface EdgeDesc {
  readonly name?: string;
  /** Segment end points (world, m). */
  readonly a: Vec3;
  readonly b: Vec3;
  /** 'bar': a round rail grabbed from any side (hand wraps it); 'ledge': a corner whose top face is grabbed (hook grip). */
  readonly kind?: EdgeKind;
  /** Bar radius (m); ledges 0. Default 0.02 for bars. */
  readonly radius?: number;
  /** Ledge: unit normal of the top face (default +Y). */
  readonly up?: Vec3;
  /** Ledge: unit horizontal normal of the drop face, pointing away from the solid (out over the drop). Required for ledges. */
  readonly out?: Vec3;
  /** Body the edge belongs to (constraint parent); -1 / undefined = the static world. */
  readonly body?: BodyId;
}

export interface Edge {
  readonly id: number;
  readonly name: string;
  readonly kind: EdgeKind;
  readonly a: Float64Array;
  readonly b: Float64Array;
  /** Unit direction a -> b and length. */
  readonly dir: Float64Array;
  readonly length: number;
  readonly radius: number;
  readonly up: Float64Array;
  readonly out: Float64Array;
  readonly body: BodyId;
}

/** Shared list of grabbable edges (one per world; several characters' Hands may share it). */
export class EdgeRegistry {
  readonly edges: Edge[] = [];
  private nextId = 0;

  add(desc: EdgeDesc): Edge {
    const a = Float64Array.from(desc.a), b = Float64Array.from(desc.b);
    const d = new Float64Array([b[0]! - a[0]!, b[1]! - a[1]!, b[2]! - a[2]!]);
    const len = Math.hypot(d[0]!, d[1]!, d[2]!);
    if (!(len > 1e-6)) throw new RangeError('EdgeRegistry.add: degenerate segment');
    d[0] = d[0]! / len; d[1] = d[1]! / len; d[2] = d[2]! / len;
    const kind = desc.kind ?? 'bar';
    if (kind === 'ledge' && !desc.out) throw new RangeError('EdgeRegistry.add: a ledge needs `out`');
    const e: Edge = {
      id: this.nextId++, name: desc.name ?? `edge${this.nextId}`, kind, a, b, dir: d, length: len,
      radius: desc.radius ?? (kind === 'bar' ? 0.02 : 0),
      up: Float64Array.from(desc.up ?? [0, 1, 0]), out: Float64Array.from(desc.out ?? [0, 0, 0]),
      body: desc.body ?? -1,
    };
    this.edges.push(e);
    return e;
  }

  remove(edge: Edge | number): void {
    const id = typeof edge === 'number' ? edge : edge.id;
    const i = this.edges.findIndex((e) => e.id === id);
    if (i >= 0) this.edges.splice(i, 1);
  }

  clear(): void {
    this.edges.length = 0;
  }
}

/** Parameter t in [0, length] of the point on `e` closest to p (world), written to out (xyz); returns the distance. */
export function closestOnEdge(e: Edge, px: number, py: number, pz: number, out: Float64Array, margin = 0): number {
  const a = e.a, d = e.dir;
  let t = (px - a[0]!) * d[0]! + (py - a[1]!) * d[1]! + (pz - a[2]!) * d[2]!;
  const lo = Math.min(margin, e.length / 2), hi = e.length - lo;
  t = t < lo ? lo : t > hi ? hi : t;
  out[0] = a[0]! + d[0]! * t; out[1] = a[1]! + d[1]! * t; out[2] = a[2]! + d[2]! * t;
  const dx = px - out[0]!, dy = py - out[1]!, dz = pz - out[2]!;
  return Math.sqrt(dx * dx + dy * dy + dz * dz);
}
