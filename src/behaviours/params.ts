/**
 * Behaviour parameters: declaration checking, validation/defaulting, type
 * inference for authors (`defineBehaviour`) and plain-JSON descriptions.
 *
 * Policy (decided here, the contract is silent):
 *  - Unknown keys THROW, listing the valid keys.
 *  - A key whose value is `undefined` counts as missing and takes the default.
 *  - Wrong value type, non-finite numbers and strings not in `options` THROW.
 *  - Numbers outside [min, max] are CLAMPED by default and reported (the stack
 *    turns each report into a `paramClamped` event). Pass `{ strict: true }`
 *    (or `createBehaviourStack(rig, rng, { strictParams: true })`) to throw instead.
 *  - Specs themselves are checked once by `defineBehaviour` / `checkParamSpecs`
 *    (default type matches min/max/options, default within range, ...).
 */
import type { RigInfo } from '../rig/types.js';
import type { Behaviour, BehaviourDef, ParamSpec } from './types.js';

export type ParamValue = number | boolean | string;

/** Value type of one spec: a union of literals for `options`, else the type of `default`. */
export type InferParam<S> = S extends { readonly options: readonly (infer O)[] }
  ? O extends string ? O : string
  : S extends { readonly default: infer D }
    ? D extends number ? number : D extends boolean ? boolean : D extends string ? string : never
    : never;

/** Parameter object type inferred from a params declaration. */
export type InferParams<S> = { -readonly [K in keyof S]: InferParam<S[K]> };

/** What `defineBehaviour` takes: like BehaviourDef, but P is inferred from `params`. */
export interface BehaviourDeclaration<S extends Readonly<Record<string, ParamSpec>>> {
  readonly id: string;
  readonly doc: string;
  readonly params: S;
  /** `params` is live: the stack updates it in place on LayerHandle.setParams (see Behaviour.onParams). */
  create(params: Readonly<InferParams<S>>, rig: RigInfo): Behaviour<InferParams<S>>;
}

/**
 * Declare a behaviour with full type inference from the params declaration:
 *
 *     export const sway = defineBehaviour({
 *       id: 'sway', doc: 'Gentle standing sway.',
 *       params: {
 *         amplitude: { default: 0.05, min: 0, max: 0.3, unit: 'rad', doc: 'Peak lean.' },
 *         side: { default: 'both', options: ['both', 'left', 'right'], doc: '...' },
 *       },
 *       create(params, rig) { params.amplitude; // number
 *                             params.side;      // 'both' | 'left' | 'right'
 *                             return { update: (ctx) => 'running' }; },
 *     });
 *
 * The specs are checked immediately (throws on inconsistent declarations).
 */
export function defineBehaviour<const S extends Readonly<Record<string, ParamSpec>>>(
  decl: BehaviourDeclaration<S>,
): BehaviourDef<InferParams<S>> {
  if (typeof decl.id !== 'string' || decl.id.length === 0) throw new TypeError('defineBehaviour: id must be a non-empty string');
  if (typeof decl.create !== 'function') throw new TypeError(`defineBehaviour(${decl.id}): create must be a function`);
  checkParamSpecs(decl.id, decl.params);
  return Object.freeze({
    id: decl.id,
    doc: decl.doc,
    params: decl.params,
    create: decl.create,
  }) as unknown as BehaviourDef<InferParams<S>>;
}

/** Throws if a params declaration is inconsistent. */
export function checkParamSpecs(id: string, params: Readonly<Record<string, ParamSpec>>): void {
  for (const [name, spec] of Object.entries(params)) {
    const where = `behaviour '${id}' param '${name}'`;
    const d = spec.default;
    if (typeof spec.doc !== 'string') throw new TypeError(`${where}: doc must be a string`);
    if (typeof d === 'number') {
      if (!Number.isFinite(d)) throw new TypeError(`${where}: default must be finite`);
      if (spec.options) throw new TypeError(`${where}: options are only allowed for string params`);
      if (spec.min !== undefined && spec.max !== undefined && spec.min > spec.max) throw new RangeError(`${where}: min > max`);
      if (spec.min !== undefined && d < spec.min) throw new RangeError(`${where}: default ${d} < min ${spec.min}`);
      if (spec.max !== undefined && d > spec.max) throw new RangeError(`${where}: default ${d} > max ${spec.max}`);
    } else if (typeof d === 'boolean') {
      if (spec.min !== undefined || spec.max !== undefined || spec.options) throw new TypeError(`${where}: boolean params take no min/max/options`);
    } else if (typeof d === 'string') {
      if (spec.min !== undefined || spec.max !== undefined) throw new TypeError(`${where}: string params take no min/max`);
      if (spec.options && !spec.options.includes(d)) throw new RangeError(`${where}: default '${d}' is not one of ${spec.options.join(', ')}`);
    } else {
      throw new TypeError(`${where}: default must be a number, boolean or string`);
    }
  }
}

export interface ParamClamp {
  readonly param: string;
  readonly requested: number;
  readonly value: number;
}

export interface ValidatedParams<P> {
  /** Complete, frozen parameter object. */
  readonly values: Readonly<P>;
  /** Numbers that were clamped into [min, max] (empty in strict mode, which throws instead). */
  readonly clamped: readonly ParamClamp[];
}

/** Validate and default `input` against `def.params` (policy in the file header). */
export function validateParams<P extends object>(
  def: BehaviourDef<P>,
  input?: Partial<P> | null,
  options: { readonly strict?: boolean } = {},
): ValidatedParams<P> {
  const specs = def.params as Readonly<Record<string, ParamSpec>>;
  const out: Record<string, ParamValue> = {};
  const clamped: ParamClamp[] = [];
  const given = (input ?? {}) as Readonly<Record<string, unknown>>;
  for (const key of Object.keys(given)) {
    if (!Object.prototype.hasOwnProperty.call(specs, key)) {
      const valid = Object.keys(specs);
      throw new RangeError(`behaviour '${def.id}': unknown param '${key}'. Valid params: ${valid.length ? valid.join(', ') : '(none)'}`);
    }
  }
  for (const [name, spec] of Object.entries(specs)) {
    const raw = given[name];
    const where = `behaviour '${def.id}' param '${name}'`;
    if (raw === undefined) {
      out[name] = spec.default;
      continue;
    }
    const d = spec.default;
    if (typeof d === 'number') {
      if (typeof raw !== 'number') throw new TypeError(`${where}: expected a number, got ${typeof raw}`);
      if (!Number.isFinite(raw)) throw new RangeError(`${where}: must be finite, got ${raw}`);
      let v = raw;
      if (spec.min !== undefined && v < spec.min) v = spec.min;
      if (spec.max !== undefined && v > spec.max) v = spec.max;
      if (v !== raw) {
        if (options.strict) throw new RangeError(`${where}: ${raw} is outside [${spec.min ?? '-inf'}, ${spec.max ?? 'inf'}]`);
        clamped.push({ param: name, requested: raw, value: v });
      }
      out[name] = v;
    } else if (typeof d === 'boolean') {
      if (typeof raw !== 'boolean') throw new TypeError(`${where}: expected a boolean, got ${typeof raw}`);
      out[name] = raw;
    } else {
      if (typeof raw !== 'string') throw new TypeError(`${where}: expected a string, got ${typeof raw}`);
      if (spec.options && !spec.options.includes(raw)) throw new RangeError(`${where}: '${raw}' is not one of ${spec.options.join(', ')}`);
      out[name] = raw;
    }
  }
  return { values: Object.freeze(out) as unknown as Readonly<P>, clamped };
}

/** Plain-JSON description of one parameter. */
export interface ParamDescription {
  readonly name: string;
  readonly type: 'number' | 'boolean' | 'string';
  readonly default: ParamValue;
  readonly min?: number;
  readonly max?: number;
  readonly options?: readonly string[];
  readonly unit?: string;
  readonly doc: string;
}

export interface BehaviourDescription {
  readonly id: string;
  readonly doc: string;
  readonly params: readonly ParamDescription[];
}

/** Plain-JSON description (id, doc, params in declaration order) for docs and tuning UIs. */
export function describeBehaviour<P extends object>(def: BehaviourDef<P>): BehaviourDescription {
  const params: ParamDescription[] = [];
  for (const [name, spec] of Object.entries(def.params as Readonly<Record<string, ParamSpec>>)) {
    const p: { -readonly [K in keyof ParamDescription]: ParamDescription[K] } = {
      name,
      type: typeof spec.default as 'number' | 'boolean' | 'string',
      default: spec.default,
      doc: spec.doc,
    };
    if (spec.min !== undefined) p.min = spec.min;
    if (spec.max !== undefined) p.max = spec.max;
    if (spec.options !== undefined) p.options = [...spec.options];
    if (spec.unit !== undefined) p.unit = spec.unit;
    params.push(p);
  }
  return { id: def.id, doc: def.doc, params };
}
