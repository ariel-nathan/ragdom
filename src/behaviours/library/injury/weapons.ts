/**
 * Weapon profiles: a host states per weapon how severe and how lethal a hit is, per zone, instead of reverse-engineering
 * the impulse scale (severity = impulse / kind refImpulse, so an 18 N·s sidearm round is a 0.6 bullet).
 *
 *   const revolver = createWeaponProfile({ kind: 'bullet', severity: 0.85, mortalZones: { head: [1.2, 2], chest: [3, 5] } });
 *   injury.applyHit({ part, direction, impulse: 18, weapon: revolver });
 *
 * Everything a profile says can still be overridden per hit (`damage`, `lethal`, `mortal`, `knockout`, ...).
 */
import { HIT_KINDS, ZONES, type HitKind, type Zone } from './zones.js';

/** What a severity function sees. */
export interface WeaponContext {
  readonly zone: Zone;
  /** +1 left, -1 right, 0 midline. */
  readonly side: number;
  readonly part: string;
  /** Physical impulse of the hit (N·s). */
  readonly impulse: number;
  readonly kind: HitKind;
  /** Surface point in the part's rest axes (from its centre of mass). */
  readonly local: readonly [number, number, number];
}

export interface WeaponSpec {
  readonly kind: HitKind;
  /** Impulse (N·s) that maps to severity 1 for this weapon (instead of the kind's refImpulse). */
  readonly refImpulse?: number;
  /** Severity 0..1: one number for every zone, a per-zone table (zones not listed: impulse / refImpulse), or a function. */
  readonly severity?: number | Partial<Record<Zone, number>> | ((ctx: WeaponContext) => number);
  /** Zones where a hit kills outright (a list), or per zone true / false (force / forbid) or a severity threshold (kills at
   *  or above it, whatever the kind and the `instantKill` config). Zones not listed: the zone table decides. */
  readonly lethalZones?: readonly Zone[] | Partial<Record<Zone, boolean | number>>;
  /** Zones where a hit is mortal: the full reaction, then death after a delay. A list (the director's `mortalDelay`
   *  range, seeded), or per zone true, seconds, or a [min, max] range (seeded). */
  readonly mortalZones?: readonly Zone[] | Partial<Record<Zone, boolean | number | readonly [number, number]>>;
  /** false: this weapon never knocks out. */
  readonly knockout?: boolean;
  /** Knockouts land this many seconds after the hit (the reaction plays first). */
  readonly knockoutDelay?: number;
  /** Force / forbid an opened artery, for every zone or per zone. */
  readonly arterial?: boolean | Partial<Record<Zone, boolean>>;
  /** A trunk-snap stagger after every hit (strength 0..1 of the measured budget, see staggerImpulse). */
  readonly stagger?: number;
}

/** A validated, frozen weapon profile (createWeaponProfile). */
export interface WeaponProfile extends WeaponSpec {
  readonly __weapon: true;
}

const isZoneList = (v: unknown): v is readonly Zone[] => Array.isArray(v);

function checkZones(name: string, v: object | undefined): void {
  if (!v) return;
  const keys = isZoneList(v) ? (v as readonly string[]) : Object.keys(v);
  for (const z of keys) if (!ZONES.includes(z as Zone)) throw new Error(`createWeaponProfile: ${name}: unknown zone '${z}'`);
}

/** Validate and freeze a weapon profile. Throws on an unknown kind or zone, or a number out of range. */
export function createWeaponProfile(spec: WeaponSpec): WeaponProfile {
  if (!HIT_KINDS.includes(spec.kind)) throw new Error(`createWeaponProfile: unknown kind '${String(spec.kind)}'`);
  if (spec.refImpulse !== undefined && !(spec.refImpulse > 0 && Number.isFinite(spec.refImpulse))) throw new Error('createWeaponProfile: refImpulse must be a finite number > 0');
  const sv = spec.severity;
  if (typeof sv === 'number' && !(sv >= 0 && sv <= 1)) throw new Error('createWeaponProfile: severity must be in 0..1');
  if (sv && typeof sv === 'object') {
    checkZones('severity', sv);
    for (const [z, v] of Object.entries(sv)) if (!(typeof v === 'number' && v >= 0 && v <= 1)) throw new Error(`createWeaponProfile: severity.${z} must be in 0..1`);
  }
  checkZones('lethalZones', spec.lethalZones);
  checkZones('mortalZones', spec.mortalZones);
  if (spec.mortalZones && !isZoneList(spec.mortalZones)) {
    for (const [z, v] of Object.entries(spec.mortalZones)) {
      const ok = typeof v === 'boolean' || (typeof v === 'number' && v >= 0) || (Array.isArray(v) && v.length === 2 && v[0] >= 0 && v[1] >= v[0]);
      if (!ok) throw new Error(`createWeaponProfile: mortalZones.${z} must be true / false, seconds ≥ 0 or [min, max]`);
    }
  }
  if (spec.arterial && typeof spec.arterial === 'object') checkZones('arterial', spec.arterial);
  if (spec.knockoutDelay !== undefined && !(spec.knockoutDelay >= 0)) throw new Error('createWeaponProfile: knockoutDelay must be ≥ 0');
  if (spec.stagger !== undefined && !(spec.stagger >= 0 && spec.stagger <= 1)) throw new Error('createWeaponProfile: stagger must be in 0..1');
  const copy = (v: unknown): unknown => (Array.isArray(v) ? Object.freeze(v.map(copy)) : v && typeof v === 'object' ? Object.freeze(Object.fromEntries(Object.entries(v).map(([k, x]) => [k, copy(x)]))) : v);
  const out: Record<string, unknown> = { __weapon: true };
  for (const [k, v] of Object.entries(spec)) if (v !== undefined) out[k] = typeof v === 'function' ? v : copy(v);
  return Object.freeze(out) as unknown as WeaponProfile;
}

/** Severity a profile gives a hit (clamped 0..1), or undefined when the profile does not say (the kind's scale). */
export function weaponSeverity(w: WeaponSpec, ctx: WeaponContext): number | undefined {
  const sv = w.severity;
  const c = (x: number): number => (x < 0 ? 0 : x > 1 ? 1 : x);
  if (typeof sv === 'number') return c(sv);
  if (typeof sv === 'function') return c(sv(ctx));
  if (sv && sv[ctx.zone] !== undefined) return c(sv[ctx.zone]!);
  if (w.refImpulse !== undefined) return c(ctx.impulse / w.refImpulse);
  return undefined;
}

/** A profile's lethality for a zone at a severity: true / false (forced), or undefined (the zone table decides). */
export function weaponLethal(w: WeaponSpec, zone: Zone, severity: number): boolean | undefined {
  const l = w.lethalZones;
  if (!l) return undefined;
  if (isZoneList(l)) return l.includes(zone) ? true : undefined;
  const v = (l as Partial<Record<Zone, boolean | number>>)[zone];
  if (v === undefined) return undefined;
  return typeof v === 'boolean' ? v : severity >= v;
}

/** A profile's mortal delay for a zone: seconds, a [min, max] range, true (the host default range), or undefined. */
export function weaponMortal(w: WeaponSpec, zone: Zone): number | readonly [number, number] | true | undefined {
  const m = w.mortalZones;
  if (!m) return undefined;
  if (isZoneList(m)) return m.includes(zone) ? true : undefined;
  const v = (m as Partial<Record<Zone, boolean | number | readonly [number, number]>>)[zone];
  return v === false ? undefined : v;
}

/** A profile's artery rule for a zone (force / forbid), or undefined. */
export function weaponArterial(w: WeaponSpec, zone: Zone): boolean | undefined {
  const a = w.arterial;
  if (a === undefined || typeof a === 'boolean') return a;
  return a[zone];
}
