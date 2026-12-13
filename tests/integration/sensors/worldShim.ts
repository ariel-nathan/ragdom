/**
 * TEST-ONLY reference implementation of the world-side change the sensors need for moving
 * ground (requested from the world owner; src/world/createWorld.ts is not ours to edit).
 * It wraps the real sensor system and, before each update, fills
 *   - PartContacts.other[i]          the other body of contact i (same order as World.mapContacts)
 *   - PartContacts.otherVelocity[3i] velocity of that body at the contact point (world, m/s)
 *   - groundProbe out.body / out.velocity   body hit by the probe and its velocity at the hit point
 * exactly as createWorld would. Once the world fills these itself, this shim becomes a no-op
 * wrapper (it only adds what is missing).
 */
import { CONTACT_STRIDE, type QueryFilter, type QueryHit } from '../../../src/backend/types.js';
import { STATE_STRIDE } from '../../../src/core/types.js';
import { createBehaviourStack, createRng } from '../../../src/behaviours/index.js';
import { createSensorSystem } from '../../../src/sensors/index.js';
import type { CreateSensorSystem, GroundProbe, PartContacts, SensorInput } from '../../../src/sensors/types.js';
import { CONTACT_TOUCH_TOLERANCE, createWorldWith } from '../../../src/world/createWorld.js';
import type { Character, World } from '../../../src/world/types.js';

const CAP = 512; // CONTACTS_PER_CHARACTER in createWorld.ts
const one = new Int32Array(1);
const st = new Float32Array(STATE_STRIDE);

/** Velocity of `body` at world point p (zero for static bodies). */
export function pointVelocity(w: World, body: number, px: number, py: number, pz: number, out: Float32Array | number[], o: number): void {
  const view = w.bodyViews.find((b) => b.body === body);
  if (!view || view.role === 'static') {
    out[o] = 0;
    out[o + 1] = 0;
    out[o + 2] = 0;
    return;
  }
  one[0] = body;
  w.backend.readStates(one, st);
  const rx = px - st[0]!, ry = py - st[1]!, rz = pz - st[2]!;
  const wx = st[10]!, wy = st[11]!, wz = st[12]!;
  out[o] = st[7]! + (wy * rz - wz * ry);
  out[o + 1] = st[8]! + (wz * rx - wx * rz);
  out[o + 2] = st[9]! + (wx * ry - wy * rx);
}

function augment(w: World, ch: Character, input: SensorInput): void {
  const pc = input.contacts as PartContacts & { other?: Int32Array; otherVelocity?: Float32Array };
  const cAny = pc as unknown as { other?: Int32Array; otherVelocity?: Float32Array };
  if (!cAny.other) cAny.other = new Int32Array(CAP).fill(-1);
  if (!cAny.otherVelocity) cAny.otherVelocity = new Float32Array(CAP * 3);
  const other = cAny.other, ov = cAny.otherVelocity;
  const bc = w.backend.contacts;
  const mine = new Set<number>(Array.from(ch.bodies));
  let n = 0;
  const sep = bc.separation;
  for (let i = 0; i < bc.count && n < CAP; i++) {
    if (sep !== undefined && sep[i]! > CONTACT_TOUCH_TOLERANCE) continue; // speculative: not listed (as World.mapContacts)
    const a = bc.bodyA[i]!, b = bc.bodyB[i]!;
    const d = i * CONTACT_STRIDE;
    for (const [me, ot] of [[a, b], [b, a]] as const) {
      if (!mine.has(me) || n >= CAP) continue;
      other[n] = ot;
      pointVelocity(w, ot, bc.data[d]!, bc.data[d + 1]!, bc.data[d + 2]!, ov, 3 * n);
      n++;
    }
  }
  if (n !== pc.count) throw new Error(`worldShim: contact order mismatch (${n} vs ${pc.count})`);
}

function wrapProbe(w: World, ch: Character, range: number): GroundProbe {
  const hit: QueryHit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 1, 0] };
  const filter: QueryFilter = { excludeGroup: (ch as unknown as { group: number }).group, layers: ['world', 'prop'] };
  const origin: [number, number, number] = [0, 0, 0];
  const vel = new Float32Array(3);
  return (x, z, fromY, out) => {
    origin[0] = x;
    origin[1] = fromY;
    origin[2] = z;
    if (!w.backend.raycast(origin, [0, -1, 0], range, filter, hit)) return false;
    out.height = hit.point[1];
    out.normal[0] = hit.normal[0];
    out.normal[1] = hit.normal[1];
    out.normal[2] = hit.normal[2];
    out.body = hit.body;
    pointVelocity(w, hit.body, hit.point[0], hit.point[1], hit.point[2], vel, 0);
    if (out.velocity) {
      out.velocity[0] = vel[0]!;
      out.velocity[1] = vel[1]!;
      out.velocity[2] = vel[2]!;
    }
    return true;
  };
}

export async function createShimWorld(seed = 1, groundProbeRange = 20): Promise<World> {
  let world: World | null = null;
  const probes = new WeakMap<SensorInput, GroundProbe>();
  const factory: CreateSensorSystem = (rig) => {
    const inner = createSensorSystem(rig);
    return {
      frame: inner.frame,
      reset: inner.reset,
      update(input: SensorInput): void {
        const w = world;
        if (w) {
          const ch = w.characters.find((c) => (c as unknown as { input: SensorInput }).input === input);
          if (ch) {
            augment(w, ch, input);
            let p = probes.get(input);
            if (!p) {
              p = wrapProbe(w, ch, groundProbeRange);
              probes.set(input, p);
            }
            const original = input.groundProbe;
            input.groundProbe = p;
            try {
              inner.update(input);
            } finally {
              input.groundProbe = original;
            }
            return;
          }
        }
        inner.update(input);
      },
    };
  };
  world = await createWorldWith({ createSensorSystem: factory, createBehaviourStack, createRng, groundProbeRange })({ seed });
  return world;
}
