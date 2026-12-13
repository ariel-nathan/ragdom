import { expect } from 'vitest';
import type { FootSensor, SensorFrame } from '../../src/sensors/types.js';

const NAN_ALLOWED = new Set(['groundHeight', 'cornerClearance', 'cop', 'copMargin', 'copRaw', 'copRawMargin']);

/** Every numeric field of the frame is a number and not NaN (except where the contract allows NaN). */
export function expectNoNaN(f: SensorFrame): void {
  const check = (obj: object, prefix: string): void => {
    for (const [k, v] of Object.entries(obj)) {
      const name = prefix + k;
      if (typeof v === 'number') {
        if (!NAN_ALLOWED.has(k)) expect(Number.isNaN(v), `${name} is NaN`).toBe(false);
      } else if (ArrayBuffer.isView(v) && !(v instanceof DataView)) {
        if (NAN_ALLOWED.has(k)) continue; // e.g. cornerClearance without ground
        const arr = v as unknown as ArrayLike<number>;
        for (let i = 0; i < arr.length; i++) expect(Number.isNaN(arr[i]), `${name}[${i}] is NaN`).toBe(false);
      } else if (v && typeof v === 'object') {
        check(v, `${name}.`);
      }
    }
  };
  check(f, '');
  // Unit vectors that must stay unit.
  for (const k of ['pelvisForward', 'pelvisUp', 'pelvisLeft', 'chestForward', 'chestUp', 'chestLeft', 'facing', 'tiltDirection', 'fallDirection', 'groundNormal'] as const) {
    const v = f[k];
    expect(Math.hypot(v[0]!, v[1]!, v[2]!), k).toBeCloseTo(1, 5);
  }
  for (const foot of [f.footL, f.footR] as FootSensor[]) {
    const n = foot.groundNormal;
    expect(Math.hypot(n[0]!, n[1]!, n[2]!)).toBeCloseTo(1, 5);
  }
}

export const close = (a: number, b: number, tol: number, msg?: string): void => {
  expect(Math.abs(a - b), `${msg ?? ''} |${a} - ${b}| <= ${tol}`).toBeLessThanOrEqual(tol);
};

/** Angle difference wrapped to [0, PI]. */
export const angleDiff = (a: number, b: number): number => {
  let d = (a - b) % (2 * Math.PI);
  if (d > Math.PI) d -= 2 * Math.PI;
  if (d < -Math.PI) d += 2 * Math.PI;
  return Math.abs(d);
};
