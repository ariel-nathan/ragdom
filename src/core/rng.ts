/**
 * Seeded pseudo-random numbers (implements the `Rng` contract in core/types.ts).
 *
 * Generator: sfc32 (Small Fast Chaotic, 128-bit state, period >= 2^32, passes
 * PractRand/BigCrush), seeded through a splitmix32-style mixer. Pure 32-bit
 * integer maths, so results are bit-identical on every JS engine.
 *
 *  - `next()` never allocates.
 *  - `gauss()` uses Box–Muller and DISCARDS the second variate, so there is no
 *    cached "spare" value: the state of an Rng is exactly its four words, and
 *    forking or interleaving calls can never leak a stale cached sample.
 *  - `fork(salt)` derives a child stream from the parent's CURRENT state and the
 *    salt WITHOUT advancing the parent. Two forks with the same salt from the
 *    same parent state are identical; use distinct salts for distinct streams.
 */
import type { Rng } from './types.js';

/** 32-bit finaliser (murmur3 fmix32). */
function fmix32(h: number): number {
  h = Math.imul(h ^ (h >>> 16), 0x85ebca6b);
  h = Math.imul(h ^ (h >>> 13), 0xc2b2ae35);
  return (h ^ (h >>> 16)) >>> 0;
}

/** Hash an arbitrary JS number (integer or not, any magnitude) to 32 bits. */
function hashNumber(x: number): number {
  if (!Number.isFinite(x)) throw new RangeError(`rng: seed/salt must be finite, got ${x}`);
  const lo = x >>> 0;
  const hi = Math.floor(x / 4294967296) >>> 0;
  const frac = Math.floor((x - Math.floor(x)) * 4294967296) >>> 0;
  return fmix32(fmix32(lo ^ 0x9e3779b9) ^ Math.imul(hi ^ 0x7f4a7c15, 0x2545f491) ^ fmix32(frac + 0x6a09e667));
}

class Sfc32 implements Rng {
  private a: number;
  private b: number;
  private c: number;
  private d: number;

  constructor(seedHash: number) {
    // splitmix32 sequence from the hash gives four well-mixed words.
    let s = seedHash >>> 0;
    const step = (): number => {
      s = (s + 0x9e3779b9) | 0;
      return fmix32(s);
    };
    this.a = step();
    this.b = step();
    this.c = step();
    this.d = step() | 1;
    for (let i = 0; i < 12; i++) this.u32();
  }

  /** Raw 32-bit output. */
  u32(): number {
    const a = this.a, b = this.b, c = this.c, d = this.d;
    const t = (((a + b) | 0) + d) | 0;
    this.d = (d + 1) | 0;
    this.a = b ^ (b >>> 9);
    this.b = (c + (c << 3)) | 0;
    this.c = (((c << 21) | (c >>> 11)) + t) | 0;
    return t >>> 0;
  }

  next(): number {
    return this.u32() / 4294967296;
  }

  range(min: number, max: number): number {
    return min + (max - min) * this.next();
  }

  gauss(): number {
    const u1 = 1 - this.next(); // (0, 1]: log is finite
    const u2 = this.next();
    return Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
  }

  fork(salt: number): Rng {
    const h = fmix32(
      fmix32(this.a ^ hashNumber(salt)) ^ fmix32((this.b + 0x3c6ef372) | 0) ^ fmix32((this.c ^ 0xa54ff53a) >>> 0) ^ fmix32((this.d + 0x510e527f) | 0),
    );
    return new Sfc32(h ^ Math.imul(hashNumber(salt), 0x27d4eb2d));
  }
}

/** Create a deterministic random stream. Any finite number is a valid seed. */
export function createRng(seed: number): Rng {
  return new Sfc32(hashNumber(seed));
}

/** Stable 32-bit hash of a string (FNV-1a + finaliser), for deriving salts from ids. */
export function hashString(s: string): number {
  let h = 0x811c9dc5;
  for (let i = 0; i < s.length; i++) {
    h ^= s.charCodeAt(i);
    h = Math.imul(h, 0x01000193);
  }
  return fmix32(h);
}
