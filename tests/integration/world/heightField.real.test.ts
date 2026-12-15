import { describe, expect, it } from 'vitest';
import type { QueryHit } from '../../../src/backend/types.js';
import { STATE_STRIDE } from '../../../src/core/types.js';
import { createWorld } from '../../../src/world/index.js';

describe('height field bounds', () => {
  // Small fields, an aligned field, and each padding length for a block of four.
  it.each([2, 3, 4, 8, 9, 10, 11, 17])('keeps a translated field with %i samples per side inside its declared square', async (samples) => {
    const world = await createWorld();
    try {
      // A plane with different slopes in X and Z exposes any change in sample spacing or row stride.
      const heights = Float32Array.from({ length: samples * samples }, (_, i) =>
        (2 * (i % samples) + Math.floor(i / samples)) / (samples - 1));
      world.addStatic({ shape: { kind: 'heightField', samples, size: 8, heights }, position: [10, 4, -6] });
      const hit: QueryHit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 1, 0] };
      const cast = (x: number, z: number) => world.raycast([10 + x, 12, -6 + z], [0, -1, 0], 16, hit);
      for (const x of [-3.99, 0, 3.99]) {
        for (const z of [-3.99, 0, 3.99]) {
          expect(cast(x, z)).toBe(true);
          const y = 4 + (2 * (x + 4) + (z + 4)) / 8;
          expect(Math.abs(hit.point[1] - y)).toBeLessThan(0.01);
        }
      }
      for (const edge of [-4.01, 4.01]) {
        expect(cast(edge, 0)).toBe(false);
        expect(cast(0, edge)).toBe(false);
      }
    } finally {
      world.dispose();
    }
  });

  it('lets a prop land on the lower tile beside a raised tile', async () => {
    const world = await createWorld();
    try {
      const shape = { kind: 'heightField', samples: 9, size: 8, heights: new Float32Array(81) } as const;
      world.addStatic({ shape, position: [0, 1, 0] });
      world.addStatic({ shape, position: [8, 0, 0] });
      const ball = world.addProp({ shape: { kind: 'sphere', radius: 0.2 }, mass: 1, position: [4.5, 2, 0] });
      for (let i = 0; i < 120; i++) world.step();
      const state = new Float32Array(STATE_STRIDE);
      world.backend.readStates(Int32Array.of(ball), state);
      expect(state[1]).toBeCloseTo(0.2, 1);
    } finally {
      world.dispose();
    }
  });
});
