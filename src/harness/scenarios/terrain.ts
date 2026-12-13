/**
 * Terrain builders for scenarios and the sandbox. Each builder adds static bodies to a world
 * and returns a `Terrain` describing the surface, so callers can place characters on it:
 *
 *   const t = slopeGround(world, 10);              // rises toward +Z
 *   spawnStanding(world, { position: t.spawnAt(0, 0) });
 *
 * Coordinates: the world is Y up; a character spawned with heading 0 faces +Z.
 */
import type { Quat, Vec3 } from '../../core/types.js';
import type { World } from '../../world/types.js';
import { flatGround } from './kit.js';

export interface Terrain {
  readonly name: string;
  /** Surface height at world (x, z). */
  heightAt(x: number, z: number): number;
  /** Where to spawn a character so its feet start just above the surface at (x, z) (the highest point under a 0.5 x 0.4 m patch). */
  spawnAt(x: number, z: number): Vec3;
}

const FOOT_PATCH = { x: 0.25, z: 0.2 };

function terrain(name: string, heightAt: (x: number, z: number) => number): Terrain {
  return {
    name,
    heightAt,
    spawnAt(x, z) {
      let h = -Infinity;
      for (const dx of [-FOOT_PATCH.x, 0, FOOT_PATCH.x]) for (const dz of [-FOOT_PATCH.z, 0, FOOT_PATCH.z]) h = Math.max(h, heightAt(x + dx, z + dz));
      return [x, h + 0.002, z];
    },
  };
}

/** Flat ground at height 0. */
export function flatTerrain(world: World): Terrain {
  flatGround(world);
  return terrain('flat', () => 0);
}

/** A plane through the origin that rises toward +Z by `degrees` (negative slopes down toward +Z). */
export function slopeGround(world: World, degrees: number, options: { readonly halfSize?: number; readonly friction?: number } = {}): Terrain {
  const half = options.halfSize ?? 50;
  const t = 0.5;
  const phi = (-degrees * Math.PI) / 180; // rotation about +X that lifts +Z
  const s = Math.sin(phi / 2);
  const rotation: Quat = [s, 0, 0, Math.cos(phi / 2)];
  // Box centre is `t` below the surface along the plane's normal.
  world.addStatic({
    name: 'ground',
    shape: { kind: 'box', halfExtents: [half, t, half] },
    position: [0, -t * Math.cos(phi), -t * Math.sin(phi)],
    rotation,
    friction: options.friction ?? 0.9,
  });
  const tan = Math.tan((degrees * Math.PI) / 180);
  return terrain(`slope${degrees}`, (_x, z) => z * tan);
}

/** Flat ground plus a box obstacle of the given top height, occupying x in [x0, x1], z in [z0, z1]. */
export function boxGround(world: World, box: { readonly height: number; readonly x: readonly [number, number]; readonly z: readonly [number, number] }): Terrain {
  flatGround(world);
  const { height, x, z } = box;
  world.addStatic({
    name: 'box',
    shape: { kind: 'box', halfExtents: [(x[1] - x[0]) / 2, height / 2, (z[1] - z[0]) / 2] },
    position: [(x[0] + x[1]) / 2, height / 2, (z[0] + z[1]) / 2],
    friction: 0.9,
  });
  return terrain('box', (px, pz) => (px >= x[0] && px <= x[1] && pz >= z[0] && pz <= z[1] ? height : 0));
}

/** Ground at height 0 for z < `edgeZ` and at `-drop` beyond it (a ledge facing +Z). */
export function ledgeGround(world: World, edgeZ: number, drop: number): Terrain {
  const half = 50;
  const t = 0.5;
  world.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [half, t, (edgeZ + half) / 2] }, position: [0, -t, (edgeZ - half) / 2], friction: 0.9 });
  world.addStatic({ name: 'lower', shape: { kind: 'box', halfExtents: [half, t, (half - edgeZ) / 2] }, position: [0, -drop - t, (edgeZ + half) / 2], friction: 0.9 });
  return terrain('ledge', (_x, z) => (z < edgeZ ? 0 : -drop));
}

/** Staircase going up toward +Z: `count` treads of `rise` x `run`, the first riser at z0, on flat ground. */
export function stairsGround(world: World, options: { readonly count?: number; readonly rise?: number; readonly run?: number; readonly z0?: number; readonly width?: number } = {}): Terrain {
  const count = options.count ?? 5;
  const rise = options.rise ?? 0.15;
  const run = options.run ?? 0.3;
  const z0 = options.z0 ?? 0.6;
  const width = options.width ?? 3;
  flatGround(world);
  for (let i = 0; i < count; i++) {
    const h = rise * (i + 1);
    world.addStatic({ name: `step${i}`, shape: { kind: 'box', halfExtents: [width / 2, h / 2, run / 2] }, position: [0, h / 2, z0 + run * (i + 0.5)], friction: 0.9 });
  }
  return terrain('steps', (_x, z) => {
    if (z < z0) return 0;
    const i = Math.floor((z - z0) / run);
    return i >= count ? rise * count : rise * (i + 1);
  });
}

/** Deterministic smooth bumps: a sum of sines with the given amplitude (m) and wavelength (m). Same terrain on every call. */
export function bumpHeight(x: number, z: number, amplitude: number, wavelength: number): number {
  const k = (2 * Math.PI) / wavelength;
  const v = 0.5 * Math.sin(k * x + 0.7) * Math.cos(k * 0.8 * z + 1.3) + 0.3 * Math.sin(k * 1.7 * z - 0.4 + 0.5 * x * k) + 0.2 * Math.cos(k * 2.3 * (x + z) + 2.1);
  return amplitude * v; // |v| <= 1
}

/** Bumpy height field centred on the origin (`size` x `size` m): heights within +-amplitude. */
export function roughGround(world: World, options: { readonly amplitude?: number; readonly wavelength?: number; readonly size?: number; readonly cell?: number } = {}): Terrain {
  const amplitude = options.amplitude ?? 0.03;
  const wavelength = options.wavelength ?? 0.7;
  const size = options.size ?? 24;
  const cell = options.cell ?? 0.08;
  const samples = Math.round(size / cell) + 1;
  const real = (samples - 1) * cell;
  const heights = new Float32Array(samples * samples);
  for (let zi = 0; zi < samples; zi++) {
    for (let xi = 0; xi < samples; xi++) heights[zi * samples + xi] = bumpHeight(xi * cell - real / 2, zi * cell - real / 2, amplitude, wavelength);
  }
  world.addStatic({ name: 'ground', shape: { kind: 'heightField', samples, size: real, heights }, position: [0, 0, 0], friction: 0.9 });
  return terrain('rough', (x, z) => bumpHeight(x, z, amplitude, wavelength));
}

/** Terrain presets shared by the sandbox (`?terrain=`) and the scenarios. */
export const TERRAIN_PRESETS = ['flat', 'slope10', 'slope20', 'box', 'ledge', 'steps', 'rough'] as const;
export type TerrainPreset = (typeof TERRAIN_PRESETS)[number];

/** Build a preset in `world`. The box sits under where the left foot stands; the ledge is 0.4 m ahead of the origin. */
export function buildTerrain(world: World, preset: TerrainPreset): Terrain {
  switch (preset) {
    case 'flat':
      return flatTerrain(world);
    case 'slope10':
      return slopeGround(world, 10);
    case 'slope20':
      return slopeGround(world, 20);
    case 'box':
      return boxGround(world, { height: 0.1, x: [0.02, 0.6], z: [-0.6, 0.6] });
    case 'ledge':
      return ledgeGround(world, 0.4, 0.15);
    case 'steps':
      return stairsGround(world);
    case 'rough':
      return roughGround(world);
  }
}
