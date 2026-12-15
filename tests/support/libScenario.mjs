// One small scripted scene, run against either the source modules or a built bundle (both export the same names).
// Plain JavaScript so a node child process can run it against dist/ragdom.js without a TypeScript toolchain.

/** FNV-1a over the bytes of a Float32Array. */
export function hashFloats(a) {
  const u = new Uint8Array(a.buffer, a.byteOffset, a.byteLength);
  let h = 0x811c9dc5;
  for (let i = 0; i < u.length; i++) { h ^= u[i]; h = Math.imul(h, 0x01000193) >>> 0; }
  return h.toString(16).padStart(8, '0');
}

/**
 * Create a world, a ground, one standing character (balance behaviour), push it at step 60, step 120 times.
 * Returns the hash of every body pose after the last step, and a few numbers.
 */
export async function runScene(api, seed = 7) {
  const world = await api.createWorld({ seed });
  try {
    world.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [20, 0.5, 20] }, position: [0, -0.5, 0] });
    const c = world.spawnCharacter({ position: [0, 0, 0], heading: 0.5 });
    c.behaviours.start(api.bodyBalanceB);
    for (let i = 0; i < 120; i++) {
      if (i === 60) c.applyImpulse('spine_upper', [60, 0, 20]);
      world.step();
    }
    const poses = world.readPoses();
    const pelvis = c.rig.partIndex('pelvis');
    return {
      hash: hashFloats(poses),
      steps: world.stepCount,
      parts: c.rig.partCount,
      bodies: poses.length / api.POSE_STRIDE,
      pelvisY: poses[pelvis * api.POSE_STRIDE + 1],
    };
  } finally {
    world.dispose();
  }
}
