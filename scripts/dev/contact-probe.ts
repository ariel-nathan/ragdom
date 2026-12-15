/**
 * Standing contact precision (dev tool, measurement only): a mirrored character standing still on level ground, with no
 * behaviours and under bodyBalanceB. Per setting: left load share, lateral COM offset from the feet midpoint (lean), foot
 * sink (deepest sole corner below the ground) and median physics step time.
 *   npx tsx scripts/dev/contact-probe.ts [slop,...] [velIter] [posIter] [seconds]
 *   e.g. npx tsx scripts/dev/contact-probe.ts 0.02,0.001,0.0005 40 4 5
 */
import '../../tests/integration/balance2/tune.js';
import { createJoltBackend } from '../../src/backend/jolt/index.js';
import { createWorld } from '../../src/world/index.js';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index.js';
import type { Character } from '../../src/world/types.js';
import { HUMANOID } from '../../src/rig/humanoid.js';
import { mirrorPartName } from '../../src/rig/mirrorAudit.js';
import type { RigDefinition } from '../../src/rig/types.js';

/** SWAP=1: every right part created before its left twin (bodies and joints), to tell solve order from controller bias. */
const SWAPPED: RigDefinition = {
  ...HUMANOID,
  parts: (() => {
    const parts = [...HUMANOID.parts];
    for (let i = 0; i + 1 < parts.length; i++) {
      if (parts[i]!.name.endsWith('_l') && parts[i + 1]!.name === mirrorPartName(parts[i]!.name)) {
        [parts[i], parts[i + 1]] = [parts[i + 1]!, parts[i]!];
        i++;
      }
    }
    return parts;
  })(),
};

const slops = (process.argv[2] ?? '0.02,0.001,0.0005').split(',').map(Number);
const velIter = process.argv[3] ? Number(process.argv[3]) : undefined;
const posIter = process.argv[4] ? Number(process.argv[4]) : undefined;
const secs = Number(process.argv[5] ?? 5);
const bParams = JSON.parse(process.env.BPARAMS ?? '{}') as Record<string, unknown>;

function sink(c: Character): number {
  let worst = 0;
  for (const f of [c.sensors.footL, c.sensors.footR]) {
    const cc = f.cornerClearance;
    if (cc) for (let i = 0; i < 4; i++) worst = Math.min(worst, cc[i]!);
  }
  return -worst;
}

async function run(slop: number, balance: boolean): Promise<string> {
  const backend = await createJoltBackend({ substeps: 2, ...JSON.parse(process.env.RAGDOM_BACKEND ?? '{}'), penetrationSlop: slop, ...(velIter ? { velocityIterations: velIter } : {}), ...(posIter ? { positionIterations: posIter } : {}) });
  const w = await createWorld({ seed: 1, backend });
  try {
    w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0], friction: 0.9 });
    const c = w.spawnCharacter({ position: [0, 0, 0], ...(process.env.SWAP === '1' ? { definition: SWAPPED } : {}) });
    if (balance) c.behaviours.start(bodyBalanceB, bParams as never, { fadeIn: 0 });
    const n = Math.round(secs * 60);
    let shareSum = 0, leanSum = 0, sinkMax = 0, k0 = Math.round(n * 0.6), cnt = 0;
    const times: number[] = [];
    for (let k = 0; k < n; k++) {
      const t0 = performance.now();
      w.step();
      times.push(performance.now() - t0);
      if (k >= k0) {
        const s = c.sensors;
        const lL = s.footL.load, lR = s.footR.load;
        shareSum += lL / (lL + lR);
        leanSum += s.com[0]! - 0.5 * (s.footL.position[0]! + s.footR.position[0]!);
        sinkMax = Math.max(sinkMax, sink(c));
        cnt++;
      }
    }
    times.sort((a, b) => a - b);
    return `slop ${slop} ${balance ? 'B   ' : 'none'} share ${(shareSum / cnt).toFixed(4)} lean ${(1000 * leanSum / cnt).toFixed(3)} mm sink ${(1000 * sinkMax).toFixed(2)} mm step med ${times[times.length >> 1]!.toFixed(3)} ms`;
  } finally {
    w.dispose();
    backend.dispose();
  }
}

for (const s of slops) for (const b of process.env.ONLYB ? [true] : [false, true]) console.log(await run(s, b));
