/**
 * Terrain validation of the sensors on real Jolt physics (see terrainScenarios.ts). Worlds use
 * the test shim that supplies the optional ground body / velocity inputs (worldShim.ts), except
 * where marked "world as is".
 */
import { describe, expect, it } from 'vitest';
import * as S from './terrainScenarios.js';
import * as T from './terrain.js';
import type { TerrainSummary } from './terrainScenarios.js';

const TIMEOUT = 120_000;
const LYING = S.LYING_POSTURES;

function standingChecks(s: TerrainSummary, o: { pendMm?: number; ghMm?: number; normalDeg?: number } = {}): void {
  expect(s.frames, 'evaluated frames').toBeGreaterThan(5);
  expect(s.footGhErrMm, 'foot groundHeight error (mm)').toBeLessThan(o.ghMm ?? 2);
  if (o.normalDeg !== undefined) expect(s.footNormalErrDeg, 'foot normal error (deg)').toBeLessThan(o.normalDeg);
  expect(s.comHeightErrMm, 'comHeight error (mm)').toBeLessThan(o.ghMm ?? 2);
  expect(s.pendulumErrMm, 'pendulumHeight error (mm)').toBeLessThan(o.pendMm ?? 5);
  expect(s.airborneFrames, 'airborne while standing').toBe(0);
}

function fallChecks(s: TerrainSummary, o: { ttiMeanMs?: number; fallDirDeg?: number } = {}): void {
  expect(s.fell, 'fell').toBe(true);
  expect(LYING.has(s.finalPosture), `final posture ${s.finalPosture} lying`).toBe(true);
  expect(s.finalPosture, 'posture vs independent truth').toBe(s.finalTruth);
  if (o.fallDirDeg !== undefined) expect(s.fallDirVsPushDeg, 'fallDirection vs push (deg)').toBeLessThan(o.fallDirDeg);
  const lim = (o.ttiMeanMs ?? 100) / 1000;
  for (const [j, t] of s.tti.entries()) {
    expect(t.n, `tti part ${j} predictions`).toBeGreaterThan(3);
    expect(t.meanAbs, `tti part ${j} mean abs error (s)`).toBeLessThan(j === 2 ? lim * 1.5 : lim);
  }
}

describe('slopes 10° / 20°', () => {
  for (const deg of [10, 20]) {
    for (const facing of ['up', 'down'] as const) {
      it(`${deg}° facing ${facing}: per-foot ground, normals, comHeight, pendulum height, uprightness vs gravity, heading`, async () => {
        const s = await S.slopeStanding(deg, facing);
        standingChecks(s, { pendMm: 15, normalDeg: 3 });
        expect(s.uprightMin, 'uprightness relative to gravity (a ground-normal reference would read cos(slope))').toBeGreaterThan(0.98);
        expect(s.headingErrDeg).toBeLessThan(2);
        expect(s.uprightShare).toBeGreaterThan(0.9);
        // Facing up, the passive stance (no balance controller) can slowly tip backward down the
        // slope on 20° within the window; the margin then correctly goes negative. Facing down is robust.
        if (facing === 'down') expect(s.marginMin).toBeGreaterThan(0);
        else expect(Number.isFinite(s.marginMin)).toBe(true);
        expect(s.footTiltDeg, 'ankles held at the slope angle: soles flat on the slope').toBeLessThan(3);
      }, TIMEOUT);
    }
    it(`${deg}° facing across: stance readings, then the passive topple: TTI and lying posture on the slope`, async () => {
      const s = await S.slopeStanding(deg, 'across');
      standingChecks(s, { pendMm: 15, normalDeg: 3 });
      expect(s.headingErrDeg).toBeLessThan(2);
      fallChecks(s);
    }, TIMEOUT);
    it(`${deg}° pushed down the slope: fall direction, TTI, lying posture`, async () => {
      const s = await S.slopePushed(deg);
      fallChecks(s, { fallDirDeg: 10 });
    }, TIMEOUT);
  }
});

describe('stairs (15 cm risers)', () => {
  it('both feet on step 2: ground height, comHeight, pendulum height above the step', async () => {
    const s = await S.stairsStanding();
    standingChecks(s);
    expect(Math.abs(s.pendulumMinusComHMm)).toBeLessThan(5); // COM above the same step here
    expect(s.uprightShare).toBeGreaterThan(0.9);
  }, TIMEOUT);
  it('falling down the stairs: TTI per trunk part, fall direction, lying posture across the steps', async () => {
    const s = await S.stairsFall();
    fallChecks(s, { fallDirDeg: 10 });
  }, TIMEOUT);
});

describe('uneven support', () => {
  it('one foot on a 10 cm box: support polygon from the supporting sole only; hanging foot clearance', async () => {
    const s = await S.boxUnderFoot();
    standingChecks(s);
    expect(s.extra.rightFreeFrames!).toBeGreaterThan(5);
    expect(s.extra.rightClearanceErrMm!).toBeLessThan(1);
    expect(s.extra.polyXMin!).toBeGreaterThan(0.03); // left sole spans x ≈ [0.045, 0.135]
    expect(s.extra.polyXMax!).toBeLessThan(0.15);
  }, TIMEOUT);
  it('feet half over a 1 m ledge: the polygon does not extend over air; pendulum height above the ledge', async () => {
    for (const edge of [0.07, 0.03]) {
      const s = await S.ledgeHalfOver(edge);
      standingChecks(s);
      expect(s.polygonOverAir, `edge ${edge}: polygon beyond the edge (m)`).toBeLessThan(0.005);
    }
  }, TIMEOUT);
  it('pushed off a 1 m ledge: TTI per trunk part, lying posture', async () => {
    const s = await S.ledgeFall();
    fallChecks(s, { fallDirDeg: 10 });
  }, TIMEOUT);
  it('height field with bumps: ground height / comHeight within the triangulation error', async () => {
    const s = await S.bumpsStanding();
    standingChecks(s, { ghMm: 6, pendMm: 15 });
  }, TIMEOUT);
});

describe('moving ground (with the world inputs supplied by the test shim)', () => {
  it('dynamic 40 kg crate: groundBody = crate, ground velocity ~0, stable', async () => {
    const s = await S.crate();
    standingChecks(s);
    expect(s.groundBodyOk).toBe(1);
    expect(s.groundVelErr).toBeLessThan(0.02);
    expect(s.marginMin).toBeGreaterThan(0);
  }, TIMEOUT);
  it('kinematic platform at 1 m/s: reads as stable (capture point relative to the platform)', async () => {
    const s = await S.platform('constant');
    standingChecks(s);
    expect(s.groundBodyOk).toBe(1);
    expect(s.groundVelErr).toBeLessThan(0.02);
    expect(s.marginMin).toBeGreaterThan(0.01);
    expect(s.marginAbsVelMean, 'the same frame with the absolute COM velocity would read falling').toBeLessThan(0);
  }, TIMEOUT);
  it('accelerating platform: stable before, the acceleration reads as a disturbance (margin < 0 within 0.25 s)', async () => {
    const s = await S.platform('accelerating');
    standingChecks(s);
    expect(s.marginMin).toBeGreaterThan(0);
    expect(s.stepsToNegative).toBeGreaterThanOrEqual(0);
    expect(s.stepsToNegative).toBeLessThan(15);
  }, TIMEOUT);
});

describe('real world without the shim: it supplies ground body and velocity itself', () => {
  it('platform at 1 m/s: groundBody is the platform and the ground velocity is measured', async () => {
    T.setShim(false);
    try {
      const s = await S.platform('constant');
      expect(s.groundBodyOk).toBe(1);
      expect(s.extra.groundBodyL).toBeGreaterThanOrEqual(0);
      expect(s.groundVelErr).toBeLessThan(0.05);
    } finally {
      T.setShim(true);
    }
  }, TIMEOUT);
});
