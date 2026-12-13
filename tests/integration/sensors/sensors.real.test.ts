/**
 * Sensors validated against the real simulation (Jolt backend, humanoid rig, muscles,
 * behaviour stack). Scenarios live in ./scenarios.ts; this file asserts on them and logs
 * the measured numbers. No balancer anywhere: the rest pose at tone 1 (or a held pose).
 */
import { describe, expect, it } from 'vitest';
import * as S from './scenarios.js';
import type { Posture } from '../../../src/sensors/types.js';

const DT = S.DT;
const f3 = (x: number): string => (Number.isFinite(x) ? x.toFixed(3) : String(x));
const log = (label: string, o: Record<string, unknown>): void => {
  console.log(`[sensors-real] ${label}: ` + Object.entries(o).map(([k, v]) => `${k}=${typeof v === 'number' ? f3(v) : String(v)}`).join(' '));
};

describe('(a) standing at rest, 2 s', () => {
  for (const heading of [0, 0.7, -1.9, Math.PI]) {
    it(`heading ${heading.toFixed(2)} rad`, async () => {
      const r = await S.standing(heading);
      const after = r.samples.slice(Math.round(r.settle / DT));
      log(`standing h=${heading.toFixed(2)}`, {
        marginMean: r.marginMean, marginStd: r.marginStd, marginHfMm: r.marginHf * 1000, cpStdMm: r.cpStdMm, cpNoiseMm: r.cpNoiseMm,
        comAccRms: r.comAccRms, comHeight: r.comHeightMean, expected: r.expectedComHeight, area: r.supportAreaMean,
        headingDriftDeg: r.headingDriftDeg, restTimeEnd: r.restTimeEnd, sensorsMs: r.sensorsMsPerChar,
      });
      // Every step, including the first (spawned 2 mm above the ground: proximity support).
      for (const s of r.samples) {
        expect(s.posture).toBe('upright');
        expect(s.footL && s.footR).toBe(true);
        expect(s.airborne).toBe(false);
        expect(s.supportCount).toBeGreaterThanOrEqual(4);
      }
      for (const s of after) expect(s.margin).toBeGreaterThan(0);
      // Two 0.10 × 0.25 m soles ~0.18 m apart: hull area ≈ 0.07 m².
      expect(r.supportAreaMean).toBeGreaterThan(0.04);
      expect(r.supportAreaMean).toBeLessThan(0.12);
      // Margin: slow sway of the unbalanced rest pose (std ≈ 13 mm), but no step-to-step noise.
      expect(r.marginStd).toBeLessThan(0.03);
      expect(r.marginHf).toBeLessThan(0.001);
      expect(r.cpNoiseMm).toBeLessThan(1);
      expect(Math.abs(r.comHeightMean - r.expectedComHeight)).toBeLessThan(0.01);
      expect(r.headingDriftDeg).toBeLessThan(1);
      expect(r.comAccRms).toBeLessThan(0.3);
      // restTime grows (one dt per step once at rest).
      expect(r.restTimeEnd).toBeGreaterThan(2);
      for (let i = 1; i < after.length; i++) expect(after[i]!.restTime).toBeGreaterThan(after[i - 1]!.restTime);
    });
  }
});

describe('(b) pinned 1.3 m up', () => {
  it('airborne, no support, no impact predicted while held', async () => {
    const r = await S.pinnedHigh();
    log('pinned', { comAccMax: r.comAccMax, tti0: r.samples[0]!.tti[1], ttiEnd: r.samples.at(-1)!.tti[1], posture: r.samples.at(-1)!.posture });
    for (const s of r.samples) {
      expect(s.airborne).toBe(true);
      expect(s.margin).toBe(-Infinity);
      expect(s.comMargin).toBe(-Infinity);
      expect(s.supportCount).toBe(0);
    }
    // The first update has no acceleration yet (assumed ballistic); from then on the measured
    // acceleration (≈ 0, not −g) says the body is held: Infinity.
    for (const s of r.samples.slice(1)) expect(s.tti).toEqual([Infinity, Infinity, Infinity]);
    expect(r.comAccMax).toBeLessThan(1);
  });
});

describe('(c) drops from 0.5 m (limp)', () => {
  it('feet first: airborne, then contact on time, impact speed ≈ sqrt(2gh)', async () => {
    const r = await S.dropFeet(0.5);
    log('drop feet', { firstContactT: r.firstContactT, analyticT: r.analyticT, impactSpeed: r.impactSpeed, analyticSpeed: r.analyticSpeed });
    expect(r.airborneAll).toBe(true);
    expect(r.samples[0]!.airborne).toBe(true);
    // Support is reported within 2 steps of the analytic touchdown (proximity support can lead by a step).
    expect(Math.abs(r.firstContactT - r.analyticT)).toBeLessThanOrEqual(2 * DT + 1e-9);
    expect(r.samples.at(-1)!.airborne).toBe(false);
    expect(Math.abs(r.impactSpeed - r.analyticSpeed) / r.analyticSpeed).toBeLessThan(0.1);
  });
  for (const faceDown of [true, false]) {
    it(`flat (${faceDown ? 'face down' : 'face up'}): head/chest/pelvis time-to-impact error ≤ 1 step`, async () => {
      const r = await S.dropFlat(0.5, faceDown);
      log(`drop flat ${faceDown ? 'down' : 'up'}`, { pred: r.ttiPred.map(f3).join('/'), actual: r.ttiActual.map(f3).join('/'), impactSpeed: r.impactSpeed, allParts: r.impactSpeedAllParts, analyticSpeed: r.analyticSpeed });
      expect(r.airborneAll).toBe(true);
      for (let k = 0; k < 3; k++) {
        expect(Number.isFinite(r.ttiActual[k]!)).toBe(true);
        // Actual = midpoint of the step in which the part touched (±dt/2 quantisation).
        expect(Math.abs(r.ttiPred[k]! - r.ttiActual[k]!)).toBeLessThanOrEqual(DT);
      }
      expect(Math.abs(r.impactSpeed - r.analyticSpeed) / r.analyticSpeed).toBeLessThan(0.15);
    });
  }
});

// ---- (d) + (e) falls ------------------------------------------------------------------------------
const lyingSet = new Set<Posture>(['prone', 'supine', 'side_l', 'side_r']);
function checkFinal(r: S.FallResult): void {
  expect(r.fell).toBe(true);
  expect(r.flickerLastSecond).toBe(0);
  if (r.truth !== 'ambiguous' && r.truth !== 'notLying') expect(r.finalPosture).toBe(r.truth);
  else if (r.truth === 'ambiguous') expect(lyingSet.has(r.finalPosture)).toBe(true);
}

describe('(d) pushes at the chest, no balancer', () => {
  for (const heading of [0.4, -2.0]) {
    for (const dir of ['front', 'back', 'left', 'right'] as const) {
      for (const impulse of [30, 45, 60]) {
        it(`h=${heading} push ${dir} ${impulse} N·s`, async () => {
          const r = await S.pushFall(heading, dir, impulse);
          log(r.label, { cpOutStep: r.cpOutIdx, fdVsPush: r.fallDirErrDeg, actualVsPush: r.actualVsPushDeg, fdVsActual: r.fallDirVsActualDeg, leadTime: r.leadTime, final: r.finalPosture, truth: r.truth, seq: r.lyingSequence });
          expect(r.cpOutIdx).toBeGreaterThanOrEqual(0);
          // fallDirection always agrees with the way the COM actually went.
          expect(r.fallDirVsActualDeg).toBeLessThan(25);
          if (r.actualVsPushDeg < 45) {
            // Fell the way it was pushed: the capture point left on that side, before the fall.
            expect(r.cpOutIdx).toBeLessThanOrEqual(2);
            expect(r.cpOutAlongPush).toBe(true);
            expect(r.fallDirErrDeg).toBeLessThan(25);
          }
          // The margin goes negative well before the COM has dropped by 10 %.
          expect(r.leadTime).toBeGreaterThan(0.2);
          checkFinal(r);
        });
      }
    }
  }
});

describe('(e) limp collapses: final lying posture vs ground truth, no flicker', () => {
  const angles = [0, 30, 60, 90, 120, 150, 180, 210, 240, 270, 300, 330];
  for (const a of angles) {
    it(`nudge ${a}°`, async () => {
      const r = await S.limpCollapse(1 + (a % 7), (a * Math.PI) / 180, 8, 0.3);
      log(r.label, { final: r.finalPosture, truth: r.truth, up: r.truthUp, seq: r.lyingSequence });
      checkFinal(r);
      // Usually ends lying or seated; with the current rig/muscles one run ends on all fours
      // (truth notLying): then the classifier must not report a lying posture either.
      if (r.truth === 'notLying') expect(lyingSet.has(r.finalPosture)).toBe(false);
    });
  }
});

describe('(f) crouch', () => {
  it('library crouch held while standing -> crouched', async () => {
    const r = await S.crouchStanding();
    log('crouch standing', { pelvis: r.pelvisHeight, final: r.finalPosture });
    expect(r.finalPosture).toBe('crouched');
    expect(r.samples.at(-1)!.footL && r.samples.at(-1)!.footR).toBe(true);
  });
  it('deep squat, pelvis pinned at 0.62 m -> crouched', async () => {
    const r = await S.crouchPinned();
    log('crouch pinned', { final: r.finalPosture });
    expect(r.finalPosture).toBe('crouched');
  });
});

describe('(g) one foot lifted', () => {
  it('pelvis pinned, left hip/knee flexed: single-foot polygon under the right sole', async () => {
    const r = await S.oneFootLifted();
    log('one foot', { supportCount: r.supportCountEnd, footL: r.footLEnd, footR: r.footREnd, posture: r.samples.at(-1)!.posture });
    expect(r.footLEnd).toBe(false);
    expect(r.footREnd).toBe(true);
    expect(r.supportCountEnd).toBe(4);
    expect(r.polygonInsideRightSole).toBe(true);
    expect(r.samples.at(-1)!.posture).toBe('upright');
  });
});

describe('(h) two characters', () => {
  it('standing 0.6 m apart: sensors identical to standing alone', async () => {
    const r = await S.twoCharacters();
    log('pair', { dComHeight: r.maxComHeightDiff, dMargin: r.maxMarginDiff, dHeadingDeg: r.maxHeadingDiffDeg, contacts: r.contactsBetween });
    expect(r.contactsBetween).toBe(0);
    expect(r.maxComHeightDiff).toBeLessThan(1e-4);
    expect(r.maxMarginDiff).toBeLessThan(1e-3);
    expect(r.maxHeadingDiffDeg).toBeLessThan(0.1);
    expect(r.postureA).toBe('upright');
    expect(r.postureB).toBe('upright');
  });
  it('pinned above another character lying on the ground: probes ignore it', async () => {
    const r = await S.pinnedAboveLyingCharacter();
    log('pinned above lying', { comHeightA: r.comHeightA, comYA: r.comYA, footGround: r.footGroundA.map(f3).join('/'), contacts: r.contactsBetween, postureB: r.postureB });
    expect(r.contactsBetween).toBe(0);
    expect(Math.abs(r.footGroundA[0])).toBeLessThan(1e-3);
    expect(Math.abs(r.footGroundA[1])).toBeLessThan(1e-3);
    expect(Math.abs(r.comHeightA - r.comYA)).toBeLessThan(1e-3);
    expect(r.supportA).toBe(0);
  });
});
