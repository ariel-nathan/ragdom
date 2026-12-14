/** Get-up pose classification from measured features (pure function). */
import { describe, expect, it } from 'vitest';
import { classifyFeatures, makeFeatures, type PoseFeatures } from '../../src/behaviours/library/getup/index.js';

const feat = (o: Partial<PoseFeatures>): PoseFeatures => Object.assign(makeFeatures(), o);

describe('get-up classification', () => {
  it('lying: the chest axis pointing most toward the ground picks prone / supine / side', () => {
    const lying = { spineUp: 0.05, chestY: 0.15, pelvisY: 0.1 };
    expect(classifyFeatures(feat({ ...lying, chestFwdY: -0.9, chestLeftY: 0.1 }))).toBe('prone');
    expect(classifyFeatures(feat({ ...lying, chestFwdY: 0.95, chestLeftY: -0.1 }))).toBe('supine');
    expect(classifyFeatures(feat({ ...lying, chestFwdY: 0.2, chestLeftY: -0.9 }))).toBe('side_l');
    expect(classifyFeatures(feat({ ...lying, chestFwdY: -0.2, chestLeftY: 0.85 }))).toBe('side_r');
  });

  it('hands and knees, kneeling, seated, standing', () => {
    expect(classifyFeatures(feat({ spineUp: 0.1, chestFwdY: -0.95, chestY: 0.5, pelvisY: 0.5, hands: 200, knees: 300 }))).toBe('allFours');
    expect(classifyFeatures(feat({ spineUp: 0.95, chestFwdY: 0, chestY: 0.8, pelvisY: 0.5, knees: 500 }))).toBe('kneeling');
    expect(classifyFeatures(feat({ spineUp: 0.8, chestFwdY: 0.3, chestY: 0.3, pelvisY: 0.11, seat: 400 }))).toBe('seated');
    expect(classifyFeatures(feat({ spineUp: 1, chestFwdY: 0, chestY: 1.35, pelvisY: 0.98, feet: 730 }))).toBe('standing');
  });

  it('a body that is neither lying nor upright is other', () => {
    expect(classifyFeatures(feat({ spineUp: -0.8, chestFwdY: 0, chestY: 0.4, pelvisY: 0.9 }))).toBe('other');
  });
});
