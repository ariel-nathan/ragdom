/**
 * armReach to named body sites on real physics: site × hand × posture (the full
 * table is also printed by scripts/upperbody-report.ts → reports/upperbody/reach.json).
 * Asserts the best-hand coverage of the whole table (44 sites × 5 postures), the sets
 * that must work in every posture, the closed-loop palm contact, the joint limits, and
 * the assistNeeded event for leg targets when the legs may not cooperate.
 *
 * History (best hand within 2 cm and in contact, of 220; reports/ is not versioned):
 *   before the arm solver / cooperation work: 104 (standing 21, supine 19, prone 21,
 *   side 20, ground 23), worst limit overshoot 3.47°;
 *   after: 207 (standing 42, supine 42, prone 41, side 41, ground 41), 0.93°. Misses:
 *   the top of the foot (10 cells) and the right elbow with the left hand prone / side /
 *   ground (3 cells).
 */
import { describe, expect, it } from 'vitest';
import { bestHand, POSTURES, runReachTable, TABLE_SITES, type ReachRow } from './reachTable.js';
import { report } from './helpers.js';

const ok = (r: ReachRow): boolean => r.dist <= 0.02 && r.contact;

/** Sites that must be reached (≤ 2 cm, in contact) in every posture by the best hand. */
const EVERY_POSTURE = [
  // trunk front / back
  'chest_center', 'chest_l', 'chest_r', 'abdomen', 'lower_back', 'kidney_l', 'kidney_r', 'pelvis_front', 'groin', 'hip_l', 'hip_r', 'flank_l', 'flank_r',
  // head and neck (palm or finger pads as the site says)
  'head_front', 'face', 'throat', 'head_side_l', 'head_side_r', 'head_top', 'head_back', 'neck_side_l', 'neck_side_r',
  // the other arm (it comes forward to meet the hand)
  'shoulder_l', 'shoulder_r', 'upperarm_l', 'upperarm_r', 'elbow_l', 'forearm_l', 'forearm_r', 'hand_l', 'hand_r',
  // legs (whole-body cooperation: the unloaded leg is drawn up)
  'thigh_front_l', 'thigh_front_r', 'thigh_outer_l', 'thigh_outer_r', 'thigh_inner_l', 'thigh_inner_r', 'knee_l', 'knee_r', 'shin_l', 'shin_r',
];

function line(r: ReachRow): string {
  const t = Number.isNaN(r.time) ? '   - ' : r.time.toFixed(2);
  const a = r.assist ? ` assist: hip ${r.assist.hipFlexion}° knee ${r.assist.kneeFlexion}°` : '';
  return `  ${r.site.padEnd(14)} ${r.hand.padEnd(5)} ${r.posture.padEnd(8)} | ${(100 * r.dist).toFixed(1).padStart(5)} cm | ${r.contact ? 'yes' : 'no '} | ${t}${a}`;
}

describe('armReach reach table (real physics)', () => {
  it('every site × hand × posture: best-hand coverage ≥ 205 / 220', async () => {
    const rows = await runReachTable({ postures: POSTURES, sites: TABLE_SITES, seconds: 4 });
    report('\narmReach reach table: site / hand / posture | hand→contact centre | contact | time within 2 cm');
    for (const r of rows) report(line(r));
    const best = bestHand(rows);
    const cells = [...best.values()];
    const reached = cells.filter(ok);
    report(`  best hand within 2 cm with contact: ${reached.length}/${cells.length}`);
    for (const r of cells.filter((x) => !ok(x))) report(`  miss: ${r.site} ${r.posture} (${r.hand}) ${(100 * r.dist).toFixed(1)} cm${r.contact ? ' in contact' : ''}`);
    expect(cells.length).toBe(TABLE_SITES.length * POSTURES.length);
    expect(reached.length).toBeGreaterThanOrEqual(205);
    for (const site of EVERY_POSTURE) {
      for (const posture of POSTURES) {
        const r = best.get(site + '|' + posture)!;
        expect(r.dist, `${site} ${posture} (${r.hand})`).toBeLessThan(0.02);
        expect(r.contact, `${site} ${posture} (${r.hand})`).toBe(true);
      }
    }
    // joint commands stay inside the limits (the table's worst measured overshoot)
    expect(Math.max(...rows.map((r) => r.maxLimitViolationDeg))).toBeLessThan(1.5);
  }, 600_000);

  it('legs not allowed to cooperate (cooperate: false): shin / foot report assistNeeded', async () => {
    // a standing reach to the lower leg needs the legs; when they may not move (a balance
    // layer owns them) the behaviour reports the hip / knee posture that would bring the target in
    const rows = await runReachTable({ postures: ['standing'], sites: ['shin_l', 'shin_r', 'foot_l', 'foot_r'], seconds: 4, params: { cooperate: false } });
    report('\narmReach, standing, cooperate: false (legs not allowed)');
    for (const r of rows) report(line(r));
    for (const r of rows) {
      expect(r.assist, `${r.site} ${r.hand}: assistNeeded`).not.toBeNull();
      expect(r.assist!.hipFlexion).toBeGreaterThan(30);
    }
  }, 300_000);
});
