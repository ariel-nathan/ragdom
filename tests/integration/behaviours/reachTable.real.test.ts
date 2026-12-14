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
 *   fourth pass: 218 (44 / 44 / 44 / 43 / 43), 0.91° (re-plan of a caught hand, mirror-
 *   consistent solver, elbow cupped with the fingers). Misses: the right foot lying on the
 *   right side (the other leg on it), the right elbow with the left hand on 'ground'.
 * Also: the balanced standing posture (bodyBalanceB underneath) and the left/right mirror
 * symmetry of the outcomes.
 */
import { describe, expect, it } from 'vitest';
import { BALANCED, bestHand, mirrorPairs, POSTURES, runReachTable, TABLE_SITES, type Posture, type ReachRow } from './reachTable.js';
import { report } from './helpers.js';

const ok = (r: ReachRow): boolean => r.dist <= 0.02 && r.contact;

/** Release after the reach (params.release), measured for this long. */
const RELEASE_S = 3;

/**
 * No silent misses: every reach ends reached (the hand within 2 cm of its contact point at the end) or with
 * 'unreachable' / 'assistNeeded'. Returns the rows that break it.
 */
function silentMisses(rows: readonly ReachRow[]): ReachRow[] {
  return rows.filter((r) => r.dist > 0.02 && !r.events.some((e) => e.startsWith('unreachable') || e.startsWith('assistNeeded')));
}

/**
 * The release (eased out, no layer below or relax below). The limit is on what the release ADDS: a hand at most
 * MOVING_AT_START (relative to the chest) when the release is asked for must stay ≤ 2.5 m/s during it; a hand
 * already moving faster (the reach itself still under way, e.g. a hand slipping off its target as it reports
 * 'unreachable') must not be sped up: its peak stays ≤ its speed at the start + MOVING_AT_START. Those rows are
 * listed as moving at release. 'At the start' is when the release's own commands start acting (the update that
 * takes the request still outputs the reach's, which it eases from). Joints stay within the reach bounds (elbow 700°/s, shoulder 500°/s) either way.
 */
const MOVING_AT_START = 0.5;
function checkRelease(rows: readonly ReachRow[], label: string): void {
  const still = rows.filter((r) => r.relStartSpeed <= MOVING_AT_START), moving = rows.filter((r) => r.relStartSpeed > MOVING_AT_START);
  const worst = [...still].sort((a, b) => b.relHandSpeed - a.relHandSpeed)[0]!;
  report(`  ${label} release: hand ≤ ${worst.relHandSpeed.toFixed(2)} m/s (${worst.site} ${worst.posture} ${worst.hand}), elbow ≤ ${Math.max(...rows.map((r) => r.relElbow)).toFixed(0)}°/s, shoulder ≤ ${Math.max(...rows.map((r) => r.relShoulder)).toFixed(0)}°/s, finished within ${RELEASE_S} s: ${rows.filter((r) => !Number.isNaN(r.relTime)).length}/${rows.length}`);
  for (const r of moving) report(`  moving at release: ${r.site} ${r.posture} ${r.hand}: ${r.relStartSpeed.toFixed(2)} m/s at the start, peak ${r.relHandSpeed.toFixed(2)} m/s`);
  for (const r of still) expect(r.relHandSpeed, `release hand speed ${r.site} ${r.posture} ${r.hand}`).toBeLessThanOrEqual(2.5);
  for (const r of moving) expect(r.relHandSpeed, `release hand speed (moving at release, ${r.relStartSpeed.toFixed(2)} m/s) ${r.site} ${r.posture} ${r.hand}`).toBeLessThanOrEqual(r.relStartSpeed + MOVING_AT_START);
  for (const r of rows) {
    expect(r.relElbow, `release elbow ${r.site} ${r.posture} ${r.hand}`).toBeLessThanOrEqual(700);
    expect(r.relShoulder, `release shoulder ${r.site} ${r.posture} ${r.hand}`).toBeLessThanOrEqual(500);
  }
}

/** Sites that must be reached (≤ 2 cm, in contact) in every posture by the best hand. */
const EVERY_POSTURE = [
  // trunk front / back
  'chest_center', 'chest_l', 'chest_r', 'abdomen', 'lower_back', 'kidney_l', 'kidney_r', 'pelvis_front', 'groin', 'hip_l', 'hip_r', 'flank_l', 'flank_r',
  // head and neck (palm or finger pads as the site says)
  'head_front', 'face', 'throat', 'head_side_l', 'head_side_r', 'head_top', 'head_back', 'neck_side_l', 'neck_side_r',
  // the other arm (it comes forward to meet the hand)
  'shoulder_l', 'shoulder_r', 'upperarm_l', 'upperarm_r', 'elbow_l', 'forearm_l', 'forearm_r', 'hand_l', 'hand_r',
  // the top of the foot (the opposite hand, the leg drawn up)
  'foot_l',
  // legs (whole-body cooperation: the unloaded leg is drawn up)
  'thigh_front_l', 'thigh_front_r', 'thigh_outer_l', 'thigh_outer_r', 'thigh_inner_l', 'thigh_inner_r', 'knee_l', 'knee_r', 'shin_l', 'shin_r',
];

function line(r: ReachRow): string {
  const t = Number.isNaN(r.time) ? '   - ' : r.time.toFixed(2);
  const a = r.assist ? ` assist: hip ${r.assist.hipFlexion}° knee ${r.assist.kneeFlexion}°` : '';
  return `  ${r.site.padEnd(14)} ${r.hand.padEnd(5)} ${r.posture.padEnd(8)} | ${(100 * r.dist).toFixed(1).padStart(5)} cm | ${r.contact ? 'yes' : 'no '} | ${t}${a}`;
}

describe('armReach reach table (real physics)', () => {
  it('every site × hand × posture: best-hand coverage ≥ 214 / 220', async () => {
    const rows = await runReachTable({ postures: POSTURES, sites: TABLE_SITES, seconds: 4, releaseSeconds: RELEASE_S });
    report('\narmReach reach table: site / hand / posture | hand→contact centre | contact | time within 2 cm');
    for (const r of rows) report(line(r));
    const best = bestHand(rows);
    const cells = [...best.values()];
    const reached = cells.filter(ok);
    report(`  best hand within 2 cm with contact: ${reached.length}/${cells.length}`);
    for (const r of cells.filter((x) => !ok(x))) report(`  miss: ${r.site} ${r.posture} (${r.hand}) ${(100 * r.dist).toFixed(1)} cm${r.contact ? ' in contact' : ''}`);
    expect(cells.length).toBe(TABLE_SITES.length * POSTURES.length);
    expect(reached.length).toBeGreaterThanOrEqual(214);
    for (const site of EVERY_POSTURE) {
      for (const posture of POSTURES) {
        const r = best.get(site + '|' + posture)!;
        expect(r.dist, `${site} ${posture} (${r.hand})`).toBeLessThan(0.02);
        expect(r.contact, `${site} ${posture} (${r.hand})`).toBe(true);
      }
    }
    // joint commands stay inside the limits (the table's worst measured overshoot)
    expect(Math.max(...rows.map((r) => r.maxLimitViolationDeg))).toBeLessThan(1.5);
    // every row (both hands) ends reached or reported; then the release stays slow
    const silent = silentMisses(rows);
    report(`  no silent misses (40 iterations): ${rows.length - silent.length}/${rows.length} rows within 2 cm or reported`);
    for (const r of silent) report(`  SILENT: ${line(r)} ${r.events.join(',')}`);
    expect(silent.map((r) => `${r.site} ${r.posture} ${r.hand}`)).toEqual([]);
    checkRelease(rows, '40 iterations');
  }, 900_000);

  it('fewer solver iterations (a host at 20 velocity iterations): no silent misses, slow release', async () => {
    const rows = await runReachTable({ postures: POSTURES, sites: TABLE_SITES, seconds: 4, velIters: 20, releaseSeconds: RELEASE_S });
    const silent = silentMisses(rows);
    report(`\narmReach reach table at 20 velocity iterations: ${rows.filter(ok).length}/${rows.length} rows within 2 cm in contact; no silent misses: ${rows.length - silent.length}/${rows.length}`);
    for (const r of silent) report(`  SILENT: ${line(r)} ${r.events.join(',')} (off 2 cm for the last ${r.offFor.toFixed(2)} s)`);
    expect(silent.map((r) => `${r.site} ${r.posture} ${r.hand}`)).toEqual([]);
    checkRelease(rows, '20 iterations');
  }, 900_000);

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

  it('standing balanced (bodyBalanceB underneath): no step, no balanceLost; the legs below the knee and the inner thigh are left to the balance layer', async () => {
    const rows = await runReachTable({ postures: [BALANCED], sites: TABLE_SITES, seconds: 4 });
    report('\narmReach standing on the floor, bodyBalanceB underneath | steps | min stability margin | capture-point excursion | trunk lean');
    for (const r of rows) report(`${line(r)} | steps ${r.steps}${r.balanceLost ? ' LOST' : ''} | margin ${(100 * r.minMargin).toFixed(1)} cm | cp ${(100 * r.cpExcursion).toFixed(1)} cm | lean ${r.trunkLeanDeg.toFixed(0)}°`);
    for (const r of rows) {
      expect(r.steps, `${r.site} ${r.hand}: no step`).toBe(0);
      expect(r.balanceLost, `${r.site} ${r.hand}: balance kept`).toBe(false);
      expect(r.minMargin, `${r.site} ${r.hand}: capture point inside the feet`).toBeGreaterThan(0.03);
    }
    const best = bestHand(rows);
    // the leg sites a standing body cannot reach without moving that leg: declined at once
    const declined = (s: string): boolean => /^(shin|foot|thigh_inner)_/.test(s);
    const misses: ReachRow[] = [];
    for (const site of TABLE_SITES) {
      const r = best.get(site + '|' + BALANCED)!;
      if (declined(site)) {
        for (const x of rows.filter((y) => y.site === site)) {
          expect(x.events[0], `${site} ${x.hand}: assistNeeded at once`).toBe('assistNeeded@0.00');
          expect(x.events.some((e) => e.startsWith('reached')), `${site} ${x.hand}: no reach`).toBe(false);
          expect(x.trunkLeanDeg, `${site} ${x.hand}: the body stays as it is`).toBeLessThan(5);
        }
      } else if (/^knee_/.test(site)) {
        // the trunk alone (the stance legs are the balancer's) brings the hand to the knee only
        // when it can: otherwise assistNeeded
        expect(ok(r) || r.events.some((e) => e.startsWith('assistNeeded')), `${site}`).toBe(true);
      } else if (!ok(r)) misses.push(r);
    }
    // every upper-body, head, neck, arm, trunk, hip and thigh site is reached by the best hand
    for (const r of misses) report(`  miss: ${r.site} (${r.hand}) ${(100 * r.dist).toFixed(1)} cm ${r.events.join(',')}`);
    expect(misses.map((r) => `${r.site} (${r.hand}) ${(100 * r.dist).toFixed(1)} cm`)).toEqual([]);
    for (const r of rows) expect(r.events.some((e) => e.startsWith('error')), `${r.site} ${r.hand}: no behaviour error`).toBe(false);
  }, 600_000);

  it('left/right mirror symmetry: mirrored cases end at mirrored points', async () => {
    // symmetric postures, plus lying on the right side vs lying on the left side; for every pair
    // (site, hand, posture) ↔ (mirrored site, other hand, mirrored posture), the two hands' end
    // points, one mirrored, in the target part's rest frame. The solver and the planning are
    // exactly mirror-consistent (upperBody.test.ts); the physics is not bit-symmetric, so the
    // tiny differences can still tip a case where the hand gets caught on the way.
    // Each case runs in its own world (batch: 1): in a shared world the solver order between
    // unrelated characters changes where a case settles by up to ~1 cm (side lower_back: 0.3 cm
    // apart in separate worlds, 0.7–1.3 cm in shared ones), which is not a handedness effect.
    const postures: Posture[] = ['standing', 'supine', 'prone', 'ground', 'side', 'side-left'];
    const rows = await runReachTable({ postures, sites: TABLE_SITES, seconds: 4, batch: 1 });
    const pairs = mirrorPairs(rows);
    const both = pairs.filter((p) => ok(p.a) && ok(p.b)), one = pairs.filter((p) => ok(p.a) !== ok(p.b)), none = pairs.filter((p) => !ok(p.a) && !ok(p.b));
    const st = (ps: typeof pairs): string => `${ps.length} pairs, ${ps.filter((p) => p.d > 0.01).length} > 1 cm, max ${(100 * Math.max(0, ...ps.map((p) => p.d))).toFixed(1)} cm`;
    report(`\narmReach mirror symmetry (${pairs.length} pairs): both reached: ${st(both)}; one reached: ${st(one)}; neither: ${st(none)}`);
    for (const p of pairs.filter((x) => x.d > 0.01)) report(`  ${p.a.posture} ${p.a.site}/${p.a.hand} ${(100 * p.a.dist).toFixed(1)} vs ${p.b.posture} ${p.b.site}/${p.b.hand} ${(100 * p.b.dist).toFixed(1)}: ${(100 * p.d).toFixed(1)} cm`);
    expect(pairs.length).toBeGreaterThan(220);
    // reached on both sides: at mirrored points (≤ 1 cm for ≥ 97 %, never beyond 1.5 cm)
    expect(both.filter((p) => p.d <= 0.01).length / both.length).toBeGreaterThanOrEqual(0.97);
    for (const p of both) expect(p.d, `${p.a.posture} ${p.a.site}/${p.a.hand}`).toBeLessThan(0.015);
    // reached on one side only (a case tipped by the physics): at most 3 of the pairs
    expect(one.length).toBeLessThanOrEqual(3);
    // and no silent misses in these worlds either (one case per world)
    const silent = silentMisses(rows);
    report(`  no silent misses (mirror runs): ${rows.length - silent.length}/${rows.length}`);
    for (const r of silent) report(`  SILENT: ${line(r)} ${r.events.join(',')} (off 2 cm for the last ${r.offFor.toFixed(2)} s)`);
    expect(silent.map((r) => `${r.site} ${r.posture} ${r.hand}`)).toEqual([]);
  }, 600_000);
});
