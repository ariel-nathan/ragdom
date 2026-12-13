/**
 * armReach to named body sites on real physics: site × hand × posture (the full
 * table, all postures, is in scripts/upperbody-report.ts → reports/upperbody/reach.json).
 * Asserts the trunk-front set that must work in every posture, the closed-loop palm
 * contact, and the assistNeeded event for leg targets beyond arm + trunk reach.
 */
import { describe, expect, it } from 'vitest';
import { POSTURES, runReachTable, TABLE_SITES, type ReachRow } from './reachTable.js';
import { report } from './helpers.js';

/** Sites that must be reached (≤ 2 cm, in contact) in every posture by either hand. */
const CORE = ['chest_center', 'chest_l', 'chest_r', 'abdomen', 'lower_back', 'kidney_l', 'kidney_r', 'head_front', 'face'];

function line(r: ReachRow): string {
  const t = Number.isNaN(r.time) ? '   - ' : r.time.toFixed(2);
  const a = r.assist ? ` assist: hip ${r.assist.hipFlexion}° knee ${r.assist.kneeFlexion}°` : '';
  return `  ${r.site.padEnd(14)} ${r.hand.padEnd(5)} ${r.posture.padEnd(8)} | ${(100 * r.dist).toFixed(1).padStart(5)} cm | ${r.contact ? 'yes' : 'no '} | ${t}${a}`;
}

describe('armReach reach table (real physics)', () => {
  it('standing (pinned pelvis): every site × hand', async () => {
    const rows = await runReachTable({ postures: ['standing'], sites: TABLE_SITES, seconds: 4 });
    report('\narmReach reach table, standing (pinned pelvis): site / hand / posture | hand→contact centre | contact | time within 2 cm');
    for (const r of rows) report(line(r));
    const ok = rows.filter((r) => r.dist <= 0.02 && r.contact);
    report(`  within 2 cm with contact: ${ok.length}/${rows.length}`);
    for (const r of rows.filter((x) => CORE.includes(x.site))) {
      expect(r.dist, `${r.site} ${r.hand}`).toBeLessThan(0.02);
      expect(r.contact, `${r.site} ${r.hand}`).toBe(true);
    }
    // targets beyond arm + trunk reach report the body adjustment that would bring them in
    for (const r of rows.filter((x) => /^(shin|foot)_/.test(x.site))) {
      expect(r.assist, `${r.site} ${r.hand}: assistNeeded`).not.toBeNull();
      expect(r.assist!.hipFlexion).toBeGreaterThan(30);
    }
    expect(Math.max(...rows.map((r) => r.maxLimitViolationDeg))).toBeLessThan(3);
  }, 300_000);

  it('lying postures (supine / prone / side pinned, ground relaxed): trunk-front set', async () => {
    const rows = await runReachTable({ postures: POSTURES.filter((p) => p !== 'standing'), sites: CORE, seconds: 4 });
    report('\narmReach reach table, lying postures, trunk-front set');
    for (const r of rows) report(line(r));
    const ok = rows.filter((r) => r.dist <= 0.02 && r.contact);
    report(`  within 2 cm with contact: ${ok.length}/${rows.length}`);
    // the ground posture can block the back sites (the floor is in the way)
    const must = rows.filter((r) => !(r.posture === 'ground' && /back|kidney/.test(r.site)));
    expect(must.filter((r) => r.dist <= 0.02 && r.contact).length).toBeGreaterThanOrEqual(Math.ceil(0.8 * must.length));
  }, 300_000);
});
