/**
 * Dev tool (not a test): per-frame stability margin of one standing-balanced reach.
 *
 *   npx tsx tests/integration/behaviours/tools/marginTrace.ts [site] [hand] [armReachParamsJSON]
 *   e.g. npx tsx tests/integration/behaviours/tools/marginTrace.ts head_front left
 *
 * One character on a floor slab, bodyBalanceB underneath (as the standing-balanced case of the
 * reach table: 1.5 s settle), then armReach to the site for 4 s. Prints the minimum stability
 * margin, the capture-point excursion and the lowest foot load, then the frames around the minimum
 * and every 1/3 s: margin, capture point (from its value at the reach start), COM margin, support
 * polygon (cm, x,z pairs), each foot's contact / load, and the left foot's support points, corner
 * clearances (mm), contact count and tilt. Shows when a fully unloaded foot rocks onto a corner and
 * the support polygon collapses to the other foot.
 */
import { createWorld } from '../../../../src/world/index.js';
import { armReach, PRIORITY } from '../../../../src/behaviours/index.js';
import { BALANCED, BALANCE_SETTLE, spawnPosture } from '../reachTable.js';

const [site = 'head_front', hand = 'left', pj = '{}'] = process.argv.slice(2);
const world = await createWorld({ seed: 21 });
world.addStatic({ name: 'floor', shape: { kind: 'box', halfExtents: [1.4, 0.5, 1.4] }, position: [0, -0.5, 0], friction: 1 });
const ch = spawnPosture(world, BALANCED, 0);
for (let k = 0; k < Math.round(BALANCE_SETTLE * 60); k++) world.step();
ch.behaviours.start(armReach, { target: 'part', site, hand, ...JSON.parse(pj) } as never, { fadeIn: 0.1, priority: PRIORITY.upperBodyHigh });
const f = ch.sensors;
const cp0 = [f.capturePoint[0]!, f.capturePoint[2]!];
let min = Infinity, kmin = 0, cpx = 0, minLoad = 1;
const lines: string[] = [];
const cm = (x: number): string => (100 * x).toFixed(1);
for (let k = 0; k < 240; k++) {
  world.step();
  const m = f.stabilityMargin;
  if (m < min) { min = m; kmin = k; }
  cpx = Math.max(cpx, Math.hypot(f.capturePoint[0]! - cp0[0]!, f.capturePoint[2]! - cp0[1]!));
  minLoad = Math.min(minLoad, f.footL.load, f.footR.load);
  const poly = Array.from(f.supportPolygon.subarray(0, 2 * f.supportCount)).map((x) => (100 * x).toFixed(0)).join(',');
  const L = f.footL;
  const cc = L.cornerClearance ? Array.from(L.cornerClearance).map((x) => (1000 * x).toFixed(0)).join(',') : '-';
  const ev = ch.behaviours.events.filter((e) => e.type !== 'started').map((e) => `${e.behaviour}:${e.type}`).join(',');
  lines.push(`k=${k} t=${(k / 60).toFixed(2)} margin=${cm(m)} cp=${cm(f.capturePoint[0]! - cp0[0]!)},${cm(f.capturePoint[2]! - cp0[1]!)} comMargin=${cm(f.comMargin)} `
    + `poly(${f.supportCount})=${poly} L=${L.contact ? 1 : 0}/${L.load.toFixed(2)} R=${f.footR.contact ? 1 : 0}/${f.footR.load.toFixed(2)} `
    + `Lpoints=${L.supportPointCount ?? '-'} Lcorners(mm)=${cc} Lcontacts=${L.contactCount} Ltilt=${(L.tilt * 180 / Math.PI).toFixed(1)}${ev ? ' ev=' + ev : ''}`);
}
console.log(`${site} / ${hand}: min margin ${cm(min)} cm at t=${(kmin / 60).toFixed(2)} s, capture-point excursion ${cm(cpx)} cm, lowest foot load ${minLoad.toFixed(2)}`);
console.log('-- around the minimum');
for (let k = Math.max(0, kmin - 8); k < Math.min(240, kmin + 6); k++) console.log(lines[k]);
console.log('-- every 1/3 s');
for (let k = 0; k < 240; k += 20) console.log(lines[k]);
