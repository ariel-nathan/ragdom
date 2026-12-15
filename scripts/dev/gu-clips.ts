// Dev: build the built-in get-up clips, print the validation numbers per key and per bake, and write an HTML page of
// side views of every key and of frames every 0.25 s (SVG; GU_FRONT=1 adds front and top views of the keys), and a
// contact sheet (sheet-<parts>.html: one row per clip, 10 side views at even times with the stage and the planted contacts).
//   npx tsx scripts/dev/gu-clips.ts [outDir] [clipName,...]     (RAGDOM_SPINE=4 for the 21-part rig)
import { mkdirSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { defaultHumanoid } from '../../src/rig/variants.js';
import { buildClip } from '../../src/behaviours/library/getup/author.js';
import { BUILTIN_CLIPS } from '../../src/behaviours/library/getup/clips.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';
import { createGetUpSample } from '../../src/behaviours/library/getup/clip.js';
import { partShapes } from '../../src/behaviours/library/getup/geom.js';
import { bodyCom } from '../../src/behaviours/library/getup/geom.js';

const outDir = process.argv[2] ?? 'reports/gu-clips';
const only = process.argv[3];
const rig = createRigInfo(defaultHumanoid());
const PS = 7;
const st = new Float64Array(PS * rig.partCount);
const sh = partShapes(rig);
const f2 = (x: number): string => (Number.isFinite(x) ? x.toFixed(3) : '  -  ');

function rotv(q: ArrayLike<number>, o: number, v: number[]): number[] {
  const x = q[o]!, y = q[o + 1]!, z = q[o + 2]!, w = q[o + 3]!;
  const [vx, vy, vz] = v as [number, number, number];
  const tx = 2 * (y * vz - z * vy), ty = 2 * (z * vx - x * vz), tz = 2 * (x * vy - y * vx);
  return [vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz), vz + w * tz + (x * ty - y * tx)];
}

/** SVG of the body in states st: view 'side' (z right, y up), 'front' (x left→ drawn mirrored: -x right), 'top' (z up, -x right). */
function svgBody(view: 'side' | 'front' | 'top', contacts: number[], label: string, W = 150, H = 125, s = 62): string {
  const proj = (p: number[]): [number, number] => {
    if (view === 'side') return [W / 2 + s * p[2]!, H - 12 - s * p[1]!];
    if (view === 'front') return [W / 2 - s * p[0]!, H - 12 - s * p[1]!];
    return [W / 2 - s * p[0]!, H / 2 - s * p[2]!];
  };
  // centre the view on the pelvis horizontally
  const pel = [st[0]!, st[1]!, st[2]!];
  const c0 = proj(pel);
  const dx = W / 2 - c0[0], dy = view === 'top' ? H / 2 - c0[1] : 0;
  const P = (p: number[]): string => { const q = proj(p); return `${(q[0] + dx).toFixed(1)},${(q[1] + dy).toFixed(1)}`; };
  const parts: string[] = [];
  // draw order: by depth (side: x; front: z; top: y)
  const order = Array.from({ length: rig.partCount }, (_, i) => i).sort((a, b) => {
    const k = view === 'side' ? 0 : view === 'front' ? 2 : 1;
    const sa = view === 'side' ? 1 : -1;
    return sa * (st[PS * b + k]! - st[PS * a + k]!) * (view === 'side' ? -1 : 1);
  });
  for (const i of order) {
    const o = PS * i, c = [st[o]!, st[o + 1]!, st[o + 2]!];
    const r = rig.partRegion[i];
    const col = r === 'arm_l' || r === 'leg_l' ? '#3a7bd5' : r === 'arm_r' || r === 'leg_r' ? '#d5533a' : '#555';
    const k = sh.kind[i]!, d = 3 * i;
    if (k === 1) {
      const a = rotv(st, o + 3, [0, sh.dims[d]!, 0]);
      parts.push(`<line x1="${P([c[0]! + a[0]!, c[1]! + a[1]!, c[2]! + a[2]!]).split(',')[0]}" y1="${P([c[0]! + a[0]!, c[1]! + a[1]!, c[2]! + a[2]!]).split(',')[1]}" x2="${P([c[0]! - a[0]!, c[1]! - a[1]!, c[2]! - a[2]!]).split(',')[0]}" y2="${P([c[0]! - a[0]!, c[1]! - a[1]!, c[2]! - a[2]!]).split(',')[1]}" stroke="${col}" stroke-opacity="0.75" stroke-width="${(2 * sh.dims[d + 1]! * s).toFixed(1)}" stroke-linecap="round"/>`);
    } else if (k === 2) {
      const q = P(c).split(',');
      parts.push(`<circle cx="${q[0]}" cy="${q[1]}" r="${(sh.dims[d]! * s).toFixed(1)}" fill="${col}" fill-opacity="0.75"/>`);
    } else {
      const pts: [number, number][] = [];
      for (let m = 0; m < 8; m++) {
        const v = rotv(st, o + 3, [(m & 1 ? 1 : -1) * sh.dims[d]!, (m & 2 ? 1 : -1) * sh.dims[d + 1]!, (m & 4 ? 1 : -1) * sh.dims[d + 2]!]);
        const q = P([c[0]! + v[0]!, c[1]! + v[1]!, c[2]! + v[2]!]).split(',').map(Number);
        pts.push([q[0]!, q[1]!]);
      }
      // convex hull
      pts.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
      const cr = (o2: [number, number], a: [number, number], b: [number, number]): number => (a[0] - o2[0]) * (b[1] - o2[1]) - (a[1] - o2[1]) * (b[0] - o2[0]);
      const lo: [number, number][] = [], up: [number, number][] = [];
      for (const p of pts) { while (lo.length >= 2 && cr(lo[lo.length - 2]!, lo[lo.length - 1]!, p) <= 0) lo.pop(); lo.push(p); }
      for (let m = pts.length - 1; m >= 0; m--) { const p = pts[m]!; while (up.length >= 2 && cr(up[up.length - 2]!, up[up.length - 1]!, p) <= 0) up.pop(); up.push(p); }
      const hull = lo.slice(0, -1).concat(up.slice(0, -1));
      parts.push(`<polygon points="${hull.map((p) => `${p[0].toFixed(1)},${p[1].toFixed(1)}`).join(' ')}" fill="${col}" fill-opacity="0.6" stroke="#222" stroke-width="0.5"/>`);
    }
  }
  const com = new Float64Array(3);
  bodyCom(rig, st, PS, com);
  const cq = P([com[0]!, view === 'top' ? com[1]! : 0, com[2]!]).split(',');
  const ground = view === 'top' ? '' : `<line x1="0" y1="${H - 12}" x2="${W}" y2="${H - 12}" stroke="#090" stroke-width="1"/>`;
  return `<svg width="${W}" height="${H}" style="background:#fafafa;margin:2px;border:1px solid #ddd">${ground}${parts.join('')}<circle cx="${cq[0]}" cy="${cq[1]}" r="3" fill="#0a0"/><text x="2" y="9" font-size="8">${label} ${view} c:${contacts.join('')}</text></svg>`;
}

mkdirSync(outDir, { recursive: true });
const CN = ['hL', 'hR', 'kL', 'kR', 'fL', 'fR'];
const sheet: string[] = [`<html><head><title>get-up contact sheet (${rig.partCount} parts)</title></head><body style="font-family:sans-serif;margin:4px">`,
  `<h2 style="font-size:14px">Get-up clips, ${rig.partCount}-part body: side view (z right, y up; blue = left limbs, red = right, green dot = COM projected to the ground). 10 even times per clip; label: time, stage, planted contacts.</h2><table style="border-collapse:collapse">`];
const html: string[] = ['<html><body style="font-family:sans-serif;margin:2px"><style>svg{margin:1px!important}h3{font-size:11px;margin:2px}</style>'];
for (const spec of BUILTIN_CLIPS) {
  if (only && !only.split(',').includes(spec.name)) continue;
  const t0 = performance.now();
  const b = buildClip(rig, spec);
  const ms = performance.now() - t0;
  const s = b.stats;
  console.log(`\n== ${spec.name} (${rig.partCount} parts) duration ${b.clip.duration.toFixed(2)} s, built in ${ms.toFixed(0)} ms`);
  console.log(`   bake: maxRaise ${f2(s.maxRaise)}  slip hand ${f2(s.maxSlipHand)} foot ${f2(s.maxSlipFoot)} knee ${f2(s.maxSlipKnee)} (m/frame)  ikErr ${f2(s.maxIkError)}  clamp ${(s.maxClamp * 57.3).toFixed(1)} deg`);
  html.push(`<h3>${spec.name} (${b.clip.duration.toFixed(2)} s) raise ${f2(s.maxRaise)} slip h/f/k ${f2(s.maxSlipHand)}/${f2(s.maxSlipFoot)}/${f2(s.maxSlipKnee)}</h3><div>`);
  b.keys.forEach((k, i) => {
    const ks = spec.keys[i]!;
    forwardKinematics(rig, k.pose, k.pos, k.rot, st, PS);
    const lows: string[] = [];
    for (let p = 0; p < rig.partCount; p++) {
      const y = st[PS * p + 1]!; void y;
    }
    console.log(`   key ${i} t=${ks.t.toFixed(2)} ${ks.stage ?? ''}: pelvis (${f2(k.pos[0]!)}, ${f2(k.pos[1]!)}, ${f2(k.pos[2]!)}) lowest ${f2(s.keyLowest[i]!)} ${s.keyLowestPart[i]} contactH ${f2(s.keyContactHeight[i]!)} comMargin ${f2(s.keyComMargin[i]!)} [${ks.contacts.join(',')}] ${lows.join(' ')}`);
    const kp = s.keyPoints[i]!;
    const nm = ['hL', 'hR', 'kL', 'kR', 'fL', 'fR', 'com'];
    console.log('      ' + nm.map((n, c) => `${n}(${kp[3 * c]!.toFixed(2)},${kp[3 * c + 1]!.toFixed(2)},${kp[3 * c + 2]!.toFixed(2)})`).join(' '));
    html.push(svgBody('side', [], `k${i} ${ks.stage ?? ''}`));
    if (process.env.GU_FRONT) html.push(svgBody('front', [], `k${i}`), svgBody('top', [], `k${i}`));
  });
  html.push('</div><div>');
  const smp = createGetUpSample(rig);
  {
    const row: string[] = [`<tr><td style="font-size:11px;vertical-align:top;width:90px"><b>${spec.name}</b><br>${b.clip.duration.toFixed(2)} s<br>from ${spec.startPose}<br>step ${spec.stepLeg ?? 'both'}, arms ${spec.supportArm}</td>`];
    for (let k = 0; k < 10; k++) {
      const t = (k / 9) * b.clip.duration;
      b.clip.sample(t, smp);
      forwardKinematics(rig, smp.pose, smp.rootPosition, smp.rootRotation, st, PS);
      const c: string[] = [];
      for (let q = 0; q < 6; q++) if (smp.contact[q]! > 0.5) c.push(CN[q]!);
      const stg = b.clip.stages[smp.stage]?.name ?? '';
      row.push(`<td>${svgBody('side', [], `${t.toFixed(2)}s ${stg} [${c.join(' ')}]`, 130, 110, 54).replace(' side c:', '')}</td>`);
    }
    sheet.push(row.join('') + '</tr>');
  }
  for (let t = 0; t <= b.clip.duration + 1e-6; t += 0.25) {
    b.clip.sample(t, smp);
    forwardKinematics(rig, smp.pose, smp.rootPosition, smp.rootRotation, st, PS);
    const c: number[] = [];
    for (let k = 0; k < 6; k++) if (smp.contact[k]! > 0.5) c.push(k);
    html.push(svgBody('side', c, `t${t.toFixed(1)}`));
  }
  html.push('</div>');
}
html.push('</body></html>');
sheet.push('</table></body></html>');
writeFileSync(join(outDir, `sheet-${rig.partCount}.html`), sheet.join('\n'));
console.log(`wrote ${join(outDir, `sheet-${rig.partCount}.html`)}`);
writeFileSync(join(outDir, `clips-${rig.partCount}.html`), html.join('\n'));
console.log(`\nwrote ${join(outDir, `clips-${rig.partCount}.html`)}`);
