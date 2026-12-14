/** Dev: bytes per step of a whole get-up playback (the test's case), per rig; PROFILE=1 lists allocation sites. */
import v8 from 'node:v8';
import { HUMANOID } from '../../src/rig/humanoid.js';
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { createHumanoid } from '../../src/rig/variants.js';
import { builtinLibrary } from '../../src/behaviours/library/getup/select.js';
import { createGetUpSample } from '../../src/behaviours/library/getup/clip.js';
import { GetUpPlayer } from '../../src/behaviours/library/getup/player.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';
import { STATE_STRIDE } from '../../src/core/types.js';
const FLAT = { raycast(o: readonly number[], d: readonly number[], max: number, out: { point: number[]; normal: number[]; distance: number }): boolean {
  if (d[1]! >= 0) return false; const t = o[1]! / -d[1]!; if (t > max) return false;
  out.point[0] = o[0]! + t * d[0]!; out.point[1] = 0; out.point[2] = o[2]! + t * d[2]!; out.normal[0] = 0; out.normal[1] = 1; out.normal[2] = 0; out.distance = t; return true; } };
const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
for (const [label, rig] of [['19', createRigInfo(HUMANOID)], ['21', createRigInfo(createHumanoid({ spineSegments: 4 }))]] as const) {
  const src = builtinLibrary(rig).find((s) => s.name === (process.env.CLIP ?? 'prone'))!;
  const smp = createGetUpSample(rig); src.sample(0, smp);
  const yaw = 0.3, ox = 0.5, oz = 0.5;
  const q = Float64Array.of(0, Math.sin(yaw / 2), 0, Math.cos(yaw / 2)), r = smp.rootRotation;
  const rot = Float64Array.of(
    q[3]! * r[0]! + q[0]! * r[3]! + q[1]! * r[2]! - q[2]! * r[1]!, q[3]! * r[1]! - q[0]! * r[2]! + q[1]! * r[3]! + q[2]! * r[0]!,
    q[3]! * r[2]! + q[0]! * r[1]! - q[1]! * r[0]! + q[2]! * r[3]!, q[3]! * r[3]! - q[0]! * r[0]! - q[1]! * r[1]! - q[2]! * r[2]!);
  const p = smp.rootPosition, c = Math.cos(yaw), s = Math.sin(yaw);
  const pos = Float64Array.of(ox + c * p[0]! + s * p[2]!, p[1]!, oz - s * p[0]! + c * p[2]!);
  const st7 = new Float64Array(7 * rig.partCount); forwardKinematics(rig, smp.pose, pos, rot, st7, 7);
  const st = new Float32Array(STATE_STRIDE * rig.partCount);
  for (let i = 0; i < rig.partCount; i++) for (let k = 0; k < 7; k++) st[STATE_STRIDE * i + k] = st7[7 * i + k]!;
  const player = new GetUpPlayer(rig, FLAT as never); const pl = player.placement;
  pl.source = src; pl.yaw = yaw; pl.ox = ox; pl.oz = oz; pl.groundY = 0;
  for (let k = 0; k < Number(process.env.WARM ?? 8); k++) { player.begin(st); while (player.step(1 / 60)); }
  const res: number[] = [];
  // total_allocated_bytes moves in chunks (a no-op loop of 4000 iterations reads 0.1-1.2 MB): measure windows of many plays
  const W = Number(process.env.WIN ?? 10);
  for (let k = 0; k < Number(process.env.PLAYS ?? 7); k++) {
    const a = heap(); let n = 0;
    for (let w = 0; w < W; w++) { player.begin(st); while (player.step(1 / 60)) n++; }
    res.push((heap() - a) / n);
  }
  const srt = [...res].sort((x, y) => x - y);
  console.log(label, 'parts, B/step per window of', W, 'plays:', res.map((x) => x.toFixed(0)).join(' '), 'median', srt[srt.length >> 1]!.toFixed(0), 'max', srt[srt.length - 1]!.toFixed(0));
  if (process.env.PROFILE && label === '19') {
    const { Session } = await import('node:inspector/promises');
    const se = new Session(); se.connect();
    await se.post('HeapProfiler.startSampling', { samplingInterval: 32, includeObjectsCollectedByMajorGC: true, includeObjectsCollectedByMinorGC: true } as never);
    let steps = 0;
    for (let k = 0; k < 40; k++) { player.begin(st); while (player.step(1 / 60)) steps++; }
    const pr = (await se.post('HeapProfiler.stopSampling')) as { profile: { head: Node } };
    interface Node { callFrame: { functionName: string; url: string; lineNumber: number }; selfSize: number; children: Node[] }
    const tot = new Map<string, number>();
    const walk = (n: Node): void => { if (n.selfSize) { const key = `${n.callFrame.functionName} ${n.callFrame.url.split('/').slice(-2).join('/')}:${n.callFrame.lineNumber + 1}`; tot.set(key, (tot.get(key) ?? 0) + n.selfSize); } n.children.forEach(walk); };
    walk(pr.profile.head);
    for (const [key, v] of [...tot].sort((a, b) => b[1] - a[1]).slice(0, 25)) console.log((v / steps).toFixed(1), key);
  }
}
