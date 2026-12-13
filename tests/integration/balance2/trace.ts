/**
 * Dev CLI: per-step planning trace of official scenarios with bodyBalanceB (capture point vs. planned
 * foothold vs. actual landing).
 *   npx tsx tests/integration/balance2/trace.ts <name-regex> [seeds=1]
 * Lines: LIFT (swing starts: foot, ξ, planning ξ, target, duration), LAND (touchdown: sole, target, error,
 * ξ, stability margin of the sensor frame), events, verdict.
 */
import { officialNames, runOfficial } from './official.js';

const args = process.argv.slice(2);
const re = new RegExp(args[0] ?? 'push-000-30');
const seeds = (args[1] && !args[1].startsWith('--') ? args[1] : '1').split(',').map(Number);
const f = (x: number): string => (Number.isFinite(x) ? x.toFixed(3) : String(x));
for (const name of officialNames().filter((n) => re.test(n))) {
  for (const seed of seeds) {
    let k = 0, prevMode = 0, prevSide = -1, tgtX = 0, tgtZ = 0, liftT = 0, dur0 = 0;
    console.log(`=== ${name} s${seed}`);
    const r = await runOfficial(name, seed, {
      keepRecording: true,
      onStep: (c, ctrl) => {
        k++;
        if (!ctrl) return;
        const d = ctrl.debug, s = c.sensors, t = (k / 60).toFixed(2);
        if (d.mode === 2 && prevMode !== 2) {
          tgtX = d.swingTarget[0]!; tgtZ = d.swingTarget[2]!; liftT = k / 60; dur0 = d.swingDur;
          console.log(`${t} LIFT ${d.swingSide === 0 ? 'L' : 'R'}${d.closing ? ' close' : ''} xi ${f(d.xi[0]!)},${f(d.xi[1]!)} xiP ${f(d.xiP[0]!)},${f(d.xiP[1]!)} tgt ${f(tgtX)},${f(tgtZ)} com ${f(s.com[0]!)},${f(s.com[2]!)} v ${f(s.comVel[0]!)},${f(s.comVel[2]!)} desp ${d.desperation.toFixed(2)} short ${f(d.shortfall)} F ${d.fExt[0]!.toFixed(0)},${d.fExt[1]!.toFixed(0)}`);
        }
        if (d.mode === 1 && prevMode !== 1) console.log(`${t} SHIFT ${d.swingSide === 0 ? 'L' : 'R'}${d.closing ? ' close' : ''}`);
        if (prevMode === 2 && d.mode !== 2) {
          const ft = prevSide === 0 ? s.footL : s.footR;
          const ex = ft.position[0]! - d.swingTarget[0]!, ez = ft.position[2]! - d.swingTarget[2]!;
          const ea = Math.hypot(ft.position[0]! - tgtX, ft.position[2]! - tgtZ);
          console.log(`${t} LAND ${prevSide === 0 ? 'L' : 'R'} at ${f(ft.position[0]!)},${f(ft.position[2]!)} tgt ${f(d.swingTarget[0]!)},${f(d.swingTarget[2]!)} err ${f(Math.hypot(ex, ez))} vsAnn ${f(ea)} xi ${f(d.xi[0]!)},${f(d.xi[1]!)} margin ${f(s.stabilityMargin)} mode ${d.mode} T ${f(dur0)}->${f(d.swingDur)} real ${f(k / 60 - liftT)}`);
        }
        prevMode = d.mode; prevSide = d.swingSide;
      },
    });
    const a = r.analysis, rec = r.recording!;
    for (const e of rec.events) if (/balance/i.test(e.source) && e.type !== 'step' && e.type !== 'footDown') console.log(`${(e.step * rec.dt).toFixed(2)} EVENT ${e.type} ${JSON.stringify(e.data ?? {})}`);
    if (a) for (const st of a.steps) console.log(`  contact ${st.foot} lift ${(st.liftStep * rec.dt).toFixed(2)} down ${(st.downStep * rec.dt).toFixed(2)} ${st.kind} air ${st.airTime.toFixed(2)} clear ${st.peakClearance.toFixed(3)} len ${st.length.toFixed(2)}`);
    const fails = r.checks.filter((c) => !c.pass).map((c) => `${c.name}=${Number.isFinite(c.value) ? +c.value.toFixed(3) : c.value}`);
    console.log(`${r.pass ? 'PASS' : 'FAIL'} ${a?.summary ?? ''}${fails.length ? ' | ' + fails.join('; ') : ''}`);
  }
}
