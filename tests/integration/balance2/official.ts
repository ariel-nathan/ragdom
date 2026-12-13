/**
 * Runs the OFFICIAL phase 2 scenarios (src/harness/scenarios/phase2) with bodyBalanceB in
 * place of bodyBalance, judged by the independent judge. The substitution wraps
 * `world.spawnCharacter` so that the scenario's `behaviours.start(bodyBalance, params)`
 * starts bodyBalanceB with the same params (the scenario code itself is untouched).
 * Used by the integration tests and scripts/balance2-report.ts until the harness switch
 * (`--balance B` / BALANCE_IMPL=B) is available.
 */
import { ALL_SCENARIOS, runScenario } from '../../../src/harness/index.js';
import type { Check, Scenario } from '../../../src/harness/index.js';
import { analyse } from '../../../src/harness/scenarios/phase2/index.js';
import type { RunAnalysis } from '../../../src/harness/scenarios/phase2/judge.js';
import { createWorld } from '../../../src/world/index.js';
import { createJoltBackend } from '../../../src/backend/jolt/index.js';
import type { Character, World } from '../../../src/world/types.js';
import type { BehaviourDef } from '../../../src/behaviours/types.js';
import { bodyBalanceB, type BalanceBController } from '../../../src/behaviours/library/balance2/index.js';
import { armsCounterbalance } from '../../../src/behaviours/library/armsCounterbalance.js';

export interface OfficialOptions {
  /** Extra params merged into the scenario's balance params. */
  readonly params?: Readonly<Record<string, number | boolean | string>>;
  /** Also start armsCounterbalance (priority 10). */
  readonly arms?: boolean;
  /** Called every step after world.step with the character and controller (for traces). */
  readonly onStep?: (c: Character, ctrl: BalanceBController | null, world: World) => void;
  readonly keepRecording?: boolean;
}

export interface OfficialResult {
  readonly scenario: string;
  readonly seed: number;
  readonly pass: boolean;
  readonly checks: readonly Check[];
  readonly analysis?: RunAnalysis;
  readonly meta?: Readonly<Record<string, number | string | boolean>>;
  /** Assist statistics from character.assistStats: peaks / means of net force (N) and net torque (N·m), and of the torque magnitude sum. */
  readonly assist: { netForcePeak: number; netForceMean: number; netTorquePeak: number; netTorqueMean: number; torqueSumMean: number };
  /** Saturation fraction of leg joints (any axis ≥ 98 %) over the run, from readJointTorques. */
  readonly legSaturation: number;
  /** The recording (only when requested with keepRecording). */
  readonly recording?: import('../../../src/harness/index.js').Recording;
}

const byName = new Map(ALL_SCENARIOS.map((s) => [s.name, s]));

export function officialNames(tag = 'phase2'): string[] {
  return ALL_SCENARIOS.filter((s) => s.tags.includes(tag)).map((s) => s.name);
}

export function substituted(base: Scenario, opts: OfficialOptions, holder: { ctrl: BalanceBController | null; ch: Character | null }): Scenario {
  return {
    ...base,
    async setup(world: World) {
      const orig = world.spawnCharacter.bind(world);
      (world as { spawnCharacter: World['spawnCharacter'] }).spawnCharacter = (o) => {
        const c = orig(o);
        const stack = c.behaviours;
        const start = stack.start.bind(stack);
        (stack as { start: typeof stack.start }).start = ((def: BehaviourDef<object>, params?: object, lo?: object) => {
          if (def.id === 'bodyBalance' || def.id === 'bodyBalanceB') {
            const wrapped = {
              ...bodyBalanceB,
              create(p: Parameters<typeof bodyBalanceB.create>[0], rig: Parameters<typeof bodyBalanceB.create>[1]) {
                holder.ctrl = bodyBalanceB.create(p, rig) as BalanceBController;
                return holder.ctrl;
              },
            } as unknown as BehaviourDef<object>;
            const h = start(wrapped, { ...(params ?? {}), ...(opts.params ?? {}) }, lo);
            if (opts.arms) start(armsCounterbalance as unknown as BehaviourDef<object>, {}, { priority: 10 });
            return h;
          }
          return start(def, params, lo);
        }) as typeof stack.start;
        holder.ch = c;
        return c;
      };
      await base.setup(world);
      (world as { spawnCharacter: World['spawnCharacter'] }).spawnCharacter = orig;
    },
    onStep(ctx) {
      base.onStep?.(ctx);
    },
  };
}

export async function runOfficial(name: string, seed: number, opts: OfficialOptions = {}): Promise<OfficialResult> {
  const base = byName.get(name);
  if (!base) throw new Error(`unknown scenario ${name}`);
  const holder: { ctrl: BalanceBController | null; ch: Character | null } = { ctrl: null, ch: null };
  const sc = substituted(base, opts, holder);
  let nfPeak = 0, nfSum = 0, ntPeak = 0, ntSum = 0, tSum = 0, n = 0, sat = 0, satN = 0;
  const jt = new Float32Array(18 * 4);
  let legJ: number[] | null = null;
  const wrapped: Scenario = {
    ...sc,
    onStep(ctx) {
      sc.onStep?.(ctx);
      // statistics of the previous step (assistStats refers to the last applied frame)
      const c = holder.ch;
      if (!c) return;
      const st = c.assistStats;
      if (st) {
        nfPeak = Math.max(nfPeak, st.netForce); nfSum += st.netForce;
        ntPeak = Math.max(ntPeak, st.netTorque); ntSum += st.netTorque; tSum += st.torque; n++;
      }
      if (c.readJointTorques && c.readJointTorques(jt)) {
        legJ ??= c.rig.jointNames.map((nm, j) => (/^(hip|knee|ankle)_/.test(nm) ? j : -1)).filter((j) => j >= 0);
        for (const j of legJ) { if (jt[4 * j + 3]! > 0.5) sat++; satN++; }
      }
      opts.onStep?.(c, holder.ctrl, ctx.world);
    },
  };
  const [r] = await runScenario(wrapped, async (s) => createWorld({ seed: s, ...(process.env.B2POS ? { backend: await createJoltBackend({ positionIterations: Number(process.env.B2POS) } as never) } : {}) }), { seeds: [seed], keepPoses: true, diagnosticsEvery: 1 });
  if (!r) throw new Error('no result');
  let analysis: RunAnalysis | undefined;
  if (r.recording.meta?.p2kind !== undefined) {
    try { analysis = analyse(r.recording); } catch { analysis = undefined; }
  }
  return {
    scenario: r.scenario, seed: r.seed, pass: r.pass, checks: r.checks, analysis, meta: r.recording.meta,
    assist: { netForcePeak: nfPeak, netForceMean: n ? nfSum / n : 0, netTorquePeak: ntPeak, netTorqueMean: n ? ntSum / n : 0, torqueSumMean: n ? tSum / n : 0 },
    legSaturation: satN ? sat / satN : 0,
    recording: opts.keepRecording ? r.recording : undefined,
  };
}
