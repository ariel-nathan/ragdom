/**
 * Which balance implementation the phase 2 suite (and the sandbox) starts:
 *   A = `bodyBalance` (src/behaviours/library/balance), B = `bodyBalanceB` (src/behaviours/library/balance2).
 * Selection order: `setBalanceImpl()` (sandbox panel, tests), else env `BALANCE_IMPL` (CLI `--balance`; worker threads
 * inherit it), else A. The judge never looks at which one runs: it matches behaviour events by /balance/i.
 */
import { bodyBalance } from '../../../behaviours/library/balance/index.js';
import { bodyBalanceB } from '../../../behaviours/library/balance2/index.js';
import type { BehaviourDef } from '../../../behaviours/types.js';

export type BalanceImpl = 'A' | 'B';

type AnyDef = BehaviourDef<Record<string, number | boolean | string>>;

let override: BalanceImpl | undefined;

export function parseBalanceImpl(value: string | undefined | null): BalanceImpl | undefined {
  const v = value?.trim().toUpperCase();
  return v === 'A' || v === 'B' ? v : undefined;
}

export function setBalanceImpl(impl: BalanceImpl | undefined): void {
  override = impl;
}

export function currentBalanceImpl(): BalanceImpl {
  if (override) return override;
  const env = (globalThis as { process?: { env?: Record<string, string | undefined> } }).process?.env;
  return parseBalanceImpl(env?.BALANCE_IMPL) ?? 'A';
}

export function balanceDef(impl: BalanceImpl = currentBalanceImpl()): AnyDef {
  return (impl === 'B' ? bodyBalanceB : bodyBalance) as unknown as AnyDef;
}

/** Does the active balance definition expose a `strength` param? (the weakness family only exists then). */
export function balanceHasStrength(impl: BalanceImpl = currentBalanceImpl()): boolean {
  return 'strength' in (balanceDef(impl).params as Record<string, unknown>);
}
