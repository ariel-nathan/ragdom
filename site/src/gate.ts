/**
 * Compatibility gate of the live demo, run before anything heavy is fetched.
 *
 *  - none: the demo cannot run here (no WebAssembly, no WebGL2, or a very small device). The page shows the recording.
 *  - tap:  it can run, but should not start on its own: touch / mobile, few cores or little memory, data saver,
 *          a software WebGL renderer, or reduced motion. The visitor starts it.
 *  - auto: a desktop-class device: the demo loads right away.
 *
 * `?demo=auto|tap|off` overrides the verdict (testing).
 */
export type Verdict = 'auto' | 'tap' | 'none';

export interface GateResult {
  readonly verdict: Verdict;
  /** Why the verdict is not 'auto', in words for the visitor. */
  readonly reasons: string[];
  readonly coarse: boolean;
}

/** The smallest valid module: magic + version. */
const WASM_HEADER = new Uint8Array([0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00]);

function hasWasm(): boolean {
  try {
    return typeof WebAssembly === 'object' && typeof WebAssembly.instantiate === 'function' && WebAssembly.validate(WASM_HEADER);
  } catch {
    return false;
  }
}

/** 'ok', 'slow' (a software renderer or a major performance caveat) or 'none'. */
function webgl2(): 'ok' | 'slow' | 'none' {
  try {
    const c = document.createElement('canvas');
    const strict = c.getContext('webgl2', { failIfMajorPerformanceCaveat: true }) as WebGL2RenderingContext | null;
    if (strict) {
      let slow = false;
      // Firefox reports a sanitised renderer through RENDERER and warns on the debug extension; others need it
      const firefox = 'mozInnerScreenX' in window;
      const dbg = firefox ? null : strict.getExtension('WEBGL_debug_renderer_info');
      const r = String(strict.getParameter(dbg ? dbg.UNMASKED_RENDERER_WEBGL : strict.RENDERER) ?? '').toLowerCase();
      slow = /swiftshader|llvmpipe|software|basic render/.test(r);
      strict.getExtension('WEBGL_lose_context')?.loseContext();
      return slow ? 'slow' : 'ok';
    }
    const c2 = document.createElement('canvas');
    const loose = c2.getContext('webgl2') as WebGL2RenderingContext | null;
    if (loose) { loose.getExtension('WEBGL_lose_context')?.loseContext(); return 'slow'; }
    return 'none';
  } catch {
    return 'none';
  }
}

export function assess(): GateResult {
  const reasons: string[] = [];
  const nav = navigator as Navigator & { deviceMemory?: number; connection?: { saveData?: boolean }; userAgentData?: { mobile?: boolean } };
  const coarse = matchMedia('(pointer: coarse)').matches && !matchMedia('(any-pointer: fine)').matches;
  const override = new URLSearchParams(location.search).get('demo');

  if (!hasWasm()) return { verdict: 'none', reasons: ['this browser has no WebAssembly'], coarse };
  const gl = webgl2();
  if (gl === 'none') return { verdict: 'none', reasons: ['this browser has no WebGL2'], coarse };
  const cores = nav.hardwareConcurrency;
  const mem = nav.deviceMemory;
  if (override !== 'auto' && override !== 'tap') {
    if (typeof cores === 'number' && cores > 0 && cores < 2) return { verdict: 'none', reasons: ['a single-core processor'], coarse };
    if (typeof mem === 'number' && mem > 0 && mem < 1) return { verdict: 'none', reasons: ['less than 1 GB of memory'], coarse };
  }

  if (gl === 'slow') reasons.push('WebGL here looks software-rendered');
  if (typeof cores === 'number' && cores > 0 && cores < 4) reasons.push(`${cores} processor cores`);
  if (typeof mem === 'number' && mem > 0 && mem < 4) reasons.push(`about ${mem} GB of memory`);
  if (coarse || nav.userAgentData?.mobile) reasons.push('a touch device');
  if (nav.connection?.saveData) reasons.push('data saver is on');
  if (matchMedia('(prefers-reduced-motion: reduce)').matches) reasons.push('reduced motion is on');

  let verdict: Verdict = reasons.length ? 'tap' : 'auto';
  if (override === 'auto' || override === 'tap') verdict = override;
  if (override === 'off') verdict = 'none';
  return { verdict, reasons: override === 'off' ? ['the demo is switched off by the address (?demo=off)'] : reasons, coarse };
}
