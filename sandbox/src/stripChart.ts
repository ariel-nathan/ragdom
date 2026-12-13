/**
 * A small live strip chart: a few series over the last N simulated seconds, each drawn in
 * its own vertical range with a distinct colour AND dash pattern, with the current value in the legend.
 */
export interface Series {
  readonly name: string;
  readonly unit: string;
  readonly color: string;
  readonly dash: readonly number[];
  /** Fixed range [lo, hi]; omit to auto-scale over the window. */
  readonly range?: readonly [number, number];
}

const WINDOW = 10; // seconds

export class StripChart {
  private readonly ctx: CanvasRenderingContext2D;
  private t: number[] = [];
  private v: number[][];

  constructor(private readonly canvas: HTMLCanvasElement, readonly series: readonly Series[]) {
    const c = canvas.getContext('2d');
    if (!c) throw new Error('2d canvas not available');
    this.ctx = c;
    this.v = series.map(() => []);
  }

  clear(): void {
    this.t = [];
    this.v = this.series.map(() => []);
  }

  /** Add a sample (simulation time, one value per series). A time going backwards (reset) clears the chart. */
  push(time: number, values: readonly number[]): void {
    if (this.t.length > 0 && time < this.t[this.t.length - 1]!) this.clear();
    this.t.push(time);
    values.forEach((x, i) => this.v[i]!.push(x));
    while (this.t.length > 0 && time - this.t[0]! > WINDOW) {
      this.t.shift();
      for (const a of this.v) a.shift();
    }
  }

  draw(): void {
    const { ctx, canvas } = this;
    const w = canvas.width;
    const h = canvas.height;
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = 'rgba(0,0,0,0.35)';
    ctx.fillRect(0, 0, w, h);
    const legendH = 14 * Math.ceil(this.series.length / 2) + 4;
    const top = legendH + 2;
    const plotH = h - top - 3;
    const n = this.t.length;
    const t1 = n ? this.t[n - 1]! : 0;
    const t0 = t1 - WINDOW;
    ctx.font = '10px ui-monospace, Consolas, monospace';
    this.series.forEach((s, k) => {
      const vals = this.v[k]!;
      let lo = s.range?.[0] ?? Infinity;
      let hi = s.range?.[1] ?? -Infinity;
      if (!s.range) for (const x of vals) if (Number.isFinite(x)) { lo = Math.min(lo, x); hi = Math.max(hi, x); }
      if (!Number.isFinite(lo) || !Number.isFinite(hi) || hi - lo < 1e-9) { lo = (Number.isFinite(lo) ? lo : 0) - 0.5; hi = lo + 1; }
      ctx.strokeStyle = s.color;
      ctx.lineWidth = 1.5;
      ctx.setLineDash([...s.dash]);
      ctx.beginPath();
      let started = false;
      for (let i = 0; i < n; i++) {
        const x = ((this.t[i]! - t0) / WINDOW) * w;
        const y = top + plotH - ((vals[i]! - lo) / (hi - lo)) * plotH;
        if (!Number.isFinite(y)) { started = false; continue; }
        if (!started) { ctx.moveTo(x, y); started = true; } else ctx.lineTo(x, y);
      }
      ctx.stroke();
      // legend
      ctx.setLineDash([...s.dash]);
      const lx = (k % 2) * (w / 2) + 4;
      const ly = 8 + Math.floor(k / 2) * 14;
      ctx.beginPath();
      ctx.moveTo(lx, ly);
      ctx.lineTo(lx + 16, ly);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = '#d5dbe6';
      const cur = n ? vals[n - 1]! : Number.NaN;
      ctx.fillText(`${s.name} ${Number.isFinite(cur) ? cur.toFixed(3) : '-'} ${s.unit}`, lx + 20, ly + 3);
    });
    ctx.setLineDash([]);
  }
}

/** The default live series (Okabe-Ito colours, different dashes). */
export const LIVE_SERIES: readonly Series[] = [
  { name: 'margin', unit: 'm', color: '#56b4e9', dash: [], range: [-0.15, 0.15] },
  { name: 'COM speed', unit: 'm/s', color: '#e69f00', dash: [6, 3], range: [0, 1.5] },
  { name: 'pelvis h', unit: 'm', color: '#009e73', dash: [2, 2], range: [0, 1.2] },
  { name: 'assist F', unit: 'N', color: '#cc79a7', dash: [8, 2, 2, 2] },
];
