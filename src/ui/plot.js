// Minimal canvas line plot with axes, ticks, legend and log x support.
// No dependencies so the page works offline and from any static host.

const DPR = () => window.devicePixelRatio || 1;

function niceTicks(lo, hi, n = 5) {
  if (!(hi > lo)) { hi = lo + 1; }
  const raw = (hi - lo) / n;
  const mag = 10 ** Math.floor(Math.log10(raw));
  const step = [1, 2, 2.5, 5, 10].map(m => m * mag).find(s => s >= raw) || 10 * mag;
  const out = [];
  for (let v = Math.ceil(lo / step) * step; v <= hi + 1e-9 * step; v += step) out.push(Math.abs(v) < 1e-12 * step ? 0 : v);
  return out;
}

export function fmt(v, digits = 3) {
  if (!Number.isFinite(v)) return v > 0 ? 'inf' : (v < 0 ? '-inf' : 'n/a');
  const a = Math.abs(v);
  if (a !== 0 && (a >= 1e5 || a < 1e-3)) return v.toExponential(digits - 1);
  return +v.toPrecision(digits) + '';
}

export class Plot {
  constructor(canvas, opts = {}) {
    this.c = canvas;
    this.ctx = canvas.getContext('2d');
    this.o = { xlabel: '', ylabel: '', logx: false, ylim: null, xlim: null, legend: true, ...opts };
    this.series = [];
    this.hlines = [];
    this.vlines = [];
    this.bands = [];
    new ResizeObserver(() => this.draw()).observe(canvas);
  }

  set(series, extra = {}) {
    this.series = series;
    this.hlines = extra.hlines || [];
    this.vlines = extra.vlines || [];
    this.bands = extra.bands || [];
    if (extra.ylim !== undefined) this.o.ylim = extra.ylim;
    if (extra.xlim !== undefined) this.o.xlim = extra.xlim;
    this.draw();
  }

  draw() {
    const c = this.c, ctx = this.ctx, dpr = DPR();
    const W = c.clientWidth, H = c.clientHeight;
    if (!W || !H) return;
    if (c.width !== Math.round(W * dpr) || c.height !== Math.round(H * dpr)) {
      c.width = Math.round(W * dpr); c.height = Math.round(H * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, W, H);
    const css = getComputedStyle(document.documentElement);
    const fg = css.getPropertyValue('--fg').trim() || '#222';
    const muted = css.getPropertyValue('--muted').trim() || '#888';
    const grid = css.getPropertyValue('--grid').trim() || '#eee';
    const named0 = this.o.legend && this.series.some(s => s.label);
    const L = 58, R = 12, T = named0 ? 24 : 10, B = 34;
    const pw = W - L - R, ph = H - T - B;

    const tx = this.o.logx ? v => Math.log10(v) : v => v;
    let xlo = Infinity, xhi = -Infinity, ylo = Infinity, yhi = -Infinity;
    for (const s of this.series) {
      const n = s.n ?? s.x.length;
      for (let i = 0; i < n; i++) {
        const x = tx(s.x[i]), y = s.y[i];
        if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
        if (x < xlo) xlo = x; if (x > xhi) xhi = x;
        if (y < ylo) ylo = y; if (y > yhi) yhi = y;
      }
    }
    for (const h of this.hlines) { if (h.y < ylo) ylo = h.y; if (h.y > yhi) yhi = h.y; }
    if (this.o.xlim) [xlo, xhi] = this.o.xlim.map(tx);
    if (this.o.ylim) [ylo, yhi] = this.o.ylim;
    else { const pad = (yhi - ylo) * 0.08 || Math.abs(yhi) * 0.1 || 1; ylo -= pad; yhi += pad; }
    if (!Number.isFinite(xlo)) { xlo = 0; xhi = 1; ylo = 0; yhi = 1; }
    if (xhi === xlo) xhi = xlo + 1;
    const X = v => L + ((tx(v) - xlo) / (xhi - xlo)) * pw;
    const Y = v => T + (1 - (v - ylo) / (yhi - ylo)) * ph;

    ctx.font = '11px system-ui, sans-serif';
    ctx.lineWidth = 1;
    ctx.fillStyle = muted;
    ctx.strokeStyle = grid;
    ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    for (const v of niceTicks(ylo, yhi)) {
      const y = Y(v);
      ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(L + pw, y); ctx.stroke();
      ctx.fillText(fmt(v), L - 6, y);
    }
    ctx.textAlign = 'center'; ctx.textBaseline = 'top';
    if (this.o.logx) {
      for (let e = Math.ceil(xlo); e <= Math.floor(xhi); e++) {
        const x = L + ((e - xlo) / (xhi - xlo)) * pw;
        ctx.beginPath(); ctx.moveTo(x, T); ctx.lineTo(x, T + ph); ctx.stroke();
        ctx.fillText(fmt(10 ** e), x, T + ph + 5);
      }
    } else {
      for (const v of niceTicks(xlo, xhi, 6)) {
        const x = X(v);
        ctx.beginPath(); ctx.moveTo(x, T); ctx.lineTo(x, T + ph); ctx.stroke();
        ctx.fillText(fmt(v), x, T + ph + 5);
      }
    }
    ctx.fillText(this.o.xlabel, L + pw / 2, T + ph + 19);
    ctx.save(); ctx.translate(12, T + ph / 2); ctx.rotate(-Math.PI / 2);
    ctx.textBaseline = 'middle'; ctx.fillText(this.o.ylabel, 0, 0); ctx.restore();

    ctx.save();
    ctx.beginPath(); ctx.rect(L, T, pw, ph); ctx.clip();
    for (const b of this.bands) {
      ctx.fillStyle = b.color;
      ctx.fillRect(L, Y(b.y1), pw, Y(b.y0) - Y(b.y1));
    }
    for (const h of this.hlines) {
      ctx.strokeStyle = h.color || muted; ctx.setLineDash(h.dash || [4, 4]);
      ctx.beginPath(); ctx.moveTo(L, Y(h.y)); ctx.lineTo(L + pw, Y(h.y)); ctx.stroke();
    }
    for (const v of this.vlines) {
      ctx.strokeStyle = v.color || muted; ctx.setLineDash(v.dash || [4, 4]);
      ctx.beginPath(); ctx.moveTo(X(v.x), T); ctx.lineTo(X(v.x), T + ph); ctx.stroke();
    }
    ctx.setLineDash([]);
    for (const s of this.series) {
      const n = s.n ?? s.x.length;
      ctx.strokeStyle = s.color; ctx.lineWidth = s.width || 1.6;
      ctx.setLineDash(s.dash || []);
      ctx.globalAlpha = s.alpha ?? 1;
      ctx.beginPath();
      let pen = false;
      const stepEvery = Math.max(1, Math.floor(n / (pw * 2)));
      for (let i = 0; i < n; i += (s.step ? 1 : stepEvery)) {
        const xv = s.x[i], yv = s.y[i];
        if (!Number.isFinite(yv) || (this.o.logx && !(xv > 0))) { pen = false; continue; }
        const px = X(xv), py = Y(yv);
        if (!pen) { ctx.moveTo(px, py); pen = true; } else ctx.lineTo(px, py);
      }
      ctx.stroke();
      ctx.globalAlpha = 1;
    }
    ctx.setLineDash([]);
    ctx.restore();
    ctx.strokeStyle = muted; ctx.strokeRect(L, T, pw, ph);

    if (this.o.legend) {
      const named = this.series.filter(s => s.label);
      ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
      let x = L + 8;
      for (const s of named) {
        ctx.strokeStyle = s.color; ctx.lineWidth = 2; ctx.setLineDash(s.dash || []);
        ctx.beginPath(); ctx.moveTo(x, 11); ctx.lineTo(x + 16, 11); ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = fg; ctx.fillText(s.label, x + 20, 11);
        x += 30 + ctx.measureText(s.label).width;
      }
    }
  }
}
