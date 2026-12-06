// Runs the JavaScript engine on a batch of test cases and writes every
// result as JSON, so the Python reference model can compare them.
// Usage: node verify/run_cases.mjs cases.json results.json [engineDir]
import { readFileSync, writeFileSync } from 'node:fs';
import { pathToFileURL } from 'node:url';
import path from 'node:path';

const [, , inFile, outFile, engineDir = 'src/engine'] = process.argv;
const E = await import(pathToFileURL(path.resolve(engineDir, 'index.js')).href);
const cases = JSON.parse(readFileSync(inFile, 'utf8'));
const arr = a => Array.from(a);
const num = v => (Number.isFinite(v) ? v : (Number.isNaN(v) ? 'NaN' : (v > 0 ? 'Infinity' : '-Infinity')));
const clean = o => Object.fromEntries(Object.entries(o).map(([k, v]) => [k, num(v)]));

const results = cases.map(c => {
  const cfg = c.cfg;
  const run = E.simulate(cfg);
  const twin = E.makeTwin(cfg);
  const spec = twin.spec();
  const out = {
    id: c.id,
    trace: { y: arr(run.y), ym: arr(run.ym), u: arr(run.u), yTwin: arr(run.yTwin) },
    Ad: spec.Ad, Bd: spec.Bd, Ed: spec.Ed,
  };
  if (cfg.observer && cfg.observer.enabled) out.L = E.kalmanGain(spec, cfg.observer.q, cfg.observer.r).L;
  const m = c.metrics;
  out.metrics = clean(E.stepMetrics(run.t, run.y, run.u, m));
  const fa = E.loopAnalysis(spec, { ...E.PID_DEFAULTS, ...cfg.pid }, cfg.Ts);
  out.margins = clean({ gm: fa.gm, wpc: fa.wpc, pm: fa.pm, wgc: fa.wgc, ms: fa.ms });
  if (c.relay) {
    const rel = E.relayExperiment({ ...cfg, plantMode: 'linear' }, spec, c.relay);
    out.relay = { ...clean({ Ku: rel.Ku, Tu: rel.Tu, a: rel.a, r: rel.r, h: rel.h }), ok: rel.ok, y: arr(rel.y), t: arr(rel.t) };
  }
  if (c.arx) {
    const id = E.identify(cfg, spec, { ...c.arx, N: 600 });
    out.arx = { ok: id.ok, theta: id.ok ? [...id.model.a, ...id.model.b, id.model.c] : [], u: arr(id.u), y: arr(id.y), fit: id.ok ? num(id.fit) : 'NaN', u0: id.u0, amp: id.amp };
    out.prbs = arr(E.prbs(200, c.arx.hold));
  }
  return out;
});
writeFileSync(outFile, JSON.stringify(results));
