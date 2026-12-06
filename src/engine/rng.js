// Seeded pseudo random numbers (mulberry32) so every run is reproducible
// and can be replayed bit for bit by the Python reference model.

export function mulberry32(seed) {
  let a = seed >>> 0;
  return function next() {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

// Standard normal sample by Box-Muller, consuming two uniforms per call.
export function gaussian(next) {
  const u1 = 1 - next(); // (0, 1]
  const u2 = next();
  return Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
}
