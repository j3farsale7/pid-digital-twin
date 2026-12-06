// Small dense linear algebra helpers for the plant models.
// Matrices are arrays of rows (number[][]); vectors are number[].

export function zeros(r, c) {
  return Array.from({ length: r }, () => new Array(c).fill(0));
}

export function eye(n) {
  const m = zeros(n, n);
  for (let i = 0; i < n; i++) m[i][i] = 1;
  return m;
}

export function matmul(a, b) {
  const r = a.length, k = b.length, c = b[0].length;
  const out = zeros(r, c);
  for (let i = 0; i < r; i++) {
    for (let p = 0; p < k; p++) {
      const aip = a[i][p];
      if (aip === 0) continue;
      for (let j = 0; j < c; j++) out[i][j] += aip * b[p][j];
    }
  }
  return out;
}

export function matvec(a, x) {
  return a.map(row => row.reduce((s, v, j) => s + v * x[j], 0));
}

export function add(a, b, sb = 1) {
  return a.map((row, i) => row.map((v, j) => v + sb * b[i][j]));
}

export function scale(a, s) {
  return a.map(row => row.map(v => v * s));
}

export function norm1(a) {
  let best = 0;
  for (let j = 0; j < a[0].length; j++) {
    let s = 0;
    for (let i = 0; i < a.length; i++) s += Math.abs(a[i][j]);
    if (s > best) best = s;
  }
  return best;
}

// Solve A X = B (B may have several columns) with partial pivoting.
export function solve(a, b) {
  const n = a.length, m = b[0].length;
  const A = a.map(r => r.slice());
  const B = b.map(r => r.slice());
  for (let col = 0; col < n; col++) {
    let piv = col;
    for (let i = col + 1; i < n; i++) if (Math.abs(A[i][col]) > Math.abs(A[piv][col])) piv = i;
    if (A[piv][col] === 0) throw new Error('singular matrix');
    [A[col], A[piv]] = [A[piv], A[col]];
    [B[col], B[piv]] = [B[piv], B[col]];
    for (let i = col + 1; i < n; i++) {
      const f = A[i][col] / A[col][col];
      if (f === 0) continue;
      for (let j = col; j < n; j++) A[i][j] -= f * A[col][j];
      for (let j = 0; j < m; j++) B[i][j] -= f * B[col][j];
    }
  }
  const X = zeros(n, m);
  for (let i = n - 1; i >= 0; i--) {
    for (let j = 0; j < m; j++) {
      let s = B[i][j];
      for (let k = i + 1; k < n; k++) s -= A[i][k] * X[k][j];
      X[i][j] = s / A[i][i];
    }
  }
  return X;
}

// Matrix exponential by scaling and squaring with a [6/6] Pade approximant.
export function expm(a) {
  const n = a.length;
  const nrm = norm1(a);
  const s = nrm > 0.5 ? Math.max(0, Math.ceil(Math.log2(nrm / 0.5))) : 0;
  const A = scale(a, 1 / 2 ** s);
  const c = [1];
  const q = 6;
  for (let k = 1; k <= q; k++) c.push(c[k - 1] * (q - k + 1) / (k * (2 * q - k + 1)));
  let X = eye(n);
  let N = eye(n);
  let D = eye(n);
  for (let k = 1; k <= q; k++) {
    X = matmul(A, X);
    N = add(N, scale(X, c[k]));
    D = add(D, scale(X, (k % 2 ? -1 : 1) * c[k]));
  }
  let E = solve(D, N);
  for (let k = 0; k < s; k++) E = matmul(E, E);
  return E;
}

// Least squares min ||Phi theta - y|| via Householder QR.
export function lstsq(phi, y, rcond = 1e-10) {
  const m = phi.length, n = phi[0].length;
  const colNorm = j => Math.sqrt(phi.reduce((s, r) => s + r[j] * r[j], 0));
  const scaleRef = Math.max(...Array.from({ length: n }, (_, j) => colNorm(j)));
  const R = phi.map(r => r.slice());
  const b = y.slice();
  for (let k = 0; k < n; k++) {
    let nrm = 0;
    for (let i = k; i < m; i++) nrm += R[i][k] * R[i][k];
    nrm = Math.sqrt(nrm);
    if (nrm <= rcond * scaleRef) throw new Error('rank deficient regressor');
    const alpha = R[k][k] > 0 ? -nrm : nrm;
    const v = new Array(m).fill(0);
    for (let i = k; i < m; i++) v[i] = R[i][k];
    v[k] -= alpha;
    let vv = 0;
    for (let i = k; i < m; i++) vv += v[i] * v[i];
    if (vv === 0) continue;
    for (let j = k; j < n; j++) {
      let d = 0;
      for (let i = k; i < m; i++) d += v[i] * R[i][j];
      const f = (2 * d) / vv;
      for (let i = k; i < m; i++) R[i][j] -= f * v[i];
    }
    let d = 0;
    for (let i = k; i < m; i++) d += v[i] * b[i];
    const f = (2 * d) / vv;
    for (let i = k; i < m; i++) b[i] -= f * v[i];
  }
  const theta = new Array(n).fill(0);
  for (let i = n - 1; i >= 0; i--) {
    let s = b[i];
    for (let j = i + 1; j < n; j++) s -= R[i][j] * theta[j];
    theta[i] = s / R[i][i];
  }
  return theta;
}

// Complex helpers: numbers as [re, im].
export const cx = {
  add: (a, b) => [a[0] + b[0], a[1] + b[1]],
  sub: (a, b) => [a[0] - b[0], a[1] - b[1]],
  mul: (a, b) => [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]],
  div: (a, b) => {
    const d = b[0] * b[0] + b[1] * b[1];
    return [(a[0] * b[0] + a[1] * b[1]) / d, (a[1] * b[0] - a[0] * b[1]) / d];
  },
  abs: a => Math.hypot(a[0], a[1]),
  arg: a => Math.atan2(a[1], a[0]),
  expj: w => [Math.cos(w), Math.sin(w)],
};

// Solve (z I - A) x = b for complex z, real A and b. Returns complex vector.
export function resolventApply(z, A, b) {
  const n = A.length;
  const M = A.map((row, i) => row.map((v, j) => [(i === j ? z[0] : 0) - v, (i === j ? z[1] : 0)]));
  const r = b.map(v => [v, 0]);
  for (let col = 0; col < n; col++) {
    let piv = col;
    for (let i = col + 1; i < n; i++) if (cx.abs(M[i][col]) > cx.abs(M[piv][col])) piv = i;
    [M[col], M[piv]] = [M[piv], M[col]];
    [r[col], r[piv]] = [r[piv], r[col]];
    for (let i = col + 1; i < n; i++) {
      const f = cx.div(M[i][col], M[col][col]);
      for (let j = col; j < n; j++) M[i][j] = cx.sub(M[i][j], cx.mul(f, M[col][j]));
      r[i] = cx.sub(r[i], cx.mul(f, r[col]));
    }
  }
  const x = new Array(n);
  for (let i = n - 1; i >= 0; i--) {
    let s = r[i];
    for (let k = i + 1; k < n; k++) s = cx.sub(s, cx.mul(M[i][k], x[k]));
    x[i] = cx.div(s, M[i][i]);
  }
  return x;
}
