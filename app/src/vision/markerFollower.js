// Finds a marker that was read a moment ago in an image where motion blur hides its ID.
//
// At 0.15 m/s a 3.3 cm marker moves about one of its own cells while a 1/30 s image is exposed. White
// cells and margin then mix with the black ones and the ID cannot be read, at any camera distance. But the
// marker is known, and so are its last place, shape and speed. So the pattern is compared with the image,
// smeared the same way. Blur is symmetric, so the middle of the best match is the middle of the exposure.
import { LINEAR } from './cornerRefine.js';

const MIN_MATCH = 0.86; // correlation of the image with the smeared pattern, 1 = identical
const MIN_CONTRAST = 6; // linear light, 0–255: standard deviation inside the matched area
const EXPOSURES = [0, 0.012, 0.022, 0.034]; // seconds
const MARGIN = 0.07; // compared area outside the black square, as a share of its side

export function squareToQuad([a, b, c, d]) {
  const sx = a.x - b.x + c.x - d.x, sy = a.y - b.y + c.y - d.y;
  const dx1 = b.x - c.x, dx2 = d.x - c.x, dy1 = b.y - c.y, dy2 = d.y - c.y, det = dx1 * dy2 - dx2 * dy1;
  const g = (sx * dy2 - dx2 * sy) / det, h = (dx1 * sy - sx * dy1) / det;
  const m = [b.x - a.x + g * b.x, d.x - a.x + h * d.x, b.y - a.y + g * b.y, d.y - a.y + h * d.y];
  return (u, v) => { const w = g * u + h * v + 1; return { x: (m[0] * u + m[1] * v + a.x) / w, y: (m[2] * u + m[3] * v + a.y) / w }; };
}

/** The pattern on a fine grid, softened by about a pixel, sampled at marker coordinates (0–1 is the black square). */
function patternOf(bits) {
  const cells = bits.length + 2;
  const value = (u, v) => {
    const col = Math.floor(u * cells), row = Math.floor(v * cells);
    if (u < 0 || v < 0 || col >= cells || row >= cells) return 1;
    return bits[row - 1]?.[col - 1] ? 1 : 0;
  };
  const N = 96, from = -0.75, span = 2.5, soft = 0.018, table = new Float32Array(N * N);
  for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) {
    let sum = 0;
    for (const dv of [-1.5, -0.5, 0.5, 1.5]) for (const du of [-1.5, -0.5, 0.5, 1.5]) sum += value(from + (span * i) / (N - 1) + du * soft, from + (span * j) / (N - 1) + dv * soft);
    table[j * N + i] = sum / 16;
  }
  return (u, v) => {
    const x = Math.min(N - 1.001, Math.max(0, ((u - from) / span) * (N - 1))), y = Math.min(N - 1.001, Math.max(0, ((v - from) / span) * (N - 1)));
    const x0 = Math.floor(x), y0 = Math.floor(y), fx = x - x0, fy = y - y0, i = y0 * N + x0;
    return (table[i] * (1 - fx) + table[i + 1] * fx) * (1 - fy) + (table[i + N] * (1 - fx) + table[i + N + 1] * fx) * fy;
  };
}

/** The pattern at n × n places, smeared along (du, dv) in marker coordinates. */
function smeared(pattern, n, du, dv) {
  const out = new Float32Array(n * n), taps = 9;
  for (let j = 0, k = 0; j < n; j++) for (let i = 0; i < n; i++, k++) {
    const u = -MARGIN + ((1 + 2 * MARGIN) * (i + 0.5)) / n, v = -MARGIN + ((1 + 2 * MARGIN) * (j + 0.5)) / n;
    for (let t = 0; t < taps; t++) { const s = (t + 0.5) / taps - 0.5; out[k] += pattern(u + s * du, v + s * dv) / taps; }
  }
  return out;
}

function sampleQuad(grey, corners, n, out) {
  const { width, height, data } = grey, at = squareToQuad(corners);
  for (let j = 0, k = 0; j < n; j++) for (let i = 0; i < n; i++, k++) {
    const p = at(-MARGIN + ((1 + 2 * MARGIN) * (i + 0.5)) / n, -MARGIN + ((1 + 2 * MARGIN) * (j + 0.5)) / n), x = p.x - 0.5, y = p.y - 0.5;
    if (!(x >= 0 && y >= 0 && x < width - 1 && y < height - 1)) return false;
    const x0 = Math.floor(x), y0 = Math.floor(y), fx = x - x0, fy = y - y0, q = y0 * width + x0;
    out[k] = (LINEAR[data[q]] * (1 - fx) + LINEAR[data[q + 1]] * fx) * (1 - fy) + (LINEAR[data[q + width]] * (1 - fx) + LINEAR[data[q + width + 1]] * fx) * fy;
  }
  return true;
}

function normalise(a) {
  let mean = 0, power = 0;
  for (const v of a) mean += v / a.length;
  for (let i = 0; i < a.length; i++) { a[i] -= mean; power += a[i] * a[i]; }
  const norm = Math.sqrt(power) || 1;
  for (let i = 0; i < a.length; i++) a[i] /= norm;
  return Math.sqrt(power / a.length);
}
const dot = (a, b) => { let s = 0; for (let i = 0; i < a.length; i++) s += a[i] * b[i]; return s; };

/** Solves a small symmetric system by elimination with pivoting; null if singular. */
function solve(A, b) {
  const n = b.length;
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(A[r][c]) > Math.abs(A[p][c])) p = r;
    if (Math.abs(A[p][c]) < 1e-12) return null;
    [A[c], A[p]] = [A[p], A[c]]; [b[c], b[p]] = [b[p], b[c]];
    for (let r = c + 1; r < n; r++) { const f = A[r][c] / A[c][c]; for (let k = c; k < n; k++) A[r][k] -= f * A[c][k]; b[r] -= f * b[c]; }
  }
  for (let r = n - 1; r >= 0; r--) { for (let k = r + 1; k < n; k++) b[r] -= A[r][k] * b[k]; b[r] /= A[r][r]; }
  return b;
}

const shifted = (corners, x, y) => corners.map((p) => ({ x: p.x + x, y: p.y + y }));
const sideOf = (q) => q.reduce((s, p, i) => s + Math.hypot(q[(i + 1) % 4].x - p.x, q[(i + 1) % 4].y - p.y), 0) / 4;

/** follow(grey, corners, velocity, reach, dt) for one marker, given its payload bits. */
export function createMarkerFollower(bits) {
  const pattern = patternOf(bits);

  /** The image motion (px) as marker coordinates, for the smear. */
  const inMarker = ([a, b, , d], x, y) => {
    const ux = b.x - a.x, uy = b.y - a.y, vx = d.x - a.x, vy = d.y - a.y, det = ux * vy - uy * vx;
    return [(x * vy - y * vx) / det, (ux * y - uy * x) / det];
  };

  /** Improves place and shape (affine: 6 numbers) by least squares on the normalised brightness. */
  function refine(grey, start, model, n) {
    const side = sideOf(start), h = 0.5, image = new Float32Array(n * n), moved = new Float32Array(n * n);
    const mx = start.reduce((s, p) => s + p.x / 4, 0), my = start.reduce((s, p) => s + p.y / 4, 0);
    // Moves of the whole quad, then stretches in units of pixels at its edge.
    const apply = (c, q) => c.map((p) => { const x = (p.x - mx) / side, y = (p.y - my) / side; return { x: p.x + q[0] + 2 * (q[2] * x + q[3] * y), y: p.y + q[1] + 2 * (q[4] * x + q[5] * y) }; });
    let corners = start, score = -1;
    for (let step = 0; step < 8; step++) {
      if (!sampleQuad(grey, corners, n, image)) return null;
      const contrast = normalise(image), now = dot(image, model);
      if (now <= score + 1e-5 && step > 0) break;
      score = now;
      const J = [];
      for (let k = 0; k < 6; k++) {
        const q = [0, 0, 0, 0, 0, 0]; q[k] = h;
        if (!sampleQuad(grey, apply(corners, q), n, moved)) return null;
        normalise(moved);
        J.push(moved.map((v, i) => (v - image[i]) / h));
      }
      const A = J.map((a, i) => J.map((b, j) => dot(a, b) + (i === j ? (i < 2 ? 1e-6 : 2e-4) : 0))), rest = model.map((v, i) => v - image[i]);
      const q = solve(A, J.map((a) => dot(a, rest)));
      if (!q || contrast < MIN_CONTRAST) return null;
      const size = Math.max(...q.map(Math.abs)), limit = Math.min(1, (0.12 * side) / size);
      const next = apply(corners, q.map((v) => v * limit));
      if (!sampleQuad(grey, next, n, moved)) return null;
      normalise(moved);
      if (dot(moved, model) <= score) break;
      corners = next;
    }
    return { corners, score };
  }

  /**
   * corners: where the marker is expected after dt seconds at velocity { x, y } (px/s). reach: how far
   * (px) it can be from there. Returns { corners, score } or null.
   */
  return function follow(grey, corners, velocity, reach, dt) {
    const side = sideOf(corners), coarse = 14, step = Math.max(1, side * 0.09), image = new Float32Array(coarse * coarse);
    const smear = (v, seconds, n) => { const m = smeared(pattern, n, ...inMarker(corners, v.x * seconds, v.y * seconds)); normalise(m); return m; };
    const rough = [smear(velocity, 0, coarse), smear(velocity, EXPOSURES.at(-1), coarse)], best = [];
    for (let y = -reach; y <= reach; y += step) for (let x = -reach; x <= reach; x += step) {
      if (Math.hypot(x, y) > reach || !sampleQuad(grey, shifted(corners, x, y), coarse, image)) continue;
      if (normalise(image) < MIN_CONTRAST) continue;
      best.push({ x, y, score: Math.max(dot(image, rough[0]), dot(image, rough[1])) });
    }
    best.sort((a, b) => b.score - a.score);
    const starts = [];
    for (const b of best) { if (starts.length === 3 || b.score < 0.4) break; if (starts.every((s) => Math.hypot(s.x - b.x, s.y - b.y) > side * 0.25)) starts.push(b); }
    const fine = Math.min(22, Math.max(16, Math.round(side * 0.6)));
    let found = null;
    for (const s of starts) {
      // Being ahead of the expected place means it sped up: twice the difference, for a steady acceleration.
      const v = { x: velocity.x + (2 * s.x) / dt, y: velocity.y + (2 * s.y) / dt };
      let from = shifted(corners, s.x, s.y), own = null;
      for (const seconds of Math.hypot(v.x, v.y) * EXPOSURES.at(-1) < side * 0.03 ? [0] : EXPOSURES) {
        const r = refine(grey, from, smear(v, seconds, fine), fine);
        if (!r || (own && r.score <= own.score)) { if (own) break; continue; }
        own = r;
        from = r.corners;
      }
      if (own && (!found || own.score > found.score)) found = own;
      if (found?.score > 0.95) break;
    }
    if (!found || found.score < MIN_MATCH) return null;
    // The camera sees the same marker a moment later: its size and proportions can hardly have changed.
    const ratio = sideOf(found.corners) / side;
    const edges = found.corners.map((p, i) => { const q = found.corners[(i + 1) % 4], a = corners[i], b = corners[(i + 1) % 4]; return Math.hypot(q.x - p.x, q.y - p.y) / Math.hypot(b.x - a.x, b.y - a.y); });
    return ratio > 0.8 && ratio < 1.25 && edges.every((e) => e > 0.7 && e < 1.4) ? found : null;
  };
}
