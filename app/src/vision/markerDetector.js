import aruco from 'js-aruco';
import { refineCorners } from './cornerRefine.js';
import { createOutlineFinder } from './outlines.js';
import { createMarkerFollower, squareToQuad } from './markerFollower.js';
import dictionary from './aruco6x6_250.json' with { type: 'json' };
import dictionary5 from './aruco5x5_100.json' with { type: 'json' };
const { CV } = aruco;

// Codewords as strings of payload bits, row by row, 1 = white.
// OpenCV DICT_6X6_250 (first 250 entries of DICT_6X6_1000_BYTES) and DICT_5X5_100.
// Source: https://github.com/opencv/opencv/blob/4.x/modules/objdetect/src/aruco/predefined_dictionaries.hpp
// OpenCV is licensed under Apache-2.0: https://opencv.org/license/
// Only exact codes are accepted; there is no error correction.
const codes = dictionary.map((bytes) => bytes.map((byte, i) => byte.toString(2).padStart(i === 4 ? 4 : 8, '0')).join(''));
const codes5 = dictionary5.map((bytes) => bytes.map((byte, i) => byte.toString(2).padStart(i === 3 ? 1 : 8, '0')).join(''));
// Original ArUco: each of the 5 rows is one of these words and carries two bits of the ID.
const LEGACY_ROWS = ['10000', '10111', '01001', '01110'];
const legacyCodes = Array.from({ length: 1024 }, (_, id) => [8, 6, 4, 2, 0].map((shift) => LEGACY_ROWS[(id >> shift) & 3]).join(''));

const lookup = (list) => new Map(list.map((code, id) => [code, id]));
const FAMILIES = {
  '6x6_250': { size: 6, codes, ids: lookup(codes) },
  '5x5_100': { size: 5, codes: codes5, ids: lookup(codes5) },
  legacy: { size: 5, codes: legacyCodes, ids: lookup(legacyCodes) },
};

const MIN_SIDE = 6; // px of the shortest edge between coarse corners, which a slanted view foreshortens
const MIN_CONTRAST = 25; // grey levels between the black border and the paper around it
const MIN_MARGIN = 0.12; // every cell must differ from the black/white midpoint by this share of the contrast
// Neighbourhood radii for finding dark shapes, as shares of the image's long side. The small one
// separates small markers from their surroundings; the large one bridges blur.
const RADII = [0.0016, 0.004];

/** Grey level at continuous image coordinates (pixel i covers [i, i + 1)), clamped to the image. */
function greyAt({ width, height, data }, x, y) {
  const px = Math.min(width - 1.001, Math.max(0, x - 0.5)), py = Math.min(height - 1.001, Math.max(0, y - 0.5));
  const x0 = Math.floor(px), y0 = Math.floor(py), fx = px - x0, fy = py - y0, i = y0 * width + x0;
  return (data[i] * (1 - fx) + data[i + 1] * fx) * (1 - fy) + (data[i + width] * (1 - fx) + data[i + width + 1] * fx) * fy;
}

/**
 * Reads the marker inside four corners: { id, turns, margin } or null. Each cell is measured in the
 * image itself, near its centre, and compared with this marker's own black border and white margin,
 * so small, unevenly lit or slightly blurred markers can still be read.
 */
function readMarker(grey, corners, { size, ids }) {
  const cells = size + 2, at = squareToQuad(corners);
  const cell = (row, col) => {
    let sum = 0;
    for (const dv of [-0.2, 0, 0.2]) for (const du of [-0.2, 0, 0.2]) { const p = at((col + 0.5 + du) / cells, (row + 0.5 + dv) / cells); sum += greyAt(grey, p.x, p.y); }
    return sum / 9;
  };
  let black = 0, blackest = 0, white = 0;
  const border = [];
  for (let k = 0; k < cells - 1; k++) border.push(cell(0, k), cell(k, cells - 1), cell(cells - 1, cells - 1 - k), cell(cells - 1 - k, 0));
  for (const v of border) { black += v / border.length; blackest = Math.max(blackest, v); }
  for (let k = 0; k < cells; k++) white += (cell(-1, k) + cell(k, cells) + cell(cells, k) + cell(k, -1)) / (4 * cells);
  const contrast = white - black, middle = (white + black) / 2;
  if (!(contrast >= MIN_CONTRAST) || blackest > middle - MIN_MARGIN * contrast) return null;
  let margin = (middle - blackest) / contrast;
  let bits = [];
  for (let row = 1; row <= size; row++) for (let col = 1; col <= size; col++) {
    const v = (cell(row, col) - middle) / contrast;
    margin = Math.min(margin, Math.abs(v));
    if (margin < MIN_MARGIN) return null;
    bits.push(v > 0 ? 1 : 0);
  }
  for (let turns = 0; turns < 4; turns++) {
    const id = ids.get(bits.join(''));
    if (id !== undefined) return { id, turns, margin };
    bits = bits.map((_, i) => bits[(size - 1 - (i % size)) * size + Math.floor(i / size)]); // quarter turn clockwise
  }
  return null;
}

/** Moves the corners away from the centre by d pixels per edge (negative: towards it). */
function grow(corners, d) {
  const cx = corners.reduce((s, p) => s + p.x, 0) / 4, cy = corners.reduce((s, p) => s + p.y, 0) / 4;
  return corners.map((p) => { const r = Math.hypot(p.x - cx, p.y - cy) || 1; return { x: p.x + ((p.x - cx) / r) * d * Math.SQRT2, y: p.y + ((p.y - cy) / r) * d * Math.SQRT2 }; });
}

const centre = (q) => ({ x: (q[0].x + q[1].x + q[2].x + q[3].x) / 4, y: (q[0].y + q[1].y + q[2].y + q[3].y) / 4 });
const sideOf = (q) => q.reduce((s, p, i) => s + Math.hypot(q[(i + 1) % 4].x - p.x, q[(i + 1) % 4].y - p.y), 0) / 4;

const FULL_EVERY = 10; // while tracking, still search the whole image this often
const LOST_AFTER_S = 1.5; // a followed marker is looked for this long after it was last seen
const UNREAD_LIMIT_S = 15; // and followed this long without its ID being read (1 m takes about 8 s)

/**
 * detect(image: RGBA) → [{ id, corners }], corners clockwise from the marker's top left in continuous
 * pixel coordinates. Corners are located to a fraction of a pixel (see cornerRefine.js) because they
 * become metric distances.
 *
 * wanted: the IDs that matter. Once all of them have been seen, only the surroundings of the last
 * detections are searched, which is what makes full-HD video affordable on a phone. If one of them is
 * not found there, the same image is searched completely, so tracking never costs a detection.
 *
 * follow: an ID that moves. Once read, it is also found while motion blur hides its ID (see
 * markerFollower.js); such a detection has blurred: true. That needs t, the time of the image in seconds.
 */
export function createMarkerDetector(family = '5x5_100', { wanted = [], follow } = {}) {
  const dictionaryOf = FAMILIES[family];
  if (!dictionaryOf) throw new Error(`Unsupported marker family: ${family}`);
  const finder = createOutlineFinder();
  const complete = (markers) => wanted.length > 0 && wanted.every((id) => markers.some((m) => m.id === id));
  const follower = follow === undefined ? null : createMarkerFollower(markerBits(family, follow));
  let last = [], sinceFull = 0, track = null; // track: { corners, side, velocity, t, readAt } of the followed marker

  function search(image, region, found) {
    const grey = finder.grey(image, region), long = Math.max(image.width, image.height);
    for (const share of RADII) {
      if (share !== RADII[0] && complete(found)) break;
      for (const outline of finder.outlines(Math.max(2, Math.round(long * share)), 7, MIN_SIDE * 3)) {
        const poly = CV.approxPolyDP(outline, outline.length * 0.05);
        if (poly.length !== 4 || !CV.isContourConvex(poly) || CV.minEdgeLength(poly) < MIN_SIDE) continue;
        const [a, b, , d] = poly;
        if ((b.x - a.x) * (d.y - a.y) - (b.y - a.y) * (d.x - a.x) < 0) poly.reverse();
        // Outlines run through pixel centres of the dark shape: half a pixel inside its edge.
        const coarse = grow(poly.map((p) => ({ x: p.x + 0.5, y: p.y + 0.5 })), 0.5);
        const corners = refineCorners(grey, coarse), read = readMarker(grey, corners, dictionaryOf);
        if (!read) continue;
        const placed = corners.map((_, i) => corners[(i + 4 - read.turns) % 4]).map((p) => ({ x: p.x + region.x, y: p.y + region.y }));
        found.push({ id: read.id, margin: read.margin, middle: centre(placed), side: sideOf(placed), corners: placed });
      }
    }
  }

  /** The surroundings of a detection: far enough for a robot or a hand moving between two images. */
  function around({ corners, side }, { width, height }) {
    const reach = Math.max(side, 30), xs = corners.map((p) => p.x), ys = corners.map((p) => p.y);
    const x = Math.max(0, Math.floor(Math.min(...xs) - reach)), y = Math.max(0, Math.floor(Math.min(...ys) - reach));
    return { x, y, width: Math.min(width, Math.ceil(Math.max(...xs) + reach)) - x, height: Math.min(height, Math.ceil(Math.max(...ys) + reach)) - y };
  }

  const usable = (region) => region.width > 2 * MIN_SIDE && region.height > 2 * MIN_SIDE;

  /** Where the followed marker should be at time t: { corners, side }. */
  function expected(t) {
    const dt = t - track.t;
    return { side: track.side, corners: track.corners.map((p) => ({ x: p.x + track.velocity.x * dt, y: p.y + track.velocity.y * dt })) };
  }

  function followBlurred(image, t) {
    const at = expected(t), reach = track.side * Math.min(2.5, 0.5 + 1.5 * (t - track.t));
    const region = around({ corners: at.corners, side: reach + track.side }, image);
    if (!usable(region)) return null;
    const grey = finder.grey(image, region);
    const hit = follower(grey, at.corners.map((p) => ({ x: p.x - region.x, y: p.y - region.y })), track.velocity, reach, t - track.t);
    if (!hit) return null;
    const corners = hit.corners.map((p) => ({ x: p.x + region.x, y: p.y + region.y }));
    return { id: follow, margin: 0, middle: centre(corners), side: sideOf(corners), corners, blurred: true };
  }

  function updateTrack(marker, t) {
    if (!marker) { if (track && (t - track.t > LOST_AFTER_S || t - track.readAt > UNREAD_LIMIT_S)) track = null; return; }
    const dt = track ? t - track.t : 0, was = track && centre(track.corners);
    const velocity = dt > 0 ? { x: (marker.middle.x - was.x) / dt, y: (marker.middle.y - was.y) / dt } : { x: 0, y: 0 };
    track = { corners: marker.corners, side: marker.side, velocity, t, readAt: marker.blurred ? track.readAt : t };
  }

  return {
    detect(image, t) {
      let found = [];
      const following = follower && Number.isFinite(t);
      const tracking = complete(last) && (++sinceFull < FULL_EVERY || last.some((m) => m.blurred));
      if (tracking) for (const marker of last) {
        const region = around(following && track && marker.id === follow ? expected(t) : marker, image);
        if (usable(region)) search(image, region, found);
      }
      const unread = () => following && track && t > track.t && t - track.readAt <= UNREAD_LIMIT_S && !found.some((m) => m.id === follow);
      const chase = () => { if (unread()) { const hit = followBlurred(image, t); if (hit) found.push(hit); } };
      if (tracking) chase();
      if (!tracking || !complete(found)) {
        found = [];
        sinceFull = 0;
        search(image, { x: 0, y: 0, width: image.width, height: image.height }, found);
        chase();
      }
      // One marker can be read from several nested outlines: keep the clearest reading.
      found.sort((m, n) => n.margin - m.margin);
      last = found.filter((m, i) => !found.slice(0, i).some((n) => n.id === m.id && Math.hypot(n.middle.x - m.middle.x, n.middle.y - m.middle.y) < m.side / 2));
      if (following) updateTrack(last.find((m) => m.id === follow), t);
      return last.map(({ id, corners, blurred }) => ({ id, corners, ...(blurred && { blurred }) }));
    },
  };
}

// Inner payload bits for rendering a marker: rows top-to-bottom, 1 = white cell.
export function markerBits(family, id) {
  const entry = FAMILIES[family];
  if (!entry) throw new Error(`Unsupported marker family: ${family}`);
  const code = entry.codes[id];
  if (!code) throw new Error(`Marker ${id} is not in ${family}.`);
  return Array.from({ length: entry.size }, (_, y) =>
    Array.from({ length: entry.size }, (_, x) => Number(code[y * entry.size + x])));
}
