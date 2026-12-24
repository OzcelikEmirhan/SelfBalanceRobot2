// Finds the outlines of dark shapes in a greyscale image. Same result as js-aruco's
// adaptiveThreshold + findContours (Suzuki border following), but it works in reused typed arrays and
// never builds a point list for the thousands of tiny outlines in a cluttered room, so a full-HD image
// costs about what 720p did.

// Neighbours clockwise from east, as [dx, dy]; repeated so an index may run past 7.
const DX = [1, 1, 0, -1, -1, -1, 0, 1], DY = [0, -1, -1, -1, 0, 1, 1, 1];

export function createOutlineFinder() {
  let size = 0, grey = new Uint8ClampedArray(0), sums = null, mask = null;
  const xs = new Int16Array(1 << 16), ys = new Int16Array(1 << 16); // one outline
  const image = { width: 0, height: 0, data: null };

  function reserve(width, height) {
    size = width * height;
    if (grey.length < size) grey = new Uint8ClampedArray(size);
    if (!mask || mask.length < (width + 2) * (height + 2)) { mask = new Int32Array((width + 2) * (height + 2)); sums = new Uint32Array(mask.length); }
    image.width = width; image.height = height; image.data = grey;
  }

  return {
    /** RGBA → greyscale of the given part of the image, kept until the next call. */
    grey(source, { x: x0, y: y0, width, height }) {
      reserve(width, height);
      const { data } = source;
      for (let y = 0, j = 0; y < height; y++) for (let x = 0, i = ((y0 + y) * source.width + x0) * 4; x < width; x++, i += 4, j++) grey[j] = (data[i] * 77 + data[i + 1] * 150 + data[i + 2] * 29 + 128) >> 8;
      sums.fill(0, 0, width + 1);
      for (let y = 0, i = 0, s = width + 2; y < height; y++, s++) {
        let row = 0;
        sums[s - 1] = 0;
        for (let x = 0; x < width; x++, i++, s++) { row += grey[i]; sums[s] = sums[s - width - 1] + row; }
      }
      return image;
    },

    /**
     * Outlines at least minLength pixels long. A pixel is dark when it is `offset` below the mean of
     * the (2 radius + 1)² square around it.
     */
    outlines(radius, offset, minLength) {
      const { width, height } = image, stride = width + 2, W = width + 1, found = [];
      mask.fill(0, 0, stride * (height + 2));
      for (let y = 0; y < height; y++) {
        const top = Math.max(0, y - radius) * W, bottom = Math.min(height, y + radius + 1) * W, rows = (bottom - top) / W;
        for (let x = 0, i = y * width, m = (y + 1) * stride + 1; x < width; x++, i++, m++) {
          const left = x > radius ? x - radius : 0, right = x + radius + 1 < width ? x + radius + 1 : width;
          const sum = sums[bottom + right] - sums[bottom + left] - sums[top + right] + sums[top + left];
          if ((grey[i] + offset) * rows * (right - left) <= sum) mask[m] = 1;
        }
      }
      const delta = DX.map((dx, k) => dx + DY[k] * stride);
      let label = 1;
      for (let y = 0, pos = stride + 1; y < height; y++, pos += 2) for (let x = 0; x < width; x++, pos++) {
        const v = mask[pos];
        if (v === 0) continue;
        const outer = v === 1 && mask[pos - 1] === 0;
        if (!outer && !(v >= 1 && mask[pos + 1] === 0)) continue;
        label++;
        const from = outer ? 4 : 0;
        let s = from, first;
        do { s = (s - 1) & 7; first = pos + delta[s]; } while (mask[first] === 0 && s !== from);
        if (s === from) { mask[pos] = -label; continue; } // a single pixel
        let at = pos, px = x, py = y, n = 0;
        for (;;) {
          const end = s;
          let next;
          do { s++; next = at + delta[s & 7]; } while (mask[next] === 0);
          s &= 7;
          if (((s - 1) >>> 0) < end) mask[at] = -label; else if (mask[at] === 1) mask[at] = label;
          if (n < xs.length) { xs[n] = px; ys[n] = py; }
          n++;
          px += DX[s]; py += DY[s];
          if (next === pos && at === first) break;
          at = next;
          s = (s + 4) & 7;
        }
        if (n < minLength || n > xs.length) continue;
        const points = new Array(n);
        for (let k = 0; k < n; k++) points[k] = { x: xs[k], y: ys[k] };
        found.push(points);
      }
      return found;
    },
  };
}
