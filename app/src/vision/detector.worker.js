// Runs ArUco detection off the main thread so rendering and physics keep real time.
import { createMarkerDetector } from './markerDetector.js';

let detector = null, detectorKey = null;
self.onmessage = ({ data }) => {
  const { image, family, wanted, follow, t, seq } = data;
  const key = `${family}:${wanted}:${follow}`;
  if (key !== detectorKey) {
    detector = createMarkerDetector(family, { wanted, follow });
    detectorKey = key;
  }
  const t0 = performance.now();
  const markers = detector.detect(image, t).map((m) => ({ id: m.id, corners: m.corners.map(({ x, y }) => ({ x, y })) }));
  self.postMessage({ markers, ms: performance.now() - t0, t, seq });
};
