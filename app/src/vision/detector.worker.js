// Runs ArUco detection off the main thread so rendering and physics keep real time.
import { createMarkerDetector } from './markerDetector.js';

let detector = null, detectorKey = null;
self.onmessage = ({ data }) => {
  const { image, family, wanted, t, seq } = data;
  const key = `${family}:${wanted}`;
  if (key !== detectorKey) {
    detector = createMarkerDetector(family, { wanted });
    detectorKey = key;
  }
  const t0 = performance.now();
  const markers = detector.detect(image).map((m) => ({ id: m.id, corners: m.corners.map(({ x, y }) => ({ x, y })) }));
  self.postMessage({ markers, ms: performance.now() - t0, t, seq });
};
