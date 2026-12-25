import { useCallback, useEffect, useRef, useState } from 'react';
import { createStationCalibrator } from '../vision/stationCalibrator.js';
import { metricScene } from '../vision/metricScene.js';
import { intrinsics, setupError, setupGeometry } from '../vision/setup.js';
import { createMotionEstimator } from '../eval/motionState.js';
import { nowS } from './useRobot.js';

const DETECTION_HZ = 10, STALE_S = 1;
const NOTHING = { size: null, markers: [], ms: null, metric: null, motion: { state: 'not-tracked', direction: null }, calibration: { state: 'waiting', progress: 0 } };

/**
 * Marker detection, calibration and motion, on this device.
 * camera: null, or { element, mark(), up() } where element is a <video> or <canvas>, mark() changes
 * whenever there is a new image, and up() is the tilt-sensor reading or null.
 * locked: a test is running, so the phone must not move. onFrame(t, metric) runs for every analysed image; onInvalid(reason) when measurements before and
 * after a change can no longer be compared.
 */
export function useVision({ camera, setup, tiltRef, locked, onFrame, onInvalid }) {
  const [vision, setVision] = useState(NOTHING);
  const handlers = useRef({ locked, onFrame, onInvalid });
  useEffect(() => { handlers.current = { locked, onFrame, onInvalid }; });
  const resetRef = useRef(() => {});

  useEffect(() => {
    if (!camera || setupError(setup)) return undefined;
    const worker = new Worker(new URL('../vision/detector.worker.js', import.meta.url), { type: 'module' });
    const calibrator = createStationCalibrator({ id: setup.ids.station, size: setup.stationSize, height: setup.mounts.station.height });
    const geometry = setupGeometry(setup);
    const grab = document.createElement('canvas'), ctx = grab.getContext('2d', { willReadFrequently: true });
    let motion = createMotionEstimator(), seq = 0, ignoreUpTo = 0, busy = false, lastMark = null, lastLook = 0, lastResultAt = nowS(), cleared = true;

    const reset = (reason) => {
      ignoreUpTo = seq; // an image already being analysed belongs to the old state
      calibrator.reset();
      motion = createMotionEstimator();
      handlers.current.onInvalid(reason);
      setVision({ ...NOTHING, size: { width: grab.width, height: grab.height } });
    };
    resetRef.current = () => reset('configuration-changed');

    worker.onmessage = ({ data }) => {
      busy = false;
      if (data.seq <= ignoreUpTo) return;
      lastResultAt = nowS();
      cleared = false;
      const { width, height } = grab;
      const before = calibrator.status.cal;
      const calibration = calibrator.push(data.markers, { getIntrinsics: () => intrinsics(width, height, setup.focalPx), getUp: camera.up, estimateFocal: setup.estimateFocal, locked: handlers.current.locked });
      if (calibration.cal !== before) motion = createMotionEstimator(); // the phone moved, not the robot
      if (calibration.state === 'moved') handlers.current.onInvalid('camera-moved');
      const metric = calibration.state === 'ready' ? metricScene(calibration.cal, data.markers, geometry) : null;
      if (metric) handlers.current.onFrame(data.t, metric);
      setVision({ size: { width, height }, markers: data.markers, ms: data.ms, metric, calibration, motion: motion.observe(data.t, metric?.robot ?? null, tiltRef.current) });
    };
    worker.onerror = (e) => { busy = false; setVision({ ...NOTHING, error: `Marker detection stopped: ${e.message}. Reload the page.` }); };

    const timer = setInterval(() => {
      const t = nowS();
      // A stalled camera must not look like a robot that stands still.
      if (!cleared && t - lastResultAt > STALE_S) { cleared = true; setVision((v) => ({ ...v, markers: [], metric: null, motion: NOTHING.motion })); }
      const { element } = camera, mark = camera.mark();
      const width = element.videoWidth ?? element.width, height = element.videoHeight ?? element.height;
      if (busy || t - lastLook < 0.95 / DETECTION_HZ || !width || mark === null || mark === lastMark) return;
      lastMark = mark;
      lastLook = t;
      if (width !== grab.width || height !== grab.height) {
        const first = seq === 0;
        grab.width = width;
        grab.height = height;
        if (!first) reset('camera-resolution-changed');
      }
      ctx.drawImage(element, 0, 0, width, height);
      const image = ctx.getImageData(0, 0, width, height);
      busy = true;
      worker.postMessage({ image, family: setup.family, wanted: Object.values(setup.ids), follow: setup.ids.robot, t, seq: ++seq }, [image.data.buffer]);
    }, 20); // often, so that a slow phone takes the next image as soon as it has finished the last one

    return () => { clearInterval(timer); worker.terminate(); handlers.current.onInvalid('configuration-changed'); setVision(NOTHING); };
  }, [camera, setup, tiltRef]);

  const recalibrate = useCallback(() => resetRef.current(), []);
  return { ...vision, recalibrate };
}
