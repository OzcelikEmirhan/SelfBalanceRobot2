// Works out where the phone is from the station marker (the station is fixed, §4.3).
// Outside a test it follows the phone, so the phone can be held and moved freely. During a test the
// result is frozen, because the phone must then be in a fixed position (§5.2), and real movement is reported.
import { averageCorners, calibrateFromMarker, calibrateUnknownFocal } from './cameraCalibration.js';

export const CALIBRATION_SAMPLES = 10; // ≈1 s at 10 Hz detection
const MOVED_FRAMES = 5; // ignore a bump or a noisy detection shorter than this
// Shares of the image's long side; the pixel values are for 1280 px.
const STEADY = 0.003; // 4 px: the phone is resting on something
const MOVED = 0.006; // 8 px, about 1 cm at 2 m
const SWEEPING = 0.04; // 50 px: moving too fast to average
const SENSOR_MISFIT_PX = 3; // mean reprojection error above which the tilt sensor is doubted
const TYPICAL_FOCAL = 0.75; // phone main cameras, × the long side

const drift = (a, b) => a.reduce((s, p, i) => s + Math.hypot(p.x - b[i].x, p.y - b[i].y), 0) / a.length;

/**
 * station: { id, size, height }. Settings are read on every call so the UI can change them:
 * getIntrinsics() → { fx, fy, cx, cy }, getUp() → floor-up in camera coords or null,
 * estimateFocal: true = work out the focal length instead of using getIntrinsics(), locked: true = a test is running.
 *
 * status.state: 'waiting' | 'collecting' ({ progress, sweeping }) | 'failed' ({ reason }) | 'moved' (only while locked)
 *   | 'ready' ({ cal, corners, steady, usedGravity }); steady = measured while the phone was resting.
 */
export function createStationCalibrator(station) {
  let samples = [], away = 0;
  let status = { state: 'waiting', progress: 0 };

  function solve(corners, steady, { getIntrinsics, getUp, estimateFocal }) {
    const K = getIntrinsics();
    const attempt = (upInCamera) => {
      const options = { markerSize: station.size, markerHeight: station.height, K, upInCamera };
      return estimateFocal ? calibrateUnknownFocal(corners, options, TYPICAL_FOCAL * 2 * Math.max(K.cx, K.cy)) : calibrateFromMarker(corners, options);
    };
    let up = getUp(), cal = attempt(up);
    // A tilt sensor that contradicts what the camera sees (wrong axes, uncalibrated) is not used.
    if (up && (!cal.ok || cal.reprojectionPx > SENSOR_MISFIT_PX)) {
      const alone = attempt(null);
      if (alone.ok && (!cal.ok || alone.reprojectionPx < cal.reprojectionPx / 3)) { up = null; cal = alone; }
    }
    // The solver also falls back to the marker when the sensor's direction is impossible.
    if (up && cal.ok && up.reduce((sum, v, i) => sum + v * cal.R[i][2], 0) < 0.99) up = null;
    away = 0;
    return cal.ok ? { state: 'ready', cal, corners, steady, usedGravity: Boolean(up) } : { state: 'failed', reason: cal.reason };
  }

  const calibrator = {
    get status() { return status; },
    reset() { samples = []; away = 0; status = { state: 'waiting', progress: 0 }; return status; },
    configure(nextStation) { station = { ...nextStation }; return calibrator.reset(); },
    /** Feed one frame's detections; returns the (possibly unchanged) status. */
    push(markers, settings) {
      const corners = markers.find((m) => m.id === station.id)?.corners;
      if (!corners) return status;
      const K = settings.getIntrinsics(), longSide = 2 * Math.max(K.cx, K.cy);
      const measured = status.state === 'ready' || status.state === 'moved';
      if (measured) away = drift(corners, status.corners) > MOVED * longSide ? away + 1 : 0;

      if (settings.locked) {
        samples = [];
        if (status.state === 'ready' && away >= MOVED_FRAMES) status = { ...status, state: 'moved' };
        return status;
      }

      const sweeping = samples.length > 0 && drift(corners, samples[0]) > SWEEPING * longSide;
      samples = sweeping ? [corners] : [...samples, corners].slice(-CALIBRATION_SAMPLES);
      const full = samples.length === CALIBRATION_SAMPLES;
      if (!measured) {
        if (full) { const mean = averageCorners(samples); status = solve(mean, samples.every((s) => drift(s, mean) < STEADY * longSide), settings); samples = status.state === 'failed' ? [] : samples; }
        else if (status.state !== 'failed') status = { state: 'collecting', progress: samples.length / CALIBRATION_SAMPLES, sweeping }; // a failure's reason stays readable
        return status;
      }
      const mean = averageCorners(samples);
      const steady = full && samples.every((s) => drift(s, mean) < STEADY * longSide);
      if (steady && (!status.steady || drift(mean, status.corners) > STEADY * longSide)) status = solve(mean, true, settings);
      else if (away >= MOVED_FRAMES || status.state === 'moved') status = solve(averageCorners(samples.slice(-MOVED_FRAMES)), false, settings);
      return status;
    },
  };
  return calibrator;
}
