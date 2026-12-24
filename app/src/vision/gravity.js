// "Up" as seen by the rear camera, from the phone's orientation sensor. It fixes the camera's tilt,
// which one small marker measures poorly.
const rad = (deg) => (deg * Math.PI) / 180;

/**
 * beta, gamma: DeviceOrientationEvent angles. screenAngle: screen.orientation.angle.
 * Returns the unit up vector in camera coordinates (x right, y down, z forward) of the upright image.
 */
export function upFromOrientation(beta, gamma, screenAngle) {
  const b = rad(beta), g = rad(gamma), s = rad(screenAngle);
  // Device axes: x to the screen's right, y to its top (in the natural orientation), z out of the screen.
  const x = -Math.cos(b) * Math.sin(g), y = Math.sin(b), z = Math.cos(b) * Math.cos(g);
  const right = x * Math.cos(s) - y * Math.sin(s), top = x * Math.sin(s) + y * Math.cos(s);
  return [right, -top, -z]; // the rear camera looks along −z
}

/** Call from a tap: iPhones ask for permission. Returns { up(), stop() }; up() is null without a sensor. */
export async function startTiltSensor() {
  let latest = null;
  const onOrientation = (e) => { if (Number.isFinite(e.beta) && Number.isFinite(e.gamma)) latest = { beta: e.beta, gamma: e.gamma }; };
  try {
    const Sensor = window.DeviceOrientationEvent;
    if (Sensor?.requestPermission && (await Sensor.requestPermission()) !== 'granted') return { up: () => null, stop() {} };
    window.addEventListener('deviceorientation', onOrientation);
  } catch { /* no sensor: calibrate from the marker alone */ }
  return {
    up: () => latest && upFromOrientation(latest.beta, latest.gamma, screen.orientation?.angle ?? window.orientation ?? 0),
    stop: () => window.removeEventListener('deviceorientation', onOrientation),
  };
}
