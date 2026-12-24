import { useCallback, useEffect, useRef, useState } from 'react';
import { startTiltSensor } from '../vision/gravity.js';

/** This device's rear camera. `camera` is null until start() succeeds (call it from a tap). */
export function useDeviceCamera(videoRef) {
  const [camera, setCamera] = useState(null);
  const [error, setError] = useState('');
  const stopRef = useRef(() => {});

  const stop = useCallback(() => { stopRef.current(); stopRef.current = () => {}; setCamera(null); }, []);
  const start = useCallback(async () => {
    stopRef.current();
    setError('');
    const tilt = await startTiltSensor(); // first: iPhones only ask right after the tap
    try {
      const stream = await navigator.mediaDevices.getUserMedia({ video: { facingMode: { ideal: 'environment' }, width: { ideal: 1920 }, height: { ideal: 1080 } }, audio: false });
      const video = videoRef.current;
      stopRef.current = () => { tilt.stop(); stream.getTracks().forEach((track) => track.stop()); video.srcObject = null; };
      stream.getVideoTracks()[0].onended = () => { setError('The camera stopped. Start it again.'); stop(); };
      video.srcObject = stream;
      await video.play();
      setCamera({ element: video, mark: () => (video.readyState >= 2 ? video.currentTime : null), up: tilt.up, stream: () => stream });
    } catch (err) {
      stop();
      tilt.stop();
      setError(err.name === 'NotAllowedError' ? 'Camera access was refused. Allow it in the browser settings.' : `The camera could not start: ${err.message}`);
    }
  }, [videoRef, stop]);
  useEffect(() => stop, [stop]);

  // Keep the screen on while the camera runs.
  useEffect(() => {
    if (!camera || !navigator.wakeLock) return undefined;
    let lock = null, done = false;
    const acquire = async () => {
      if (document.hidden) return;
      try { lock = await navigator.wakeLock.request('screen'); if (done) lock.release(); } catch { /* not allowed right now */ }
    };
    acquire();
    document.addEventListener('visibilitychange', acquire);
    return () => { done = true; document.removeEventListener('visibilitychange', acquire); lock?.release(); };
  }, [camera]);

  return { camera, error, start, stop };
}
