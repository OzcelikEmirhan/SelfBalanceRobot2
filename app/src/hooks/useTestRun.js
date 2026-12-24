import { useCallback, useEffect, useRef, useState } from 'react';
import { createRunRecorder } from '../eval/runRecorder.js';
import { evaluateRun } from '../eval/evaluateRun.js';
import { taskById } from '../eval/spec.js';
import { nowS } from './useRobot.js';

const VIDEO_FORMATS = ['video/mp4', 'video/webm;codecs=vp8', 'video/webm'];

/** Records the camera picture. stop() resolves to a Blob, or null if recording is not possible. */
function recordVideo(stream) {
  try {
    const mimeType = VIDEO_FORMATS.find((type) => MediaRecorder.isTypeSupported(type));
    const recorder = new MediaRecorder(stream, { mimeType, videoBitsPerSecond: 1_500_000 }), chunks = [];
    recorder.ondataavailable = (e) => { if (e.data.size) chunks.push(e.data); };
    const stopped = new Promise((resolve) => { recorder.onstop = resolve; recorder.onerror = resolve; });
    recorder.start(1000);
    return { async stop() {
      if (recorder.state !== 'inactive') recorder.stop();
      await stopped;
      return chunks.length ? new Blob(chunks, { type: mimeType.split(';')[0] }) : null;
    } };
  } catch { return { stop: async () => null }; }
}

const hexOf = (buffer) => Array.from(new Uint8Array(buffer), (b) => b.toString(16).padStart(2, '0')).join('');

async function request(path, options) {
  const response = await fetch(`/api/runs${path}`, options), body = await response.json();
  if (!response.ok) throw new Error(body.error);
  return body;
}

/** The laptop evaluates and signs the record; the video is uploaded after it and must match its hash. */
async function save(record, video) {
  if (video) record.video = { type: video.type, sha256: hexOf(await crypto.subtle.digest('SHA-256', await video.arrayBuffer())) };
  const run = await request('', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(record) });
  let videoError = null;
  if (video) await request(`/${run.id}/video`, { method: 'PUT', body: video }).catch((err) => { videoError = err.message; });
  return { run, videoError };
}

/**
 * One test at a time. outcome describes the last finished test:
 *   { state: 'box', record }                                  waiting for confirmBox(true | false)
 *   { state: 'saving' | 'saved' | 'unsaved', record, result, ... }
 */
export function useTestRun({ onSaved }) {
  const active = useRef(null);
  const [progress, setProgress] = useState(null);
  const [outcome, setOutcome] = useState(null);

  const store = useCallback(async (record, video) => {
    setOutcome({ record, result: evaluateRun(record), state: 'saving' });
    try {
      const { run, videoError } = await save(record, video);
      setOutcome({ record: run.record, result: run.result, state: 'saved', id: run.id, videoError, hasVideo: Boolean(video) });
      onSaved();
    } catch (err) {
      setOutcome({ record, result: evaluateRun(record), state: 'unsaved', error: err.message, video });
    }
  }, [onSaved]);

  const end = useCallback(async (reason) => {
    const run = active.current;
    if (!run) return;
    active.current = null;
    const record = run.recorder.finish(nowS(), reason);
    setProgress(null);
    if (record.task.id === 'motion' && reason !== 'completed') run.stopRobot();
    if (taskById(record.task.id).practice) { await store(record, await run.video.stop()); return; } // no medicine box to ask about
    setOutcome({ state: 'box', record, video: run.video.stop() });
  }, [store]);

  /** sendMove() and stopRobot() are used by the motion test, which commands the robot itself. */
  const start = useCallback(({ task, stream, commandsAvailable, meta, sendMove, stopRobot }) => {
    if (active.current) return;
    active.current = { recorder: createRunRecorder({ task, startT: nowS(), commandsAvailable, meta }), video: recordVideo(stream), sendMove, stopRobot };
    setOutcome(null);
    setProgress({ task, elapsedS: 0, displacementM: null });
  }, []);

  useEffect(() => {
    const timer = setInterval(() => {
      const run = active.current;
      if (!run) return;
      if (run.recorder.commandDue(nowS())) { run.recorder.markCommand(nowS()); run.sendMove(); }
      const reason = run.recorder.autoEnd(nowS());
      if (reason) end(reason);
      else setProgress({ task: run.recorder.task, ...run.recorder.progress(nowS()) });
    }, 100);
    return () => clearInterval(timer);
  }, [end]);

  return {
    progress, outcome, start, end,
    /** The box's condition is part of the signed record, so it is asked before the verdict is shown. */
    confirmBox: async (boxOnRobot) => store({ ...outcome.record, boxOnRobot }, await outcome.video),
    retrySave: () => store(outcome.record, outcome.video),
    clear: () => setOutcome(null),
    addFrame: (t, metric, operatorActive) => active.current?.recorder.addFrame(t, metric.robot, operatorActive),
    addRobotMove: (t, event) => active.current?.recorder.addRobotMove(t, event),
    addPacket: (t, packet) => { active.current?.recorder.addPacket(t, packet); if (packet.command) active.current?.recorder.addCommand(t, packet.command); },
  };
}
