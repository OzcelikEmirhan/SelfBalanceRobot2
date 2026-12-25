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
    const recorder = new MediaRecorder(stream, { mimeType, videoBitsPerSecond: 6_000_000 }), chunks = [];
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

/** The laptop evaluates and signs the record. The video stays on the phone; its hash is signed with the record. */
const save = (record) => request('', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(record) });

/** Hands the recording to the browser's downloads, unchanged. Returns { url, name } so it can be saved again. */
function saveToPhone(blob, record) {
  const at = new Date(record.wallClock), two = (n) => String(n).padStart(2, '0');
  const name = `robot-${at.getFullYear()}-${two(at.getMonth() + 1)}-${two(at.getDate())}-${two(at.getHours())}${two(at.getMinutes())}${two(at.getSeconds())}-${record.task.id}.${blob.type === 'video/mp4' ? 'mp4' : 'webm'}`;
  const link = Object.assign(document.createElement('a'), { href: URL.createObjectURL(blob), download: name });
  document.body.append(link);
  link.click();
  link.remove();
  return { url: link.href, name };
}

/**
 * One test at a time. outcome describes the last finished test:
 *   { state: 'box', record }                                  waiting for confirmBox(true | false)
 *   { state: 'saving' | 'saved' | 'unsaved', record, result, video: { url, name } | null, ... }
 */
export function useTestRun({ onSaved }) {
  const active = useRef(null);
  const [progress, setProgress] = useState(null);
  const [outcome, setOutcome] = useState(null);

  const store = useCallback(async (record, video) => {
    setOutcome({ record, result: evaluateRun(record), state: 'saving', video });
    try {
      const run = await save(record);
      setOutcome({ record: run.record, result: run.result, state: 'saved', id: run.id, video });
      onSaved();
    } catch (err) {
      setOutcome({ record, result: evaluateRun(record), state: 'unsaved', error: err.message, video });
    }
  }, [onSaved]);
  /** Once per test: the video goes to the phone, then the record to the laptop. */
  const finish = useCallback(async (record, blob) => {
    if (!blob) return store(record, null);
    const video = saveToPhone(blob, record);
    return store({ ...record, video: { type: blob.type, name: video.name, sha256: hexOf(await crypto.subtle.digest('SHA-256', await blob.arrayBuffer())) } }, video);
  }, [store]);

  const end = useCallback(async (reason) => {
    const run = active.current;
    if (!run) return;
    active.current = null;
    const record = run.recorder.finish(nowS(), reason);
    setProgress(null);
    if (taskById(record.task.id).appDrives && reason !== 'completed') run.stopRobot();
    if (taskById(record.task.id).practice) { await finish(record, await run.video.stop()); return; } // no medicine box to ask about
    setOutcome({ state: 'box', record, video: run.video.stop() });
  }, [finish]);

  /** sendMove() and stopRobot() are used by the tasks in which the app drives the robot. */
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
    confirmBox: async (boxOnRobot) => finish({ ...outcome.record, boxOnRobot }, await outcome.video),
    retrySave: () => store(outcome.record, outcome.video),
    clear: () => { if (outcome?.video?.url) URL.revokeObjectURL(outcome.video.url); setOutcome(null); },
    addFrame: (t, metric, operatorActive) => active.current?.recorder.addFrame(t, metric.robot, operatorActive),
    addRobotMove: (t, event) => active.current?.recorder.addRobotMove(t, event),
    addPacket: (t, packet) => { active.current?.recorder.addPacket(t, packet); if (packet.command) active.current?.recorder.addCommand(t, packet.command); },
  };
}
