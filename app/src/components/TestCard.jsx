import { useState } from 'react';
import { SPEC, TASKS, taskById } from '../eval/spec.js';
import { DRIVE } from '../robot/packet.js';
import { Button, Card, Choice } from './ui.jsx';
import { VERDICT, fmt } from './format.js';

const STEPS = [['connect', 'Connect'], ['place', 'Place phone'], ['test', 'Test'], ['result', 'Result']];

/** The four steps of a test. Shows only what the current step needs. */
export default function TestCard({ step, robot, simulated, onConfirm, vision, cameraStarted, blocker, motionBlocker, progress, onStart, onEnd, outcome, onConfirmBox, onRetrySave, onNewTest }) {
  const [taskId, setTaskId] = useState(TASKS[0].id);
  const [direction, setDirection] = useState('forward');
  const [move, setMove] = useState('forward');
  const [cm, setCm] = useState('15');
  const chosen = () => {
    if (taskId === 'motion') return { id: taskId, move, amount: move === 'left' || move === 'right' ? 90 : Number(cm) };
    return taskId === 'robot-guidance' ? { id: taskId, direction, move: direction, amount: SPEC.guidanceCm } : { id: taskId };
  };
  const current = STEPS.findIndex(([key]) => key === step);
  return (
    <Card>
      <ol className="mb-4 grid grid-cols-4 gap-1 text-xs font-semibold">
        {STEPS.map(([key, label], i) => (
          <li key={key} aria-current={i === current ? 'step' : undefined} className={`border-t-4 pt-1 ${i <= current ? 'border-blue-900 text-blue-900' : 'border-slate-200 text-slate-500'}`}>{label}</li>
        ))}
      </ol>
      {step === 'connect' && <Connect robot={robot} simulated={simulated} onConfirm={onConfirm} />}
      {step === 'place' && <Place vision={vision} cameraStarted={cameraStarted} />}
      {step === 'test' && (progress
        ? <Running progress={progress} onEnd={onEnd} />
        : <Choose {...{ taskId, setTaskId, direction, setDirection, move, setMove, cm, setCm }} blocker={taskById(taskId).appDrives ? motionBlocker : blocker} onStart={() => onStart(chosen())} />)}
      {step === 'result' && outcome.state === 'box' && <BoxQuestion onAnswer={onConfirmBox} />}
      {step === 'result' && outcome.state !== 'box' && <Result outcome={outcome} onRetrySave={onRetrySave} onNewTest={onNewTest} />}
    </Card>
  );
}

function Connect({ robot, simulated, onConfirm }) {
  return <>
    <p className="mb-1 font-semibold">{robot.live ? 'Receiving data from the robot.' : 'Waiting for data from the robot…'}</p>
    <p className="mb-3 text-sm text-slate-600">
      {robot.live ? 'Check that tilt and charging look right, then confirm.'
        : simulated ? 'The simulated robot sends one packet per second.'
          : 'Turn the robot on. The phone and the laptop must both be on the robot’s Wi-Fi.'}
    </p>
    {!robot.live && robot.link.detail && <p className="mb-3 break-words text-sm text-slate-600">{robot.link.detail}</p>}
    <Button tone="primary" className="w-full" disabled={!robot.live} onClick={onConfirm}>Confirm connection</Button>
  </>;
}

function Place({ vision, cameraStarted }) {
  const { state, progress, sweeping, reason } = vision.calibration;
  return <>
    <p className="mb-1 font-semibold">
      {!cameraStarted ? 'Start the camera.' : state === 'collecting' ? (sweeping ? 'Moving too fast to measure.' : `Measuring… ${Math.round(progress * 100)}%`) : state === 'failed' ? 'Could not measure the scene.' : 'Looking for the station marker…'}
    </p>
    <p className="text-sm text-slate-600">{state === 'failed' ? reason : 'Point the camera at the station and the whole path of the robot. For a test, rest the phone on something.'}</p>
    {vision.error && <p role="alert" className="mt-2 text-sm text-red-700">{vision.error}</p>}
  </>;
}

function Choose({ taskId, setTaskId, direction, setDirection, move, setMove, cm, setCm, blocker, onStart }) {
  return <>
    <select aria-label="Task" className="min-h-11 w-full rounded-lg border border-slate-300 bg-white px-2 font-semibold" value={taskId} onChange={(e) => setTaskId(e.target.value)}>
      {TASKS.map((task) => <option key={task.id} value={task.id}>{task.name} ({task.rubric})</option>)}
    </select>
    <p className="mb-3 mt-2 text-sm text-slate-600">{taskById(taskId).summary}</p>
    {taskId === 'robot-guidance' && <div className="mb-3"><Choice label="Direction" options={[['forward', 'Forward'], ['backward', 'Backward']]} value={direction} onChange={setDirection} /></div>}
    {taskId === 'motion' && <div className="mb-3 grid gap-2">
      <Choice label="Move" options={[['forward', 'Forward'], ['backward', 'Back'], ['left', 'Left'], ['right', 'Right']]} value={move} onChange={setMove} />
      {move === 'left' || move === 'right' ? <p className="text-sm text-slate-600">Turns 90° in place.</p>
        : <Choice label="Distance" options={DRIVE.distancesCm.map((d) => [String(d), `${d} cm`])} value={cm} onChange={setCm} />}
    </div>}
    <Button tone="primary" className="w-full" disabled={Boolean(blocker)} onClick={onStart}>Start test</Button>
    {blocker && <p className="mt-2 text-sm text-amber-800">{blocker}</p>}
  </>;
}

const describeTask = ({ direction, move, amount }) => (move ? `, ${move} ${amount}${move === 'left' || move === 'right' ? '°' : ' cm'}` : direction ? `, ${direction}` : '');

function Running({ progress, onEnd }) {
  return <>
    <p className="font-semibold">{taskById(progress.task.id).name}{describeTask(progress.task)}</p>
    <p className="my-2 text-5xl font-bold tabular-nums">{fmt(progress.elapsedS)} <span className="text-2xl">s</span></p>
    <p className="mb-3 text-sm text-slate-600">{fmt(progress.displacementM, 2)} m from the start. Ends by itself when the task is complete.</p>
    <Button tone="dark" className="w-full" onClick={onEnd}>End test</Button>
  </>;
}

function BoxQuestion({ onAnswer }) {
  return <>
    <p className="mb-1 font-semibold">Is the medicine box still on the robot?</p>
    <p className="mb-3 text-sm text-slate-600">Your answer is saved with the test and cannot be changed later.</p>
    <div className="flex gap-2">
      <Button tone="primary" className="flex-1" onClick={() => onAnswer(true)}>Yes, still on</Button>
      <Button className="flex-1" onClick={() => onAnswer(false)}>No, it fell</Button>
    </div>
  </>;
}

const CHECK = { passed: ['✓', 'text-emerald-700', 'Passed'], failed: ['✗', 'text-red-700', 'Failed'], unavailable: ['?', 'text-amber-700', 'No evidence'], skipped: ['–', 'text-slate-500', 'Not checked'] };

export function Checks({ result }) {
  return (
    <ul className="space-y-2 text-sm">
      {result.checks.map((check) => {
        const [icon, tone, label] = CHECK[check.status];
        return <li key={check.name} className="flex gap-2"><span role="img" aria-label={label} className={`w-4 shrink-0 text-center font-bold ${tone}`}>{icon}</span>
          <span><b>{check.name}.</b> <span className="text-slate-600">{check.detail}</span></span></li>;
      })}
    </ul>
  );
}

function Result({ outcome, onRetrySave, onNewTest }) {
  const [text, tone] = VERDICT[outcome.result.status];
  return <>
    <div className={`mb-3 rounded-lg px-4 py-3 ${tone}`}>
      <p className="text-2xl font-bold">{text}</p>
      <p className="text-sm">{taskById(outcome.record.task.id).name}{describeTask(outcome.record.task)}, {fmt(outcome.record.durationS)} s</p>
    </div>
    <Checks result={outcome.result} />
    <p className="my-3 text-sm text-slate-600" role="status">
      {outcome.state === 'saving' && 'Saving to the laptop…'}
      {outcome.state === 'saved' && 'Result saved on the laptop.'}
      {outcome.state === 'unsaved' && <span className="text-red-700">Not saved: {outcome.error}. Keep this page open and try again.</span>}
    </p>
    <p className="mb-3 break-words text-sm text-slate-600">
      {outcome.video ? <>Video saved to this phone’s downloads as {outcome.video.name}. <a className="font-semibold text-blue-900 underline" href={outcome.video.url} download={outcome.video.name}>Save it again</a></> : 'This browser could not record a video.'}
    </p>
    <div className="flex gap-2">
      {outcome.state === 'unsaved' && <Button tone="primary" className="flex-1" onClick={onRetrySave}>Save again</Button>}
      <Button tone={outcome.state === 'saved' ? 'primary' : 'plain'} className="flex-1" disabled={outcome.state === 'saving'} onClick={onNewTest}>New test</Button>
    </div>
  </>;
}
