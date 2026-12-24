import { taskById } from '../eval/spec.js';
import { VERDICT } from './format.js';
import { Fold } from './ui.jsx';

/** Runs stored on the laptop, newest first. */
export default function SavedRuns({ runs, error, source, onOpen }) {
  const integrated = runs.filter((r) => r.intact && r.task.id === 'integrated' && r.robot === source).slice(0, 4);
  return (
    <Fold title={`Saved runs (${runs.length})`} onOpen={onOpen}>
      {error && <p role="alert" className="text-sm text-red-700">{error}</p>}
      {integrated.length > 0 && <p className="mb-2 text-sm text-slate-600">Integrated task: {integrated.filter((r) => r.status === 'passed').length} of the last {integrated.length} passed (C5 needs 4).</p>}
      <ul className="divide-y divide-slate-200 text-sm">
        {runs.map((run) => (
          <li key={run.id} className="flex flex-wrap items-center gap-x-3 gap-y-1 py-2">
            {run.intact ? <span className={`rounded px-2 py-0.5 font-semibold ${VERDICT[run.status][1]}`}>{VERDICT[run.status][0]}</span> : <span className="rounded bg-red-700 px-2 py-0.5 font-semibold text-white">Altered file</span>}
            <span className="font-semibold">{run.task ? taskById(run.task.id)?.name : run.id}</span>
            {run.robot === 'sim' && <span className="rounded bg-violet-100 px-2 py-0.5 text-violet-900">Simulated</span>}
            <span className="text-slate-600">{run.savedAt && new Date(run.savedAt).toLocaleString()}</span>
            <span className="ml-auto flex gap-3">
              {run.video && <a className="font-semibold text-blue-900 underline" href={`/api/runs/${run.id}/video`} target="_blank" rel="noreferrer">Video</a>}
              <a className="font-semibold text-blue-900 underline" href={`/api/runs/${run.id}`} target="_blank" rel="noreferrer">Data</a>
            </span>
          </li>
        ))}
      </ul>
      {!runs.length && !error && <p className="text-sm text-slate-600">No runs yet.</p>}
    </Fold>
  );
}
