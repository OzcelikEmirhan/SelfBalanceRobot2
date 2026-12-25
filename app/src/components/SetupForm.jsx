import { ROLES, realSetup, setupError } from '../vision/setup.js';
import { Button, Fold } from './ui.jsx';
import { fmt } from './format.js';

const FAMILIES = [['5x5_100', 'OpenCV 5×5 (100)'], ['6x6_250', 'OpenCV 6×6 (250)'], ['legacy', 'Original ArUco']];
const input = 'mt-1 block min-h-10 w-full rounded-lg border border-slate-300 bg-white px-2 disabled:opacity-50';

function Field({ label, value, onChange, scale = 1, ...props }) {
  // Kept as typed text by the browser; only complete numbers are applied.
  return <label className="block text-sm">{label}
    <input type="number" inputMode="decimal" className={input} defaultValue={Number((value * scale).toFixed(2))} onChange={(e) => onChange(e.target.value === '' ? NaN : Number(e.target.value) / scale)} {...props} />
  </label>;
}

/** Printed markers and where they sit on the real robot and station. */
export default function SetupForm({ setup, onChange, locked, vision, version }) {
  const mount = (role, key) => (v) => onChange({ ...setup, mounts: { ...setup.mounts, [role]: { ...setup.mounts[role], [key]: v } } });
  const error = setupError(setup), cal = vision.calibration.cal;
  return (
    <Fold title="Marker setup">
      {locked && <p className="mb-2 text-sm text-slate-600">Locked during a test.</p>}
      <fieldset key={version} disabled={locked} className="grid grid-cols-2 items-end gap-3">
        <label className="col-span-2 block text-sm">Marker type
          <select className={input} value={setup.family} onChange={(e) => onChange({ ...setup, family: e.target.value })}>
            {FAMILIES.map(([key, label]) => <option key={key} value={key}>{label}</option>)}
          </select>
        </label>
        {Object.entries(ROLES).map(([role, { label }]) => <Field key={role} label={`${label} ID`} value={setup.ids[role]} onChange={(v) => onChange({ ...setup, ids: { ...setup.ids, [role]: v } })} />)}
        {Object.entries(ROLES).map(([role, { label }]) => <Field key={role} label={`${label} marker height (cm)`} scale={100} value={setup.mounts[role].height} onChange={mount(role, 'height')} />)}
        <Field label="Station marker size (cm)" scale={100} value={setup.stationSize} onChange={(v) => onChange({ ...setup, stationSize: v })} />
        <Field label="Station depth (cm)" scale={100} value={setup.stationDepth} onChange={(v) => onChange({ ...setup, stationDepth: v })} />
        <Field label="Robot depth (cm)" scale={100} value={setup.robotDepth} onChange={(v) => onChange({ ...setup, robotDepth: v })} />
        <Field label="Station marker ahead of centre (cm)" scale={100} value={setup.mounts.station.forward} onChange={mount('station', 'forward')} />
        <Field label="Robot marker ahead of axle (cm)" scale={100} value={setup.mounts.robot.forward} onChange={mount('robot', 'forward')} />
        <label className="col-span-2 block text-sm">Right side of the robot marker faces the robot’s
          <select className={input} value={setup.mounts.robot.turn ?? 0} onChange={(e) => mount('robot', 'turn')(Number(e.target.value))}>
            {[[0, 'Front'], [-90, 'Left'], [180, 'Back'], [90, 'Right']].map(([turn, label]) => <option key={turn} value={turn}>{label}</option>)}
          </select>
        </label>
        <label className="col-span-2 flex items-center gap-2 text-sm"><input type="checkbox" className="size-4 accent-blue-900" checked={setup.estimateFocal} onChange={(e) => onChange({ ...setup, estimateFocal: e.target.checked })} /> Estimate the focal length from the station marker</label>
        <Field label="Focal length (px)" value={setup.focalPx} disabled={setup.estimateFocal} onChange={(v) => onChange({ ...setup, focalPx: v })} />
      </fieldset>
      {error && <p role="alert" className="mt-2 text-sm text-red-700">{error}</p>}
      <p className="my-3 text-sm text-slate-600">Lay all markers flat. The right side of the printed station marker must face out of the dock.</p>
      {cal && <p className="mb-3 text-sm text-slate-600">Measured camera height: <b>{fmt(cal.cameraHeight * 100, 0)} cm</b>. Compare it with a tape measure. If it is off, distances are too. Focal length {fmt(cal.K.fx, 0)} px{vision.calibration.usedGravity ? '' : ', without the tilt sensor'}.</p>}
      <div className="flex gap-2">
        <Button disabled={locked} onClick={vision.recalibrate}>Measure again</Button>
        <Button disabled={locked} onClick={() => onChange(realSetup(), true)}>Restore defaults</Button>
      </div>
    </Fold>
  );
}
