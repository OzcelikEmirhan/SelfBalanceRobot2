import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { useRobot } from './hooks/useRobot.js';
import { useVision } from './hooks/useVision.js';
import { useDeviceCamera } from './hooks/useDeviceCamera.js';
import { useTestRun } from './hooks/useTestRun.js';
import { completeSetup, defaultSetup, realSetup, setupError } from './vision/setup.js';
import { drawSimCamera, SIM_CAMERA, SIM_CAMERA_UP } from './sim/drawCamera.js';
import CameraView from './components/CameraView.jsx';
import LiveValues from './components/LiveValues.jsx';
import RobotStatus from './components/RobotStatus.jsx';
import TestCard from './components/TestCard.jsx';
import DriveControls from './components/DriveControls.jsx';
import SimControls from './components/SimControls.jsx';
import SetupForm from './components/SetupForm.jsx';
import SavedRuns from './components/SavedRuns.jsx';
import PacketView from './components/PacketView.jsx';
import { Card, Choice, Tabs } from './components/ui.jsx';

// The simulated camera's markers, sizes and optics are known exactly.
const SIM_SETUP = { ...defaultSetup(), estimateFocal: false, focalPx: SIM_CAMERA.focalPx };

const TABS = [['test', 'Test'], ['drive', 'Drive'], ['more', 'More']];

// Changed on 25 Dec 2026 with the defaults, so phones drop the old 15 cm marker size they had saved.
const SETUP_KEY = 'marker-setup';

const stored = (key, fallback, valid) => {
  try { const value = JSON.parse(localStorage.getItem(key)); return valid(value) ? value : fallback; } catch { return fallback; }
};
const store = (key, value) => { try { localStorage.setItem(key, JSON.stringify(value)); } catch { /* private browsing */ } };

export default function App() {
  const [source, setSource] = useState(() => stored('robot', 'real', (v) => ['real', 'sim'].includes(v)));
  const [tab, setTab] = useState('test');
  const [simCamera, setSimCamera] = useState('drawn');
  const [confirmed, setConfirmed] = useState(false);
  const [deviceSetup, setDeviceSetup] = useState(() => completeSetup(stored(SETUP_KEY, realSetup(), (v) => !setupError(v))));
  const [setupVersion, setSetupVersion] = useState(0);
  const [silent, setSilent] = useState(false);
  const [saved, setSaved] = useState({ runs: [], error: '' });
  const drawn = source === 'sim' && simCamera === 'drawn';
  const setup = drawn ? SIM_SETUP : deviceSetup;

  const loadRuns = useCallback(async () => {
    try { setSaved({ runs: await (await fetch('/api/runs')).json(), error: '' }); } catch { setSaved({ runs: [], error: 'The laptop is not answering.' }); }
  }, []);
  // eslint-disable-next-line react-hooks/set-state-in-effect -- initial load from the server
  useEffect(() => { loadRuns(); }, [loadRuns]);

  const videoRef = useRef(null), canvasRef = useRef(null), drawnFrames = useRef(0), latestPacket = useRef(null), tiltRef = useRef(null);
  const run = useTestRun({ onSaved: loadRuns });

  const robot = useRobot(source, {
    onPacket: (t, packet) => { latestPacket.current = packet; tiltRef.current = packet.tilt; run.addPacket(t, packet); },
    onMove: (t, event) => run.addRobotMove(t, event),
    onWorld: (world) => {
      drawSimCamera(canvasRef.current.getContext('2d'), world);
      drawnFrames.current += 1;
      setSilent(world.silent);
    },
  });

  const device = useDeviceCamera(videoRef);
  const simulatedCamera = useMemo(() => ({
    get element() { return canvasRef.current; },
    mark: () => drawnFrames.current || null,
    up: () => SIM_CAMERA_UP,
    stream: () => canvasRef.current.captureStream(15),
  }), []);
  const camera = drawn ? simulatedCamera : device.camera;
  const vision = useVision({
    camera, setup, tiltRef, locked: run.progress !== null,
    onFrame: (t, metric) => run.addFrame(t, metric, latestPacket.current?.operatorActive),
    onInvalid: (reason) => run.end(reason),
  });

  const running = run.progress !== null;
  const calibrated = vision.calibration.state === 'ready';
  const step = run.outcome ? 'result' : running ? 'test' : !confirmed ? 'connect' : !calibrated ? 'place' : 'test';
  const blocker = !robot.live ? 'The robot is not sending data.' : !vision.metric?.robot ? 'The robot marker is not visible.'
    : !vision.calibration.steady ? 'Rest the phone on something. It must stay in one place during a test.'
      : robot.packet?.operatorActive ? 'The robot is still moving.' : '';
  const motionBlocker = blocker || (robot.packet?.state === 'balancing' ? '' : 'The robot is not balancing.');

  const changeSource = (next) => {
    device.stop();
    setSource(next);
    store('robot', next);
    setConfirmed(false);
    run.clear();
    latestPacket.current = null;
    tiltRef.current = null;
  };
  const changeCamera = (kind) => { device.stop(); setSimCamera(kind); };
  const changeSetup = (next, rebuildForm) => {
    setDeviceSetup(next);
    if (!setupError(next)) store(SETUP_KEY, next);
    if (rebuildForm) setSetupVersion((v) => v + 1);
  };
  const startTest = (task) => {
    const { cal, usedGravity } = vision.calibration;
    run.start({
      sendMove: () => robot.drive(task.move, task.amount), stopRobot: () => robot.command('stop'),
      task, stream: camera.stream(), commandsAvailable: latestPacket.current?.command !== undefined,
      meta: { robot: source, camera: drawn ? 'simulated' : 'device', resolution: vision.size, setup, calibration: { cameraHeightM: cal.cameraHeight, reprojectionPx: cal.reprojectionPx, focalPx: cal.K.fx, tiltSensor: usedGravity } },
    });
  };

  const portrait = Boolean(vision.size) && vision.size.height > vision.size.width;
  const panel = (key) => ({ role: 'tabpanel', id: `panel-${key}`, 'aria-labelledby': `tab-${key}`, className: tab === key ? 'grid grid-cols-1 gap-3' : 'hidden' }); // hidden, not removed: keeps its inputs

  return (
    <div className="mx-auto max-w-6xl px-3 pb-10">
      <h1 className="sr-only">Robot test</h1>
      <main className="grid grid-cols-1 items-start gap-3 lg:grid-cols-[minmax(0,1fr)_24rem] lg:gap-6">
        <div className="z-10 grid grid-cols-1 gap-2 bg-slate-100 pt-2 [@media(min-height:560px)]:sticky [@media(min-height:560px)]:top-0">
          <RobotStatus robot={robot} simulated={source === 'sim'} progress={tab === 'test' ? null : run.progress} />
          <div className={portrait ? 'flex gap-4' : 'grid gap-2'}>
            <CameraView videoRef={videoRef} canvasRef={canvasRef} drawn={drawn} started={Boolean(device.camera)} error={device.error} onStart={device.start} vision={vision} ids={setup.ids} />
            <LiveValues robot={robot} motion={vision.motion} portrait={portrait} />
          </div>
          <div className="lg:hidden"><Tabs tabs={TABS} value={tab} onChange={setTab} /></div>
        </div>
        <div className="grid grid-cols-1 gap-3 lg:pt-2">
          <div className="hidden lg:block"><Tabs tabs={TABS} value={tab} onChange={setTab} /></div>
          <div {...panel('test')}>
            <TestCard step={step} robot={robot} simulated={source === 'sim'} onConfirm={() => setConfirmed(true)} vision={vision} cameraStarted={drawn || device.camera !== null} blocker={blocker} motionBlocker={motionBlocker}
              progress={run.progress} onStart={startTest} onEnd={() => run.end('user')} outcome={run.outcome} onConfirmBox={run.confirmBox} onRetrySave={run.retrySave} onNewTest={run.clear} />
          </div>
          <div {...panel('drive')}>
            <DriveControls robot={robot} locked={running} />
            {source === 'sim' && <SimControls act={robot.act} silent={silent} cameraKind={simCamera} onCameraKind={changeCamera} locked={running} />}
          </div>
          <div {...panel('more')}>
            <Card title="Robot"><Choice label="Robot" disabled={running} options={[['real', 'Real robot'], ['sim', 'Simulation']]} value={source} onChange={changeSource} /></Card>
            <SavedRuns runs={saved.runs} error={saved.error} source={source} onOpen={loadRuns} />
            {!drawn && <SetupForm setup={deviceSetup} onChange={changeSetup} locked={running} vision={vision} version={setupVersion} />}
            <PacketView robot={robot} />
          </div>
        </div>
      </main>
    </div>
  );
}
