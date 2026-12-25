// Markers and their physical placement. Distances are metres; focal length is in video pixels.
// All markers must lie flat (level).
import { MARKERS, MARKER_MOUNTS, STATION, ROBOT } from '../sim/simConfig.js';

/** The simulation's markers. */
export function defaultSetup() {
  return {
    family: '5x5_100', ids: Object.fromEntries(Object.entries(MARKERS).map(([role, m]) => [role, m.id])),
    stationSize: MARKERS.station.size,
    mounts: structuredClone(MARKER_MOUNTS), stationDepth: STATION.depth, robotDepth: ROBOT.body.depth,
    estimateFocal: true, focalPx: 950,
  };
}

/**
 * The markers printed for the real robot and station: original ArUco, station 1, robot 0, black square
 * 3.3 cm. The right side of the robot's marker faces the robot's left (seen in the recorded 1 m drives).
 */
export function realSetup() {
  const setup = defaultSetup();
  return { ...setup, family: 'legacy', ids: { station: 1, robot: 0 }, stationSize: 0.033, mounts: { ...setup.mounts, robot: { ...setup.mounts.robot, turn: -90 } } };
}

/** A setup saved before `turn` existed gets the real robot's. */
export function completeSetup(setup) {
  const { station, robot } = setup.mounts;
  return { ...setup, mounts: { station, robot: { ...robot, turn: robot.turn ?? realSetup().mounts.robot.turn } } };
}

export function setupError(setup) {
  if (!setup || !['5x5_100', '6x6_250', 'legacy'].includes(setup.family)) return 'Choose a supported marker dictionary.';
  if (!setup.ids || !setup.mounts || ['station', 'robot'].some((role) => !setup.mounts[role] || !Object.hasOwn(setup.ids, role))) return 'Assign both marker roles and their physical mounts.';
  const max = setup.family === '5x5_100' ? 99 : setup.family === '6x6_250' ? 249 : 1023;
  const ids = Object.values(setup.ids);
  if (ids.some((id) => !Number.isInteger(id) || id < 0 || id > max)) return `Marker IDs must be integers from 0 to ${max}.`;
  if (new Set(ids).size !== ids.length) return 'Assign a different marker ID to each role.';
  if (![setup.stationSize, setup.stationDepth, setup.robotDepth, setup.focalPx].every((n) => Number.isFinite(n) && n > 0)) return 'Marker size, body depths and focal length must be positive.';
  if (Object.values(setup.mounts).some((m) => !m || !Number.isFinite(m.height) || m.height < 0 || !Number.isFinite(m.forward))) return 'Marker heights must be nonnegative; offsets must be finite.';
  if (![undefined, 0, 90, 180, -90].includes(setup.mounts.robot.turn)) return 'Choose which way the robot marker faces.';
  return '';
}

export function intrinsics(width, height, focalPx) {
  return { fx: focalPx, fy: focalPx, cx: width / 2, cy: height / 2 };
}

export function setupGeometry(setup) {
  return {
    ids: setup.ids, mounts: setup.mounts, stationDepth: setup.stationDepth, robotDepth: setup.robotDepth,
    inApproachRegion: (u, w) => {
      const fromFace = u - setup.stationDepth / 2;
      return fromFace > 0 && Math.hypot(u, w) <= 0.3 + setup.stationDepth / 2 && Math.abs(Math.atan2(w, u)) <= Math.PI / 4;
    },
  };
}

export const ROLES = {
  station: { label: 'Station', colour: '#0284c7' },
  robot: { label: 'Robot', colour: '#059669' },
};
