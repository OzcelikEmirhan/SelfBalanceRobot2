// Simulation constants. Units: metres, seconds, radians unless the name says otherwise.
// World frame (top-down): +x east, +y north, heading measured counter-clockwise from +x.
// three.js maps world (x, y) to scene (x, 0, -y) with +Y up.

export const MARKER_FAMILY = '5x5_100';

export const MARKERS = {
  station: { id: 0, size: 0.15 },
  robot: { id: 1, size: 0.1 }, // 12.9 cm with its white border: sets the minimum body depth
};

export const ARENA = { width: 3.2, depth: 2.6 }; // floor rectangle centred on the origin

export const ROBOT = {
  wheelRadius: 0.06,
  wheelWidth: 0.03,
  // Tall and thin like a typical self-balancing robot; the top must still hold the robot marker.
  body: { depth: 0.13, width: 0.24, height: 0.3, clearance: 0.04 }, // clearance = floor to body bottom; top at 34 cm
  medicine: { depth: 0.13, width: 0.14, height: 0.08, liftFromFloor: 0.26, gap: 0.006 }, // top flush with the body so it never hides the robot marker
  maxSpeed: 0.35, // m/s
  accel: 0.8, // m/s^2
  brake: 1.4, // m/s^2
  maxTurnRate: (120 * Math.PI) / 180, // rad/s
  turnAccel: (480 * Math.PI) / 180, // rad/s^2
  turnStep: Math.PI / 2,
  turnSettle: (0.05 * Math.PI) / 180,
};
ROBOT.track = ROBOT.body.width + ROBOT.wheelWidth; // wheel centre to wheel centre

export const STATION = {
  // Sized down to the smallest the two constraints allow: the tower top must hold the 15 cm marker
  // plus its white border (19.3 cm), and the low front section must be longer than the docked
  // robot's medicine-box overhang (13.6 cm). A smaller station needs a smaller station marker,
  // which makes the camera calibration less accurate.
  depth: 0.35, width: 0.28, height: 0.12, // low front section: the docked robot's medicine box overhangs it
  tower: { depth: 0.2, height: 0.4 }, // raised back section carrying the marker, taller than the robot (34 cm) so a docked robot cannot hide it
  pad: { length: 0.22, width: 0.32 }, // floor plate in front of the station: holds both wheels of a docked robot
  dockDepthTolerance: 0.03, // body front must be within this of the contact face
  dockLateralTolerance: 0.05,
  dockHeadingTolerance: (10 * Math.PI) / 180,
  chargeDelay: 0.8, // s from stable contact to CHG/STAT asserting
};

// Where each marker's centre sits: height above the floor and distance ahead of its object's
// reference point (station centre / robot axle centre) along that object's heading. In the real
// system these are tape-measure values; the camera calibration uses them to convert pixels to metres.
export const MARKER_MOUNTS = {
  station: { height: STATION.tower.height + 0.001, forward: -STATION.depth / 2 + STATION.tower.depth / 2 },
  robot: { height: ROBOT.body.clearance + ROBOT.body.height + 0.001, forward: 0 },
};

export const BATTERY = { full: 12.6, empty: 10.8, start: 12.1, drainPerMetre: 0.02, idleDrainPerSec: 0.0005, chargePerSec: 0.01 };

export const INITIAL_POSES = {
  robot: { x: -0.9, y: -0.3, heading: 0 },
  station: { x: 1.15, y: 0.55, heading: Math.PI }, // heading = direction its contact face points
};

// Virtual phone camera: 1080p frames from fixed poses. Scene coords: x east, y up, z south (world y = -z).
// fov is the vertical field of view in degrees (three.js convention).
export const RENDER_WIDTH = 1920;
export const RENDER_HEIGHT = 1080;
export const CAMERA_PRESETS = {
  tripod: { label: 'Phone on tripod (south edge)', position: [0, 1.75, 1.75], target: [0, 0, -0.05], fov: 50 },
  corner: { label: 'Phone on shelf (corner)', position: [-1.75, 1.7, 1.45], target: [0.1, 0, -0.05], fov: 50 },
  overhead: { label: 'Overhead (ceiling mount)', position: [0, 2.6, 0.001], target: [0, 0, 0], fov: 60, up: [0, 0, -1] }, // image up = north
};

export const PHYSICS_HZ = 120;
export const TELEMETRY_HZ = 1; // §5.2: robot reports charging status and tilt at 1 Hz
export const DETECTION_HZ = 10;
