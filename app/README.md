# Robot test app

Phone app that watches the two-wheeled robot with the phone's camera, shows its live data, runs the
tests from section 5.2 of the project specification and stores signed results on the laptop and videos on the phone.

```
glove ──ESP-NOW──▶ robot (ESP32) ──27-byte packets, 20 Hz─▶ laptop ──▶ phone
                   or simulated robot                       bridge     camera, detection, tests
                                                              ◀── results ──
```

The phone does the camera work. The laptop serves the app, passes robot packets on (a page that may
use the camera is not allowed to open the robot's address itself), passes the emergency stop back and
stores the results.

## Run it

Run these in this folder (`app/` of the robot's repository).

```bash
npm install
```

```bash
npm start
```

Open `https://<laptop-ip>:5173` on the phone, or `https://localhost:5173` on the laptop. The
certificate is self-signed, so the browser warns once; continue to the page.

Use `npm start` for real tests. `npm run dev` is for programming only: it reloads the page when
the network drops, which would lose a running test.

**With the real robot:** connect the laptop and the phone to the robot's Wi-Fi (name and
password: `WIFI_SSID` and `WIFI_PASS` in `../src/config.h`) and choose **Real robot** (tab **More**). No internet is needed after `npm install`. The robot's address is `ws://192.168.4.1:80/ws`;
set `ROBOT_URL` to change it.

**Without the robot:** choose **Simulation** (tab **More**). A simulated robot sends the same packets, and a drawn
top view replaces the camera. The app detects the markers in that drawing from its pixels, exactly
as with real video. The simulated glove is in the tab **Drive**; arrow keys work too (space stops). There you can also stop the packets, send
a bad one, push the robot, make it fall or drop the box. To try printed markers, switch to *This
device's camera*. Simulated runs are marked as simulated in their signed record.

## The screen

The robot's state, the **Emergency stop**, the camera and the live values stay on screen. Below them are three tabs:
**Test**, **Drive** (single moves) and **More** (robot or simulation, saved runs, marker setup, robot packets).

## A test

1. **Connect:** wait for robot data and confirm.
2. **Place phone:** start the camera and point it at the station and the robot's path. It measures the
   scene from the station marker in about a second and follows the phone if you move it. Before
   starting a test, rest the phone on something: it must stay in one place until the test ends.
3. **Test:** choose a task and start. It ends when the task is complete, or when you end it.
4. **Result:** each check with its measured value.

| Task | Passes when |
| --- | --- |
| Static Balance | 30 ± 2 s, stayed within 5 cm |
| Robot Guidance | the app drives the robot 1 m; the camera sees 0.8–1.2 m in that direction, then a 3 s stop |
| Charging | starts in the approach region, docks, charging within 5 s |
| Charging indicator | off within 2 s of leaving the station, on within 5 s of returning |
| Integrated Task | 5 s wait, about 1 m with a turn, 5 s wait, docking, charging within 5 s |

Every task also needs continuous tracking, no fall and the medicine box
still on the robot. The app asks about the box when the test ends. Missing evidence gives *Not enough
evidence*, never a pass. Lost packets do not decide a test; the live view shows when the link is down. Limits are in `src/eval/spec.js`.

## Markers

Defaults: original ArUco with ID 1 on the station and 0 on the robot, black square 3.3 cm. The simulation
uses its own markers (OpenCV 5×5, ID 0 station, 1 robot). The medicine box has no marker.
Lay them flat and keep a white margin. The right side of the printed station marker faces out of the
dock. Which way the right side of the robot marker faces is a setting (on the real robot: its left). Enter your real IDs, sizes and heights under
**Marker setup**: distances depend on them. Compare the camera height shown there with a tape
measure, and check one known distance before a real test.

**Motion blur.** At 0.15 m/s a 3.3 cm marker smears by about one of its cells in a 1/30 s image, at any
distance, so its ID cannot be read while the robot drives. Once the robot's marker has been read, the app
follows it by its known pattern, smeared the same way (`src/vision/markerFollower.js`). It must be read
once while the robot stands still. A bigger printed marker or more light also reduces the blur.

**Range.** A marker is read from about 12 pixels across, less if it is sharp and seen from above. The
camera is asked for 1920×1080. Range grows in proportion to the printed size: a marker twice as big is
read from twice as far. Good light and a still phone matter most after that.

## Robot packet

`src/robot/packet.js` is the only place that knows the layout. It follows the firmware's `MsgStatus`
(`../src/iletisim/comm.cpp`; table in `../docs/04_yazilim_mimarisi.md`): 27 bytes,
little-endian, 20 Hz. **Robot packets** in the app shows the latest raw bytes, their decoded values
and the robot's log.

| Bytes | Content |
| --- | --- |
| 0, 1 | type and version, both 1 |
| 2–3 | sequence number, uint16 |
| 4–7 | robot clock, uint32, ms |
| 8–9 | tilt, int16, 0.01° |
| 10–11 | tilt rate, int16, 0.1 °/s |
| 12–13, 14–15 | raw acceleration forward / up, int16, mg |
| 16–17 | speed, int16, mm/s |
| 18–19 | heading, int16, 0.1° |
| 20 | state: 0 calibrating, 1 idle, 2 balancing, 3 moving, 4 turning, 5 docking, 6 charging, 7 fallen, 8 emergency stop, 9 test |
| 21 | motion: 0 none, 1 static balance, 2 moving, 3 turning, 4 recovering |
| 22 | direction: 0 none, 1 forward, 2 backward, 3 left, 4 right |
| 23–24 | battery, uint16, mV |
| 25 | charging, 0 or 1 |
| 26 | flags: b0 fallen, b1 emergency stop, b2 low battery, b3 IMU fault, b4 battery not measured, b5 balance on, b6 glove linked, b7 watchdog |

An unknown state, motion or direction code rejects the packet. Text frames from the robot are its
serial output and appear under **Robot log**.

The packet has no glove command. The app counts a glove command when the robot *starts* a manoeuvre:
state moving or turning with a new direction. The glove drives the robot (`operatorActive`) only in
those two states, so docking counts as autonomous. "Stop" is not counted, because a manoeuvre that
ends by itself looks the same.

**Glove command** in the live values is what the glove is sending, read from the robot's log
(`src/robot/gloveLog.js`), so it shows even when the robot refuses to move. It is for display only and
is not used to judge a test. It changes at most once a second.

The robot's own fall and emergency-stop states also fail **Balance**.

**Emergency stop** sends the firmware's text command `acil` (motors off, drive commands refused);
**Release stop** sends `birak` (the robot then waits to be held upright). The app also sends a `p` every
second, which signs the laptop up for packets.

The tab **Drive** sends one limited move per press: `ileri`/`geri` with 2–100 cm, `sol`/`sag` with
5–180°, and `dur`. The firmware must be from 25 Dec 2026 or later; older versions ignore these. The robot
moves only while balancing, and refuses anything outside the limits. The buttons are locked during a test,
because the app cannot tell its own moves from glove commands there. Tasks that ask for the glove must
be driven with the glove.

**Motion test** is for practice and gives no points. The app watches the robot stand still for 1 s, sends the
move, and waits until it has stood still for 3 s. The camera must see the commanded distance within 20%
(at least ±3 cm) or the 90° turn within 15°. What the robot measured itself is shown next to it.

## Saved runs

Runs are stored in `data/`. The video is not uploaded: it goes to the phone's downloads when the test ends,
and its SHA-256 is signed with the run, so a video can later be matched to its result. Videos from before 25 Dec 2026 are still in `data/`. The laptop evaluates the recorded data itself and signs
data and verdict with a key created on first start (`data/signing-key.pem`). An edited file shows up
as altered. Someone who controls the laptop has the key, so this protects the files, not the laptop.
Back up `data/`: it is not in git.

## Code

```
server/bridge.js      robot connection          src/robot/packet.js   packet layout
server/simRobot.js    simulated robot           src/vision/           detection and calibration
server/store.js       signed runs               src/eval/             tasks and pass/fail rules
server/plugin.js      adds both to Vite         src/sim/              robot motion, drawn camera
src/App.jsx           the page                  src/hooks, components
```

```bash
npm test
```
