# Logots Robot — Project Guide for Claude

## What this is
A home plant-monitoring and care robot ("PlantSitter"). Runs on a Jetson Orin Nano.
The GUI (`logots_ui.py`) is the single control surface — it shows live sensor data and sends motor/servo commands to an Arduino over I2C.

## Working directory
All work happens in the git repo, which lives on two machines:
- **Jetson (robot)**: `/home/logots/Desktop/Logots_V2/` — do not edit files in the old `/home/logots/Desktop/logots/` directory.
- **MacBook (dev, sim mode)**: `/Users/orberebi/Documents/GitHub/Logots_V2/`

## How to run
```bash
conda run -n logots python src/logots_ui.py
```
- Conda env: `logots` (Python 3.10, NumPy 2.x) — `environment.yml` works on both Jetson and macOS.
  It lists every package `src/` imports (audited 2026-11-17, each with its reason); bring an
  existing env up to date with `conda env update -n logots -f environment.yml`. When code starts
  importing a new package, add it there in the same commit.
- Always run through conda — system Python is missing deps and system OpenCV is incompatible (NumPy 1.x vs 2.x)
- This one command starts the whole robot: the GUI launches the voice listener
  (`functions.py --listen`) as its own process. **If no plants are known yet, the robot then runs
  initiation and drives by itself right after launch.** For a manual `functions.py` run, or to
  prevent that, start the GUI with `LISTEN=0` — see "Voice assistant"
- On the Mac there is no hardware: sensors show error/unavailable, Arduino stays DISCONNECTED — use **Sim mode** with a recording CSV

## Platform
- **Hardware**: Jetson Orin Nano, JetPack 6.2.2 (L4T R36.5), ARM64 (upgraded 2026-08-02 from R36.4.7 — see Known issues)
- **Remote access**: NoMachine, port 4000 — host `logots-desktop.local` on any network (Mac
  profile `Logots-any-network`), or `192.168.55.1` over the USB-C cable. Robot #1 lives at
  Asaph's home in Berlin since 2026-10-31 (`192.168.178.101` on his WiFi; `192.168.68.114` was
  the old home address). Virtual display is `:1001.0`. New Jetson: see "New Jetson setup"
- **Storage**: NVMe nvme0n1p1 (500GB Kingston). SD card removed.
- **Shutdown timeout**: systemd set to 5s (`/etc/systemd/system.conf`)

## Repo structure
```
Logots_V2/
├── README.md                — newcomer-facing summary (see note below)
├── CLAUDE.md
├── environment.yml          — conda env spec (python 3.10, numpy 2.x)
├── recordings/              — session CSVs written here (gitignored)
│   └── session_YYYYMMDD_HHMMSS/
│       └── session_YYYYMMDD_HHMMSS.csv
├── runs/                    — decision logs, motion-test reports (gitignored)
├── knowledge/               — prompts + the robot's memory; only identity.md, guidelines.md,
│                              actions.md, functions/*.md are tracked (roster.md, plants/ are not)
├── docs/                    — architecture notes + live test reports (test_report_YYYY-MM-DD.txt)
│   ├── v2_architecture/     — Asaph's architecture + action API docs, motion_commands.md
│   ├── robot1_system/       — robot #1's pin screenshot + asound demixer block (see "New Jetson setup")
│   └── pics/                — photos of the robot, web-sized (robo.jpg + robo_2.jpg head the README); full-resolution originals in originals/ (gitignored)
├── experiments/             — notebooks and investigations, not used at runtime
├── archive/                 — v1 docs
└── src/
    ├── logots_ui.py         — main GUI (all sensors + motor control + recording + sim mode)
    ├── logots_api.py        — HTTP client for the frame API (get_latest_frame)
    ├── api_demo.py          — toy example: video+audio playback via the API
    ├── functions.py         — listener / decision layer (Asaph's)
    ├── actions.py           — :8788 endpoint (Asaph's)
    ├── knowledge.py         — reads/writes knowledge/ (Asaph's)
    ├── mrt_reflective.py    — brains: LlamaCppVisionBrain / VisionBrain, pick_brain() (Asaph's)
    ├── audio_on_demand.py   — Ears, llama-server management, speak()
    ├── motion_live_test.py  — live acceptance test for traverse / rotate / servo
    ├── pinout.txt           — full 40-pin header wiring reference
    └── firmware/
        └── logots_motor_control/
            ├── logots_motor_control.ino  — Arduino firmware
            └── motion.h                  — rotate/traverse-by-counts state machine (plain C++, PC-testable)
```

**`README.md` is the short, newcomer-facing version of this file** (setup, running, GUI,
voice, APIs, protocol, remote access). It was brought in line with this file
on 2026-11-17. When a fact it states changes here (ports, pin config, commands, hosts,
hardware), update the README in the same commit.

**Known issues live only in this file** (Or, 2026-12-12: important), in "Known issues / next
steps" at the end. The README has no known-issues section: don't add one back. Keep the
"Open now" list at the top of that section current: in the same commit as any change or
test that opens, closes or changes an issue, update it.

## Key files
| File | Purpose |
|---|---|
| `src/logots_ui.py` | Main GUI — all sensors + motor control + recording + sim mode + frame API server |
| `src/logots_api.py` | Client module for the frame API — `get_latest_frame()` |
| `src/api_demo.py` | Toy example using the API: video + synced audio playback |
| `src/functions.py` | Decision layer: routines like initiation, plus `--listen` voice mode (see "Voice assistant") |
| `src/actions.py` | The `:8788` contract: `/latest_action`, `/action_done`, `/status` |
| `src/motion_live_test.py` | Live test of traverse / rotate / servo on the real robot (see Known issues) |
| `src/audio_on_demand.py` | Shared voice plumbing only: `Ears` (wake word), `llama-server` management, `speak()`/Piper, audio sources |
| `src/firmware/logots_motor_control/logots_motor_control.ino` | Arduino firmware |
| `src/pinout.txt` | Full 40-pin header wiring reference |
| `environment.yml` | Conda environment spec |

## Hardware wiring

### I2C buses (40-pin header)
| Bus | Kernel device | Jetson pins | Used for |
|---|---|---|---|
| i2c8 (jetson-io label) | /dev/i2c-7 | Pin 3 (SDA), Pin 5 (SCL) | IMU (MPU-9250, 0x68) |
| gen1 | /dev/i2c-1 | Pin 27 (SDA), Pin 28 (SCL) | Arduino (0x08) |

**Level shifter required on pins 27/28**: Jetson is 3.3V, Arduino is 5V.
LV side → Jetson (LV=3.3V from Pin 1), HV side → Arduino (HV=5V).

### I2S audio (pins shared between mic and amp)
- Pin 12: SCLK, Pin 35: FS, Pin 38: DIN (mic), Pin 40: DOUT (amp)
- Mic: 3.3V power. Amp: 5V power.

### Camera
- IMX219-160 fisheye CSI on CAM0 port
- Device tree overlay enabled via `jetson-io.py` (NEVER edit extlinux.conf manually)

### Pin config (`jetson-io.py`)
All four groups must be on together: `i2c8` (3/5), `i2c2` (27/28), `i2s2` (12/35/38/40),
`uarta` (8/10). Saving in "Configure header pins manually" rewrites the whole set, so a group
left out gets switched off (this is how the mic died in June, see Known issues). Reference:
`docs/robot1_system/header_pinouts.png`.

### Power (12V battery pack, full rules in `src/pinout.txt` §6)
- One switch on battery (+), then two branches: 12V straight to the shield's EXT_PWR
  (motors), and a fixed 9V buck converter (mini560 PRO) to the Arduino's barrel jack.
- **The shield's PWR jumper must be off**, or EXT_PWR ties the 12V branch to the Arduino's VIN.

## Arduino firmware protocol
- I2C slave address: `0x08` on `/dev/i2c-1`
- Message format sent by GUI: `"{left_pwm},{right_pwm},{pan_angle},{tilt_angle}\n"`
  - left/right PWM: -255 to +255, positive = forward — on the wire too, and everywhere in
    `logots_ui.py` (`Mover`, `ActionReader`/`approach_plant`, `PositionEstimator`,
    the recording CSV). Each wheel's hardware direction is corrected in the firmware's
    **calibration block** (`LEFT_MOTOR_DIR`/`RIGHT_MOTOR_DIR`), per motor. (Until 2026-10-03
    `_send_motors()` flipped both signs globally; that was removed when the motors were rewired
    to M1/M4, since one wheel can be reversed relative to the other.) If a wheel spins the wrong
    way, flip its `*_MOTOR_DIR` and reflash.
  - pan: -90 to +90 degrees, **0 = camera facing front, + = left** (since 2026-10-03; the horn
    was re-seated so servo 90 = front). The firmware maps it to a servo angle with
    `PAN_CENTER_DEG`/`PAN_DIR` from its calibration block and starts at front on power-up.
  - tilt: 0 to 180 degrees
- **Motion messages (2026-11-10, passed the live test 2026-11-17 — see Known issues)**: sent once,
  the Arduino runs the wheels to an encoder-count target and stops by itself (`motion.h`):
  - `"R,{seq},{counts},{fast},{slow},{ramp},{kb}\n"` — rotate on the spot until
    `(right_delta − left_delta)/2` reaches `counts` (+ = left turn)
  - `"T,{seq},{counts},{fast},{slow},{ramp},{kb}\n"` — traverse straight until
    `(right_delta + left_delta)/2` reaches `counts` (+ = forward)
  - `"S,{seq},{steer}\n"` — during traverse `seq` only: the wanted
    `(right_delta − left_delta)/2`. The Jetson sends it every tick from the IMU heading error.
  - `counts=0` cancels. `seq` is 1..255 and a repeated `seq` is ignored, so the GUI resends
    R/T every tick until the read-back shows it. `fast`/`slow` = PWM far from/near the
    target, `ramp` = slow-down zone in counts, `kb` = wheel-balance gain ×100: all tuning is
    sent from the Jetson, so tuning needs no reflash.
  - `motion.h` does: PWM ramp-down, a trim that keeps the wheels balanced (pivot in place /
    matched for straight), a PWM boost when the wheels don't move, an early cut for
    coasting, up to 2 touch-up passes, a time limit that grows with the distance (max 60 s).
    While a motion runs, the drive message's `left_pwm`/`right_pwm` are ignored (pan/tilt
    still apply).
- **Watchdog (2026-11-10)**: no valid message for 500 ms → motors stop and a running motion
  aborts. A frozen or crashed GUI no longer leaves the wheels turning. Sim mode sends
  nothing, so the motors are stopped there too.
- **Motion status in the read-back**: the read is now 13 bytes. Bytes 0–9 are the encoder
  packet below, unchanged; then `[mot_seq][mot_state][(mot_seq+mot_state+0x5A)&0xFF]`
  (`mot_state`: 0 idle, 1 moving, 2 settling, 3 done, 4 timeout, 5 aborted; rotate and
  traverse share them, one motion at a time). Firmware from before 2026-11-10 returns only
  10 bytes; the extra three then fail their check, the GUI sets `fw_motion=False`, keeps
  reading encoders, and refuses motions with "Arduino needs the new firmware (reflash)".
- **Tilt on the wire stays the raw servo angle** (0…180). The signed tilt of the servo
  command is converted on the Jetson (`tilt_to_raw()`), so a GUI/firmware version mix can
  never throw the tilt servo to an end stop.
- **Encoder read-back**: bytes 0–9 of the read from `0x08` (13 bytes since 2026-11-10, see
  above) are `[0xE5][int32 left][int32 right][sum8 of bytes 0..8]`, little-endian, read by
  `_read_encoders()` each real tick. Counts are cumulative 4x-quadrature ticks, positive =
  forward (`LEFT_ENC_DIR`/`RIGHT_ENC_DIR`), decoded by a pin-change ISR on A0–A3 in the
  firmware. They feed `PositionEstimator` and `Mover`; they are not shown in the GUI (the
  `EL`/`ER` readout was removed 2026-10-03) and not in the CSV or frame API. A failed or bad
  read never disconnects; `PositionEstimator` falls back to the PWM model for that tick.
- Motor driver: HW-130 (L293D, Adafruit Motor Shield v1 clone, AFMotor.h), M1=right, M4=left
- Encoders: JGA25-370 Hall encoders, right on A0/A1, left on A2/A3 (full wiring: `src/pinout.txt`)
- Pan servo: Arduino pin 10. Tilt servo: Arduino pin 9. Both MG90S. The firmware steps them
  1° per `SERVO_SPEED_DELAY` (10 ms since 2026-11-17); the GUI's `SERVO_MS_PER_DEG` (12),
  how long a `servo` command waits per degree before reporting, must stay above it.
- Serial debug at 9600 baud: prints `OK  L=X R=X PAN=X TILT=X` per command, plus
  `ENC L=X R=X` every 500 ms while the counts are changing
- Flash from MacBook with Arduino IDE (no Linux ARM64 build exists for IDE 2.x). Compile check
  from the terminal: `"/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli" compile --fqbn arduino:avr:uno --libraries ~/Library/Arduino15/libraries src/firmware/logots_motor_control`

## Camera pipeline
Always requires `EGL_PLATFORM=surfaceless` for headless/NoMachine use:
```
nvarguscamerasrc sensor-id=0
  ! video/x-raw(memory:NVMM),width=640,height=480,framerate=15/1   # CAMERA_FPS
  ! nvvidconv
  ! video/x-raw,format=BGRx
  ! videoconvert
  ! video/x-raw,format=BGR
  ! filesink location=/tmp/logots_camera.fifo
```
Frames are read from the FIFO in `CameraReader` thread. PIL (not cv2) used for display.

## GUI layout
```
  LOGOTS ROBOT CONTROL          ⬤ MIC: asleep  ⬤ LLM: ready  FPS:8.2/10  ⬤ DISCONNECTED
┌─────────────────────┬─────────────────────┐
│  DRIVE & CAM        │  IMU ORIENTATION    │
│  traverse/rotate +  │  3D Madgwick AHRS   │
│  pan/tilt sliders,  │  YPR display        │
│  map below (full w) │                     │
├─────────────────────┼─────────────────────┤
│  AUDIO INPUT        │  VIDEO FEED         │
│  waveform + RMS +   │  live IMX219 feed   │
│  GAIN slider +      │                     │
│  ACTION (last voice │                     │
│  command decided)   │                     │
└─────────────────────┴─────────────────────┘
  L:+000  R:+000  PAN:+00°  TLT:+00°  X+0.00 Y+0.00  HDG:090°  ⌖ POS  LOOP  ▶ SIM  ⚫ REC  ■ STOP  CLOSE GUI
```
- Position mini-map (redesigned 2026-10-03; since 2026-11-17 it fills the whole lower half of
  DRIVE & CAM, 460×202 px on the Mac, sized from the canvas's `<Configure>` so font differences
  can't clip it): **robot-centered**
  — the heading arrow stays fixed at the canvas center, and the background (1m gridlines +
  trail) pans underneath it as the robot moves, like a radar display, instead of the old
  auto-zoom-to-fit-the-whole-trail behavior. Fixed scale (`POS_MAP_PX_PER_M`=28, ~±8 m visible
  left/right, ~±3.6 m up/down) so the gridlines are meaningful, labeled distance marks from the session/
  recording origin (brighter axis line + a small circle marker when the origin is in view) —
  older trail points scroll off-canvas as the robot moves on, which is expected for this
  local-area style. `⌖ POS` in the status bar zeros the estimate (origin = here).
- **Encoder counts (`EL`/`ER`) are read internally (feed `PositionEstimator`) but are no
  longer shown in the GUI** (removed 2026-10-03, once the position feature built on them was
  validated) — internal/debug data, not something the user needs to see.
- **`CLOSE GUI` button (2026-10-03; labeled `OFF` until 2026-11-17)**: closes the GUI application only — does **not** shut down the
  Jetson. Confirms first, then `_shutdown()`: flushes any active recording, sends a final
  motor-stop, stops the voice listener, exits. Closing the window and SIGTERM take the same
  `_shutdown()` path, without the confirmation (2026-10-31).
- Header `⬤ MIC:`/`⬤ LLM:` indicators and the AUDIO INPUT panel's `ACTION` row are the voice
  listener's status — see "Voice assistant" below. All status glyphs use the same plain `⬤`
  dingbat as the connection indicator (not emoji — the deployed GUI's font has no color-emoji
  support, confirmed 2026-08-16; don't reach for 🎤/🧠-style pictographic emoji anywhere in this
  file, use `⬤`/`▶`/`⚫`/`■`/`⌖`/`⌨` instead).
- **Three parameters, no free driving (2026-11-10, Or's decision)**: the robot is moved
  only by `traverse` (cm, + = forward), `rotate` (degrees, + = left) and `servo` (pan, tilt)
  — from the GUI and from the LLM alike. The joystick is gone; **don't bring back
  drag-to-drive or hold-a-key driving.** In DRIVE & CAM, left column, top to bottom (the
  display-only motion dial that sat above them was removed 2026-11-17, Or: it looked like a
  joystick; the badge below says what the wheels are doing):
  - **TRAVERSE**: `FWD 50` `FWD 10` `BWD 10` `BWD 50`, and a box + `GO` (±200 cm)
  - **ROTATE**: `L 90°` `L 15°` `R 15°` `R 90°`, and a box + `GO` (±180°)
  - **Servo** = the PAN and TILT sliders (right column). TILT is signed since 2026-11-10:
    0 = level, + = up, shown as `TLT:+10°`. Internally `tilt_angle` is still the raw servo
    angle (wire, CSV, frame API), converted by `tilt_to_raw()`/`tilt_from_raw()` with
    `TILT_LEVEL_DEG`/`TILT_DIR` — checked on the robot 2026-11-17 (`TILT_DIR = -1`, level at 90).
  Each press sends one command to `Mover`; the robot carries it out and stops by itself.
- Keyboard: W/S = traverse `TRAV_KEY_STEP_CM` (10 cm) forward/back, A/D = rotate
  `ROT_KEY_STEP_DEG` (15°) left/right, one step per press (a held key starts the next step
  when one ends), SPACE = stop
- **Who is moving the robot (2026-11-10)**: the badge at the top right of DRIVE & CAM
  (`lbl_auto`, drawn by `_update_drive_widgets()`) shows `⬤ READY`, `⬤ TRAVERSING +10 cm ·
  6 cm to go` / `⬤ ROTATING +15° · 6° to go` (from the GUI), `⬤ SELF-DRIVING  traverse -30 cm
  · 12 cm to go` / `rotate …` / `servo (+45, +10)` / `approach_plant · 1.4 s left` (from the
  LLM), then how the last motion ended for 5 s. While `self_driving` is true the mini-map
  shows a dashed line at a rotation's target heading. **The motion
  controls are ignored meanwhile; only SPACE and `■ STOP` (`_estop()`) cancel**, and the
  cancelled action still reports where the robot ended up.
- Arduino auto-connects on startup, retries every 3s if lost
- Button text is `C_BTN_TEXT` (2026-11-17): black on macOS, where Tk draws `tk.Button` as a
  native white button and ignores `bg`, and `C_TEXT` (light) on the Jetson, where the dark
  `bg` shows. Use it for any new button's `fg`/`activeforeground`.

## Recording feature

Press **⚫ REC** to start recording; press again to stop. Output:
```
recordings/session_YYYYMMDD_HHMMSS/session_YYYYMMDD_HHMMSS.csv
```

### CSV schema (staging layer — one row per capture tick, `TARGET_FPS` default 10 Hz)
| Column | Type | Description |
|---|---|---|
| `frame_id` | int | 0-based counter per session |
| `timestamp` | ISO 8601 | wall-clock time |
| `frame_data` | base64 str | **color** 640×640 JPEG, base64-encoded; `""` if no camera (sessions recorded before 2026-07-14 are grayscale — sim playback handles both) |
| `yaw` | JSON array | all IMU yaw readings (°) since last frame |
| `pitch` | JSON array | all IMU pitch readings (°) since last frame |
| `roll` | JSON array | all IMU roll readings (°) since last frame |
| `audio_samples` | JSON array | all mic samples since last frame (~1600 floats at 10 FPS). Since 2026-11-17: high-passed at 40 Hz, then `mic_gain_db` applied, clipped to ±1 |
| `left_pwm` | int | left motor command, –255…+255 |
| `right_pwm` | int | right motor command, –255…+255 |
| `pan_angle` | int | camera pan, –90…+90° (0 = front, + = left). Recordings made before 2026-10-03 hold raw servo degrees 0…180 from the old horn position; sim replays them as-is, without converting |
| `tilt_angle` | int | tilt servo, 0…180° |
| `pos_x` | float | estimated body X position (m), origin = recording start; see position note |
| `pos_y` | float | estimated body Y position (m), origin = recording start |
| `heading` | float | body heading (°) used for the estimate = IMU yaw at that tick |
| `mic_gain_db` | int | the GAIN slider (dB) applied to `audio_samples`; absent before 2026-11-17 (= 0) |

> **Position is dead-reckoned from wheel encoders + IMU heading (2026-10-03), not measured
> odometry.** `PositionEstimator` computes each tick's forward distance from the two wheels'
> encoder count deltas (`LEFT_COUNTS_PER_REV`=3286, `RIGHT_COUNTS_PER_REV`=3208, wheel
> diameter 2.78in — all bench-measured) averaged together, with direction from the IMU yaw
> (not from the encoders — the two wheels' counts-per-rev already differ by ~2%, not precise
> enough for differential heading on top of the IMU). It falls back to the old
> `K_V·(left_pwm+right_pwm)/2` PWM model (`ROBOT_MAX_SPEED_MPS`, still an uncalibrated guess)
> only on a tick where the encoder read-back fails. Real distance accuracy now depends on the
> bench measurements above and on the drivetrain not slipping, rather than on PWM calibration.
> Columns are optional: recordings made before this feature lack them and still replay
> (origin/0.0); recordings made before 2026-10-03 hold PWM-model positions, not encoder-based.

### Architecture notes
- Each capture tick builds a snapshot trio under `self._frame_lock`: `latest_frame` (CSV-shaped dict), `latest_frame_bgr` (BGR numpy image or None), and `latest_decoded` (parsed IMU tuples + audio floats for the widgets). All GUI monitoring widgets render from this snapshot in both Real and Sim modes.
- `IMUReader.drain_samples()` and `AudioReader.drain_samples()` atomically swap their internal buffers, so all readings since the last frame are captured as arrays (not just the latest snapshot).
- `RecordingManager` writer thread handles frame encoding (PIL BGR→RGB→640×640→JPEG→base64) and CSV writes off the main thread.
- Frame encoding uses PIL, not cv2, to stay compatible with NumPy 2.x.
- `csv.field_size_limit` is raised at module import — color base64 fields exceed the 128 KB default.
- `PositionEstimator` (module-level, near `IMUReader`) integrates X/Y each `_tick_real`; the DRIVE & CAM panel shows a top-down mini-map (`_position_map`/`_draw_pos_map`) and the status bar shows an `X/Y/HDG` readout + a `⌖ POS` reset button. In Sim mode the map/readout replay the recorded `pos_*` columns. `RecordingManager.CORE_FIELDNAMES` (the original 11 columns) is what `SimPlayer` requires, so adding columns never breaks playback of older CSVs.

## Sim mode

The **▶ SIM** button in the status bar toggles Real/Sim. Entering Sim opens a file dialog for a session CSV; `SimPlayer` then replays it row-by-row inside the same capture `_loop`, rebuilding the snapshot trio as if the data were sampled live. Details:
- **Playback is paced by the CSV's timestamps** (real-time replay), so it is correct regardless of the rate a given recording actually achieved. `SimPlayer.next_frame()` returns `SimPlayer.WAIT` while the current frame should be held.
- The pan/tilt sliders animate from the recorded values; the motion controls are ignored during sim, and pre-sim pan/tilt is restored on exit (so servos don't jump when real sends resume).
- Works on any machine (macOS included) — only needs the `logots` conda env and a recording CSV. Hardware readers keep running but are ignored (stopping `IMUReader` would force a ~10 s recalibration per toggle); I2C sends and reconnects are skipped.
- **LOOP** checkbox: wrap at end-of-file vs freeze on last frame (`SIM ended`).
- REC is disabled during sim (auto-stopped when entering); malformed CSV rows are skipped and counted; canceling the file dialog stays in Real mode.
- Status labels (IMU/audio/video) show `SIM`; header shows `⬤ SIM MODE`; motor labels show the CSV's recorded values.

## Frame API (for downstream processing)

`FrameServer` inside the GUI serves `GET http://localhost:8787/latest_frame` (JSON) in both modes. `frame_data` is base64 color JPEG — in Real mode it's encoded lazily per request (cached by `frame_id`) so the capture tick never pays for it; the four array fields are real JSON arrays; `pos_x`/`pos_y` (m) and `heading` (°) carry the dead-reckoned body position; `mic_gain_db` is the gain already applied to `audio_samples` (the listener reads it, see "Mic gain"); `sim_mode` (bool) is included. Client helper:

```python
from logots_api import get_latest_frame   # src/logots_api.py
frame = get_latest_frame()                # adds frame['image']: 640×640×3 uint8 RGB numpy
```

## Functions-layer actuation (executing Asaf's decisions on :8788)

Asaf's `src/functions.py` (see `docs/v2_architecture/functions_layer_report.md`) runs a
Gemma decision loop and publishes each chosen action via his `src/actions.py`
`ActionsEndpoint`, which serves `GET :8788/latest_action` and `POST :8788/action_done` — the
completion contract `functions.py`'s `wait_for_done()` actually blocks on (up to `DONE_WAIT_S`
= 120 s). `ActionReader(threading.Thread)` in `logots_ui.py` (added 2026-09-15, addressing
that report's asks #2/#3) closes the loop from this side:

- **The reader**: polls `GET :8788/latest_action` every 0.2 s, dedupes on `action_id`. When the
  action is `approach_plant`, it drives the motors the way manual driving did before
  2026-11-10 — sets
  `gui.left_pwm`/`right_pwm` from the action's args (clamped to ±255) for `duration_s` seconds,
  then zeros them; `_send_motors()`'s normal per-tick I2C send does the rest. Blocked while
  `sim_mode` is on. Tolerates `:8788` not being up yet (functions.py not running) — just keeps
  polling silently.
- **The three motion commands (2026-11-10)** — what the LLM is meant to use from now on;
  full spec for Asaph in `docs/v2_architecture/motion_commands.md`. Each is published once
  and answered with one `/action_done`:
  - `{"action":"traverse","args":{"cm":-30}}` → report adds `moved_cm` (encoders)
  - `{"action":"rotate","args":{"degrees":-45}}` → report adds `turned_deg` (IMU)
  - `{"action":"servo","args":{"pan":45,"tilt":10}}` → report adds the `pan`/`tilt` set
  - `problem` (string) is added when a command was limited (±200 cm, ±180°, pan ±45),
    stopped from the GUI, timed out, or could not run.
  `traverse` and `rotate` go through `gui._mover` (`Mover`, next to `PositionEstimator`);
  tuning is the `SPIN_*`/`ROT_*`/`TRAV_*` block at the top of `logots_ui.py`.
  - *Rotate*, one pass at a time: degrees → counts (`SPIN_COUNTS_PER_DEG`) → the firmware's
    R message → wait for its `done` → wait for the yaw to be still → compare with the IMU →
    another pass for the difference if over `ROT_TOL_DEG` (1.5°), up to `ROT_MAX_PASSES`
    (4). It learns the real counts-per-degree from every pass over 10° and prints it.
  - *Traverse*, one pass: cm → counts (`TRAV_COUNTS_PER_CM`, from the bench-measured
    encoder constants, no guess) → T message. While it runs, each tick moves the S steer
    value against the IMU heading error (`TRAV_STEER_K`), so the starting heading is held
    even where matched wheels would curve. Distance is taken from the encoders.
  - *Servo*: sets `pan_angle`/`tilt_angle`, waits for the travel time, reports.
  **The LLM side was deliberately not touched** (Or, 2026-11-10: Asaph does it):
  `knowledge/actions.md` has none of the three yet, and `functions.py`'s step history shows
  only position, so `rotate`/`servo` would read as "no change" until he adds heading/pan/tilt.
  `approach_plant` is unchanged and still works.
- **Completion signal**: after driving, `ActionReader` reads the live pose off
  `gui._pos_est` (`.x`/`.y`/`.heading`) and does `POST :8788/action_done` with
  `{"action_id", "pos_x", "pos_y", "heading"}` — exactly the shape `actions.py`'s
  `ActionsEndpoint.do_POST` expects, landing in its `_done` dict that
  `endpoint.completion(action_id)` reads. This is the real contract (checked directly against
  `actions.py` before wiring it up) — not the `:8787`-frame-field idea floated earlier, which
  doesn't satisfy what `functions.py` actually waits on.
- **Port note**: `ActionReader` is a client only (`urllib.request` against `:8788`) — it doesn't
  bind a port itself. Only one `functions.py` process can hold `:8788`, and by default that's
  the listener the GUI starts. Another `functions.py` exits immediately with a message naming
  `LISTEN=0` (see "Voice assistant" below).
- **Status (2026-10-31)**: `GET :8788/status` returns `{"stage", "last_action"}` for the GUI's
  indicators. A plain `functions.py` run reports `off` until a routine starts, then the routine's
  name (`initiation`).
- **Not actuated here**: `inspect_plant`, `finish`, `speak`, … are Asaf's-side or no-ops by
  design per the report. GUI input while `ActionReader` moves the robot is guarded since
  2026-11-10: the motion controls are ignored and SPACE/`■ STOP` cancel the action.

## Note for Asaph — 2026-10-03 changes relevant to the LLM/functions layer

Nothing in the `:8787`/`:8788` API *shapes* changed — `pos_x`/`pos_y`/`heading` are still the
same fields, same units. What changed is how trustworthy they are, plus two numbers worth
baking into `approach_plant` reasoning if you ever have the LLM pick `left_pwm`/`right_pwm`/
`duration_s` to hit a target distance:

- **`pos_x`/`pos_y` are now real metric distance, not a rough guess.** Previously
  `PositionEstimator` modelled forward speed from commanded PWM only (`ROBOT_MAX_SPEED_MPS` was
  an uncalibrated placeholder) — explicitly *not* something to trust for a real distance
  threshold. As of today it integrates actual wheel-encoder counts (bench-measured
  counts/rev + wheel diameter), and was live-validated against a physical tape measurement:
  **~2% accuracy** on a ~1m drive. If `inspect_plant`'s data-side reasoning (or any future
  action) wants to use "how far have I moved since my last observation" as a real signal —
  e.g. "I drove 0.4m and the plant still isn't centered, something's wrong" — that number is
  now actually meaningful, where before it wasn't.
- **Reference numbers for duration_s math**, from live floor tests (not the no-load bench
  numbers — those overstate real-world speed): at **PWM 150, forward speed ≈ 0.16-0.17 m/s**
  under real floor load. **Minimum PWM to move at all is ≈65** — anything below that and the
  wheels don't turn (stiction), so a chosen `left_pwm`/`right_pwm` below ~65 will silently do
  nothing for the commanded `duration_s`. If you ever want the LLM (or a wrapper around it) to
  convert "move roughly N metres" into a PWM+duration pair, `duration_s ≈ N / 0.165` at
  PWM≈150 is a reasonable starting point — not precise (floor friction varies), but much
  better than guessing.
- **Equal `left_pwm`=`right_pwm` now actually drives straight**, or close to it. Found today
  that even matched PWM was curving 30-40° over a ~6s drive under real floor load (a real
  motor/floor asymmetry, not a decoding issue) — added a gyro-assisted correction
  (`_straight_trim()` in `logots_ui.py`, transparent to any caller) that cuts that to roughly
  1-1.4°/s residual. `knowledge/actions.md`'s `approach_plant` doc already says "equal values =
  straight" — that description is now much closer to physically true than it was before today.
- **No action needed on your side unless you want to use the above** — this is a
  heads-up, not a breaking change. The `:8787` frame API and `:8788` action contract are
  unchanged; existing `functions.py`/`mrt_reflective.py` code keeps working exactly as before.
- Unrelated to today, still open and still yours: **Open bug #2** (`inspect_plant` decoding
  loop, see "Known issues" below) — not touched this session. (Not seen since the
  2026-10-10 test.)

## Voice assistant ("Hey Jarvis" → local LLM → spoken action)

**Two processes, one command.** The GUI (`logots_ui.py`) owns sensors, actuators and `:8787`.
The listener (`functions.py --listen`) owns decisions and `:8788`: wake word → `Ears` → Gemma →
one action from the 4-action contract → executed. It pulls audio from `:8787` like any other
client, and imports `Ears`, `speak` and the `llama-server` plumbing from `audio_on_demand.py`.

- **Startup (2026-10-31)**: `_start_listener()` launches the listener as a subprocess on GUI
  launch, and the model loads right away (~1 min on the Jetson), not on the first wake word.
  **`LISTEN=0`** skips it. Use that for a manual `functions.py` run, which needs `:8788` itself;
  otherwise that run exits immediately. Never run two listeners: they'd answer the same wake word.
- **Auto-initiation (2026-10-31)**: once the model has loaded, `_initiate_if_needed()` checks the
  roster. If no plants are known, the listener announces it out loud, runs initiation, and only
  then starts listening, so **the robot drives by itself right after launch and can't hear you
  until initiation ends** (up to 12 steps). `CLOSE GUI` is the only full stop. It's skipped when plants
  are known, during Sim (a recording's plants don't belong in this robot's memory), with no camera
  frame after 20 s (it says so out loud), and with `--wav`. If it doesn't finish, nothing is
  written and the roster stays empty, so it runs again on the next launch. A run that finishes
  with no plants also leaves the roster empty, so that one repeats too.
- **Shutdown**: `_shutdown()` sends the listener SIGTERM, and it exits normally so its
  `llama-server` stops too. A `llama-server` the listener only reused (already running on
  `:8789`) is left alone. **Gap**: if the GUI is force-killed or crashes, the listener keeps
  running. A new GUI shows that listener's status and works with it, but it keeps running the
  old code until stopped: `pkill -f 'functions.py --listen'`.
- **Status in the GUI**: header `⬤ LLM:` (off/loading/ready/error) and `⬤ MIC:`
  (off/loading/initiation/asleep/listening/thinking/acting/speaking/error), plus an `ACTION` row in the
  AUDIO INPUT panel showing the last decided action (e.g.
  `approach_plant(id=unknown, left_pwm=150, right_pwm=150, duration_s=1.5)`). The listener
  serves them on `GET :8788/status`; `ListenerStatusReader` polls that in its own thread (the
  capture tick must never wait on HTTP, and `ActionReader` sleeps through every drive), and
  `_update_voice_widgets()` draws them each tick. The GUI works out two states itself in
  `_listener_stage()`: its listener is running but not answering yet = `loading`; it exited and
  nothing is answering = `error`. **Don't drive the `ACTION` row from `/latest_action`**: in
  voice mode only drives are published there, not `speak` or `inspect`.
- **Failed requests**: `_handle_safely()` turns any error during a request (LLM failure, frame
  API gone) into a spoken apology, and the listener keeps going. While it's handling a request
  it isn't listening, so it can't hear you during a drive.
- **Latency (2026-08-16 fix, ~20-30s → ~1-2s/utterance)**: `LlamaCppBrain` used to spawn a
  fresh `llama-mtmd-cli` process per utterance (full model reload every time) and was still
  forced CPU-only. It now runs a **persistent `llama-server`** (spawned once, GPU-offloaded,
  health-checked via `/health`) and each request is just an HTTP call. A second fix was needed on
  top of that: this GGUF's chain-of-thought reasoning trace added ~300 tokens (~10s) per call
  for no accuracy benefit on this schema-constrained task — `--reasoning off` on the server
  cut that to the final ~1-2s. This also closes out the old CPU-only/GPU-OOM workaround
  documented below.
- **TTS**: local **Piper** (`pip install piper-tts`; voice model `en_US-lessac-medium` at
  `~/models/piper/`, ~60 MB, one-time download from `rhasspy/piper-voices` on Hugging Face).
  Chosen over espeak-ng (its CLI isn't installed, needs `sudo apt install`) — Piper is pure
  pip + `onnxruntime`, no sudo, prebuilt aarch64 wheels.
- **Speaker output device — do not use `sd.play(data, fs)` with no device on this Jetson
  under NoMachine.** A NoMachine remote-desktop session runs its own private PulseAudio server
  (`PULSE_SERVER` env var points at a `~/.nx/devices/.../audio/native.socket`) that silently
  hijacks ALSA's `default` device, redirecting playback to the **client** machine's speakers
  (e.g. a connected MacBook) instead of the robot's. Fix: `speak()` targets the named ALSA PCM
  `"demixer"` explicitly (`SPEAKER_DEVICE` in `audio_on_demand.py`) — defined in
  `/etc/asound.conf` as `plug` (auto rate-convert) + `dmix` (software mixing) over the real
  `hw:APE,0` hardware, bypassing Pulse entirely. The raw `hw:1,0` device works too but has *no*
  rate conversion (Piper's 22050 Hz output plays back sped-up/high-pitched on the hardware's
  fixed 48000 Hz rate) — always go through `"demixer"`, never the bare `hw:` device, for
  playback. If testing playback manually outside the GUI, `unset PULSE_SERVER` first or you'll
  hear it on the wrong machine and wonder why.
- **Actual hardware fault found this session**: after ruling out software/OS causes (code,
  gain, ALSA routing, kernel driver errors — even a *pure* `speaker-test` sine tone was
  distorted), it turned out to be a **loose physical wire** on the amp side. If speaker output
  is ever loud/garbled/unintelligible again and doesn't respond to digital volume changes,
  check the physical DIN/DOUT wiring (pin 38 → mic SD, pin 40 → amp DIN — these are the only
  wires that differ between mic and amp; 12/35 are correctly shared) before assuming it's a
  driver/config regression.
- **openwakeword needs the ONNX backend, not its default TFLite one**: `tflite-runtime` is
  compiled against NumPy 1.x and crashes (`_ARRAY_API not found`) under NumPy 2.x — breaks in
  the `logots` env (NumPy 2.x) but not `logots-audio` (NumPy 1.x, used during earlier
  standalone testing). Fixed by forcing `Ears`'s `Model(..., inference_framework="onnx")` in
  `audio_on_demand.py` — works under both NumPy versions, and is also required for macOS (see
  below), so this is the permanent setting, not a Jetson-only patch. Also: openwakeword's model
  weights (`.onnx`/`.tflite` files) live inside each conda env's own `site-packages/openwakeword/`
  and don't carry over between envs — run `python -c "from openwakeword.utils import
  download_models; download_models()"` once per new env that needs it (the pip package alone
  doesn't include them).
- **`environment.yml`** lists every package `src/` imports (audited 2026-11-17: `scipy` and
  `onnxruntime` added explicitly, unused `pyaudio` dropped; `torch`/`transformers` for the
  fallback brain deliberately left out). The Jetson-specific piece —
  `~/llama.cpp/build/bin/llama-server` plus the downloaded GGUF/mmproj/Piper files under
  `~/models/` — is **not** part of the repo or `environment.yml`; see "Can Asaph run this on
  his Mac?" below for what that means off-robot.
- **Brain selection**: `mrt_reflective.pick_brain()` picks `LlamaCppVisionBrain` if
  `~/llama.cpp/build/bin/llama-server` exists on disk, else `VisionBrain` (transformers). Override
  with `VOICE_BRAIN=llamacpp|gemma`. **Voice needs the llama.cpp path**: `VisionBrain` ignores
  audio input, so without `llama-server` the model never hears the request. `ensure_ready()`
  loads either brain at startup, so a load failure shows up at once as `⬤ LLM: error`.
- **`SPEAKER_DEVICE` is now platform-aware**: defaults to `"demixer"` only on Linux; elsewhere
  (macOS) it's `None`, meaning "use the system's default output device" — `sounddevice`'s
  normal behavior, so Piper's audio plays out the Mac's actual speakers instead of erroring on
  a nonexistent ALSA device name.
- **End-of-speech detection (`Ears`, fixed 2026-10-10, commit `255be72`)**: the I2S mic's
  baseline drifts at ~1-3 Hz — inaudible, but it read as RMS ~150 with spikes past 400, so the
  old fixed `SILENCE_RMS=300` kept getting reset and captures ran 8-21 s, merging separate
  requests. `Ears.feed()` now high-passes each chunk at `VAD_HIGHPASS_HZ`=100 before the RMS
  check (silence then reads ~4, speech 20-170), uses `SILENCE_RMS`=15, and only starts the 1 s
  silence countdown once speech has begun (2 loud chunks in a row) — a pause after "Hey Jarvis"
  no longer cuts the capture; with no speech at all it closes after `NO_SPEECH_S`=4 s. Captures
  now end ~1 s after speech (3-6 s, one request each). Verified live with `functions.py --listen`.
  If capture length regresses, measure clip RMS *after* a 100 Hz high-pass before touching the
  threshold — raw RMS is dominated by the drift. These numbers are at 0 dB mic gain; since
  2026-11-17 `Ears` uses `SILENCE_RMS × gain` (next entry).
- **Mic gain (2026-11-17, Or: fixed gain, not adaptive)**: GAIN slider in AUDIO INPUT,
  `MIC_GAIN_DB_MIN`…`MAX` = −30…+20 dB (Or's range), default 0 dB. Double-click resets to 0; the value is
  saved per machine in `~/.config/logots/ui_settings.json` when the mouse is released. The label
  turns red `CLIP` for 1 s after a sample hits ±1.
  - `AudioReader._process()`: 40 Hz high-pass (`MIC_HIGHPASS_HZ`, 2nd-order Butterworth, state
    kept across blocks) → gain → clip to ±1. The high-pass is **before** the gain because the
    mic's 1–3 Hz drift is 98% of its energy (measured on the July recordings): at +20 dB the
    drift alone peaks at 0.24–0.30 of full scale without it, 0.07–0.15 with it (at +30 dB,
    beyond the slider, it was 0.76–0.94 vs 0.22–0.48). Same audio for
    waveform, CSV, frame API and listener.
  - Listener: `api_chunks()` reads `mic_gain_db` from each frame into
    `audio_on_demand._source_gain` and clips before the int16 conversion (a float past ±1 used
    to wrap around). `Ears.feed()` compares against `SILENCE_RMS × _source_gain`, so
    end-of-speech timing doesn't change with the slider (checked: capture ends at 3.04 s at
    0 dB and at +20 dB; with the threshold unscaled, +20 dB never ends).
  - The robot's mic is quiet: about −63 dBFS RMS after the high-pass on the July recordings.
    Untested on the robot: what gain the wake word and Gemma like best. Try +10…+20 dB and
    watch for `CLIP` while speaking close to it; if +20 dB isn't enough, raise `MIC_GAIN_DB_MAX`.
- **One voice listener (2026-10-20, agreed Or+Asaph)**: talking to the robot goes through
  `functions.py --listen`, the 4-action contract. The GUI's old in-process `VoiceAssistant` and
  its v1 action list were deleted in PR #7, along with `GemmaBrain` and `audio_on_demand.py`'s
  standalone script; `VOICE_ASSISTANT` no longer exists. Don't bring them back: the two-process
  split above is the architecture.

### Running voice off the robot (Mac)
**Sim mode works with no extra setup.** Any listener startup failure (missing binary, missing
deps) shows `⬤ LLM:`/`⬤ MIC:` as `error`, and nothing else in the GUI is affected. The listener
also runs during Sim and hears the replayed audio. A drive it decides isn't executed there, so
it reports no completion after 120 s. Start with `LISTEN=0` to skip it and the model load.

**Real voice needs the llama.cpp path**: `~/llama.cpp/build/bin/llama-server` plus the GGUF and
mmproj under `~/models/`, and the Piper voice under `~/models/piper/` (see "Brain selection").
These aren't in the repo or `environment.yml`. Audio then comes from the Mac's mic and speech
goes to its speakers (`SPEAKER_DEVICE` above). Tested 2026-10-31 with `--wav` replay; a live
wake word on the Mac wasn't tested that day.
- `openwakeword`/`piper-tts`/`sounddevice`/`soundfile` all install fine on macOS (piper-tts
  ships `macosx_11_0_arm64` wheels; openwakeword's `tflite-runtime` dep is Linux-only per its
  own package metadata, so macOS falls back to the onnx backend anyway — same one we now force
  everywhere, so no behavior difference to fix later).
- **To test the listener without speaking**: start the GUI with `LISTEN=0`, then
  `conda run -n logots python src/functions.py --listen --wav <16 kHz clip with "Hey Jarvis">`.
  The clip decides and drives like a live request, so `ActionReader` will drive real motors.

## Git setup
- Remote: `https://github.com/OrBerebi/Logots_V2.git`
- Credentials stored in `~/.git-credentials` via `git credential.helper store`
- Git identity: `Or Berebi <or.berebi1@gmail.com>`
- To push: `git -C /home/logots/Desktop/Logots_V2 push origin main`
- Arduino IDE 2.x has no Linux ARM64 build — flash firmware from MacBook only

## System tweaks (already applied)
- gnome-terminal copy/paste remapped to `Ctrl+C` / `Ctrl+V` via gsettings
- systemd `DefaultTimeoutStopSec=5s` for fast headless shutdown
- **Desktop works over NoMachine (2026-10-31)**: polkit rules so the WiFi icon and Shut Down
  button work from the NoMachine desktop, and a blank login-keyring password so Chromium stops
  asking for the password — full steps in "New Jetson setup" below.

## New Jetson setup (robot #2) — recap of the 2026-10-31 Berlin setup
Robot #1 (hostname `logots-desktop`) stays at Asaph's home in Berlin from 2026-10-31, on his
WiFi. That day its desktop was made fully usable over NoMachine. These steps repeat that on a
new Jetson, in order. They assume what robot #1 has: JetPack 6 / Ubuntu 22.04, user `logots`,
an Xfce NoMachine desktop.

**Why it's needed**: Ubuntu treats the NoMachine desktop as a *remote* session. Its permission
system (polkit) only allows network and power changes from someone at the robot's own screen,
and the login keyring only unlocks with a password typed at login. So out of the box, over
NoMachine: the WiFi icon fails ("Failed to add/activate connection — Not authorized to control
networking"), Shut Down and Suspend are greyed out, and Chromium asks for the password ("Unlock
Login Keyring") on every launch.

1. **First connection: USB-C cable.** With no network yet, plug the Mac into the Jetson's USB-C
   port. The Jetson is at `192.168.55.1` — NoMachine host `192.168.55.1`, port 4000 (Mac
   profile `Jetson-USB-cable`). This works whatever network the robot is on; keep the profile.
2. **Give it its own name** (not done on robot #1; recommended so the two robots never share a
   `.local` address or NoMachine profile). Pick it on the first-boot "Your computer's name"
   screen (e.g. `logots2`), or later: `sudo hostnamectl set-hostname logots2`, put the same
   name on the `127.0.1.1` line of `/etc/hosts`, reboot.
3. **Join WiFi from a terminal** (works before step 4):
   ```bash
   nmcli radio wifi                                  # "disabled"? → sudo nmcli radio wifi on
   sudo nmcli device wifi rescan && nmcli device wifi list
   sudo nmcli --ask device wifi connect "<SSID>"     # asks for the WiFi password
   hostname -I                                       # the new IP
   ```
   Saved system-wide, so it reconnects at boot with nobody logged in. Earlier networks stay saved.
4. **WiFi icon and Shut Down button.** Check `pkaction --version` first: `0.105` (Ubuntu 22.04)
   reads `.pkla` files as below.
   ```bash
   sudo tee /etc/polkit-1/localauthority/50-local.d/10-logots-network.pkla >/dev/null <<'EOF'
   [Allow logots to manage networking from any session]
   Identity=unix-user:logots
   Action=org.freedesktop.NetworkManager.*
   ResultAny=yes
   ResultInactive=yes
   ResultActive=yes
   EOF
   sudo tee /etc/polkit-1/localauthority/50-local.d/10-logots-power.pkla >/dev/null <<'EOF'
   [Allow logots to shut down and reboot from any session]
   Identity=unix-user:logots
   Action=org.freedesktop.login1.power-off*;org.freedesktop.login1.reboot*
   ResultAny=yes
   ResultInactive=yes
   ResultActive=yes
   EOF
   sudo systemctl restart polkit
   killall nm-applet; nohup nm-applet >/dev/null 2>&1 &   # the WiFi icon caches permissions
   xfce4-panel -r                                         # so does the Xfce panel's Shut Down
   ```
   Check: `nmcli general permissions` → rows say `yes`;
   `busctl call org.freedesktop.login1 /org/freedesktop/login1 org.freedesktop.login1.Manager CanPowerOff`
   → `s "yes"` (was `"challenge"`). Suspend stays greyed on purpose — not granted. This grants
   nothing new (`logots` already has sudo). Fallbacks: the `sudo nmcli` commands above,
   `sudo poweroff`. On a GNOME desktop, log out and back in instead of `xfce4-panel -r`. If
   `pkaction --version` is newer than 0.105 (e.g. an Ubuntu 24.04-based JetPack), `.pkla`
   files are ignored and the same rules must be written as JavaScript in
   `/etc/polkit-1/rules.d/` — not tested. (The robot GUI's `CLOSE GUI` button only closes
   `logots_ui.py`, never the Jetson.)
5. **Chromium's password prompt.** `sudo apt install -y seahorse`, run `seahorse`, then
   Passwords and Keys → right-click **Login** → Change Password → current password as the old
   one, both new fields empty → accept unencrypted storage. Restart Chromium. Keeps what's
   saved, but the keyring is then unencrypted on disk — don't save personal passwords in the
   robot's Chromium.
6. **NoMachine by name, not IP.** On the Mac, a NoMachine connection with host
   `<hostname>.local`, port 4000, protocol NX works on any network with no IP lookup. Robot
   #1's is `Logots-any-network` (`logots-desktop.local`). With the USB cable also plugged in,
   `.local` may resolve to `192.168.55.1` — still the robot. For a fixed number on one network,
   reserve the address in its router (FritzBox: Home Network → Network → Network Connections →
   edit the device → "Always assign this network device the same IPv4 address").

**Robot #1's system files, saved in the repo (`docs/robot1_system/`)**:
- `header_pinouts.png` — robot #1's known-good 40-pin config in `jetson-io.py`: `i2c8` on 3/5
  (IMU), `i2c2` on 27/28 (Arduino), `i2s2` on 12/35/38/40 (mic + amp), `uarta` on 8/10; all
  other pins power, GND or unused. Set the new Jetson to match with
  `sudo /opt/nvidia/jetson-io/jetson-io.py` → Configure Jetson 40pin Header → Configure header
  pins manually, then save and reboot (Critical rule 1: always via `jetson-io.py`). Back out
  without saving when only looking — saving rewrites the boot config.
- `asound_demixer.conf` — the `"demixer"` speaker PCM that `speak()` plays through on Linux.
  Only this block is custom; the rest of `/etc/asound.conf` is NVIDIA's stock file (licensed,
  not copied). Install and test commands are in the file's header.
- Still only on robot #1: `~/models/` (Gemma GGUF + mmproj ~4.3 GB, Piper voice) —
  re-downloadable, see README.

**Rest of the robot setup** (documented elsewhere): conda env (`environment.yml`, "How to
run"); camera overlay via `jetson-io.py` (Critical rule 1); `DefaultTimeoutStopSec=5s` in
`/etc/systemd/system.conf`; Piper voice download and the CUDA `llama-server` build + Gemma
GGUF/mmproj under `~/models/` (README); openwakeword models, downloaded once per conda env
("Voice assistant"); Arduino flash + calibration block ("Arduino firmware protocol", "Bench
calibration" in Known issues); git credentials ("Git setup").

## Critical rules
1. **Never manually edit `/boot/extlinux/extlinux.conf`** — always use `jetson-io.py`. Manual edits brick the boot.
   **After any `nvidia-l4t-*` package upgrade, re-check it**: an `apt dist-upgrade` across L4T versions can
   silently reset `DEFAULT` back to `primary` (losing the custom `JetsonIO` boot entry → camera stops working,
   `/dev/video0` disappears) even though the actual overlay files in `/boot` are untouched. Fix by rerunning
   `jetson-io.py` → "Configure for compatible hardware" and reselecting the camera module — this rewrites
   `extlinux.conf`'s `DEFAULT` correctly without hand-editing it. Confirmed happening on the 2026-08-02
   r36.4.7→r36.5 upgrade (see Known issues).
2. **Camera always needs `EGL_PLATFORM=surfaceless`** — DISPLAY=:0 and DISPLAY=:1001.0 both fail for nvarguscamerasrc.
3. **Don't use system cv2 from conda** — it's compiled for NumPy 1.x and will crash with conda's NumPy 2.x.
4. **Arduino I2C is always bus 1** — confirmed with `i2cdetect -y -r 1`, shows 0x08.
5. **Always work in the git repo** — `/home/logots/Desktop/Logots_V2/`. The old `logots/` directory is archived.
6. **Never play audio via ALSA `default`/no-device under a NoMachine session** — NoMachine runs
   its own PulseAudio server per session and silently redirects `default` playback to the
   *client* machine's speakers, not the robot's. Always target the named ALSA PCM `"demixer"`
   explicitly (see "Voice assistant" below) and `unset PULSE_SERVER` before any manual ALSA
   testing (`speaker-test`, `aplay`, etc.) from a NoMachine terminal.

## Known issues / next steps
The only known-issues list in the repo (see the note under "Repo structure"). "Open now" is
the current state; "History and details" below it holds each issue's story.

### Open now (checked 2026-12-12)
- **Initiation drives without a limit, and nothing records it running on the robot.** It
  starts by itself at launch when no plants are known. It still drives with `approach_plant`
  (PWM × `duration_s`, open loop), not `traverse`, and the prompt calls several drives in a
  row normal; the off-robot test drove 8 times in a row (~3.3 m). `actions.md` declares
  `duration_s` 0.1..10 s, but `ActionReader._drive()` only floors it at 0. The proposed limits
  (no second drive without an `inspect`, ~3 m per run) are for Or and Asaph to decide
  together. First run on the robot: clear floor, hand on `CLOSE GUI`. Details: "Auto-initiation
  pushed without drive limits".
- **The LLM can't use traverse / rotate / servo yet** (Asaph's side). They passed the live
  test, but `knowledge/actions.md` still lists only `inspect`, `approach_plant`, `speak`,
  `finish`, and `functions.py` writes only the position into the step history, so a `rotate`
  or `servo` would read as "no change". The lines to paste are in
  `docs/v2_architecture/api_spec.txt`, which marks `approach_plant` GOING.
- **Frame API motion fields not built** (Or's side). `api_spec.txt` (2026-11-17) marks
  `fr["traverse"]`, `fr["rotate"]`, `fr["servo"]` NEW, "Or builds it next". Not in
  `logots_ui.py` as of 2026-12-12.
- **Servo moves occasionally drop the I2C link**: 2 of 40 moves after the servo-reset fix
  failed one write; the GUI disconnects for up to 3 s and the servo report says "Arduino not
  connected". Left on purpose. Fixes: retry the write once before `_disc()`, or a capacitor /
  own 5V supply for the servos. Details: "Motion live test, 2026-11-17".
- **No obstacle detection.** A traverse is capped at 2 m per command for that reason;
  `approach_plant` has no distance cap (first item).
- **Position and rotate trust the IMU yaw**, which drifts slowly. Small over minutes (4×90°
  back within 1.2° in the 2026-11-17 floor test, tape 90° = 90°), never measured over a long
  session. Position also assumes the wheels don't slip.
- **Camera has a pink/IR hue**: the IMX219-160 has no IR-cut filter. Needs an M12 IR-cut
  filter (hardware).
- **The listener outlives a crashed GUI**: after a force-kill, `functions.py --listen` keeps
  running the old code until stopped (see "Voice assistant", Shutdown).
- **Not yet tried on the robot**: which mic gain the wake word and Gemma work best with (try
  +10…+20 dB, watch for `CLIP`); colour recording on the Jetson (check the JPEGs are RGB);
  auto-initiation (first item).
- **Smaller**: during a motion, recordings show the nominal `ROT_PWM_FAST`/`TRAV_PWM_FAST`
  in `left_pwm`/`right_pwm`, not the PWM the Arduino applied; `ROBOT_MAX_SPEED_MPS` (the
  position fallback) is an uncalibrated guess; routines beyond initiation (e.g. watering)
  aren't written; the comments in `logots_ui.py`'s tuning block still say "NOT YET RUN ON THE
  ROBOT" and label measured values GUESS.

Closed recently (still in the history below): a servo report arriving before the servos
(fixed 2026-12-12, see the 2026-11-17 entry; not yet run on the robot); motion commands
untested (passed 2026-11-17); the `--listen` message-layout bug from the 2026-10-10 test
(fixed by Asaph in `a8d210c`); open bug #2, the `inspect` loop (not seen since 2026-10-10).

### History and details
- **Motion live test, 2026-11-17 (Asaf on the robot, commit `df747df`) — passed.**
  Reports in `runs/motion_test_*_20261117_*.txt` on the Jetson (gitignored).
  - Raised 29/30, floor 86/88, tape 8/8. Tape: 100 cm drive measured 99 cm (twice), 0.5 cm
    sideways; 90° turn measured 90°. Floor: 4×90° back within 1.2°, out-and-back traverses
    end 0.6 cm from the start.
  - Tuned: `TILT_DIR = -1` (slider up tilted the camera down); `SPIN_COUNTS_PER_DEG` 20 →
    **27.5** (measured 27.2–27.9 on every turn). `SPIN_DIR`, `TRAV_STEER_K`, `TILT_LEVEL_DEG`
    were fine as they were.
  - **Servo moves reset the Arduino** (found here): the encoder counts went back to 0 mid
    servo sweep — the position jumped ~10 cm with the wheels still — and I2C dropped ~1 s.
    Reproduced 1 in 3 rounds of the sweep. Both MG90S run off the Arduino's own 5V regulator;
    starting them at full speed most likely dips it. **Fixed** in firmware:
    `SERVO_SPEED_DELAY` 1 → 10 ms/deg (~100°/s): 0 resets in 40 moves after the reflash.
  - **Follow-up, fixed 2026-12-12 (on the Mac)**: the GUI's servo wait wasn't changed with
    it. `ActionReader._servo()` reports after `0.25 s + travel × SERVO_MS_PER_DEG`, still
    2 ms/deg, so a 90° pan swing was reported at 0.43 s and arrived at 0.9 s, and a 180° tilt
    sweep at 0.61 s vs 1.8 s: an `inspect` right after a `servo` would get a mid-move frame.
    The live test can't see it (it checks the commanded angle; the servos don't report their
    position). `SERVO_MS_PER_DEG` 2 → 12 (10 + 20% margin): the report now comes 0.27–0.61 s
    after arrival, up to 2.4 s for a full tilt sweep. `api_spec.txt` updated to match.
  - **Still open, left on purpose**: 2 of those 40 servo moves still failed one I2C write.
    The GUI disconnects on a single failed write (`_send_motors()`) and reconnects within
    3 s, so the servo report says "Arduino not connected". Cheapest fix if it matters: retry
    the write once before `_disc()`. Proper fix: a capacitor or own 5V supply for the servos.
  - Known limitation of the test: a 10 cm traverse ran at 3.7 cm/s, just under the test's
    4 cm/s floor (short drives are mostly ramp). Not a problem.
  - Gotcha for Claude: `pkill -f '<pattern>'` kills the calling shell too when the same
    command line contains the pattern. Use `pgrep -f '^python src/logots_ui[.]py'` + `kill`.
- **Motion commands (traverse / rotate / servo), written 2026-11-10 — the original first-run
  recipe, kept for a new robot.** Or wrote them on the Mac with the robot in Berlin. What was
  checked: the firmware compiles; `motion.h` reaches its count target against a simulated
  motor model on a PC (sticky wheels, unequal wheels, steer, cancel, watchdog, dead motors);
  the GUI side passes 42 checks against a fake Arduino and fake IMU (rotate with a wrong
  counts-per-degree guess, traverse on a floor that curves, cancel, old firmware, wrong
  direction, all three commands over `:8788`). None of that is a hardware test, and every
  value marked GUESS in the `SPIN_*`/`ROT_*`/`TRAV_*`/`TILT_*` block is a starting point.
  Expect a tuning round, and possibly a firmware fix and a second flash. First run, in order:
  1. `git pull`, then flash `src/firmware/logots_motor_control` from the Mac (Arduino IDE;
     `motion.h` is in the same folder and is picked up automatically). **Until it is flashed
     the wheels can't be moved from the GUI at all** ("Arduino needs the new firmware"),
     since the GUI no longer has free driving; `approach_plant` from the LLM still works.
  2. **Wheels off the floor**, GUI running with `LISTEN=0` (so initiation doesn't start).
     - `FWD 10`: both wheels turn forward, then stop. Badge: `moved +10.0 cm`.
     - `L 15°`: right wheel forward, left backward, briefly. The body doesn't turn while
       raised, so the IMU sees nothing and it ends "still … off after 4 passes": fine here.
     - Nothing moves and it ends "Arduino gave up" → look for `ROT seq=…`/`TRAV seq=…` in
       the Serial Monitor.
     - TILT slider up: the camera should tilt **up**. If it goes down, set `TILT_DIR = -1`.
       If slider 0 isn't level, set `TILT_LEVEL_DEG`.
  3. On the floor, clear space, hand on SPACE:
     - `L 15°`, `L 90°`, `R 90°`. Badge **"turned the wrong way: flip SPIN_DIR"** → set
       `SPIN_DIR = -1`, restart the GUI (no reflash). The terminal prints the measured
       counts/deg on each big pass: put the value it settles on into `SPIN_COUNTS_PER_DEG`
       (the 20 there assumes ~16 cm between the wheels, which nobody measured). With the
       right value most rotations take one pass.
     - `FWD 50` next to a tape measure: distance should be within a couple of cm.
       Watch the heading: if the robot weaves left-right, lower `TRAV_STEER_K`; if it
       curves steadily, raise it. If it veers hard one way at once, `SPIN_DIR` is wrong
       (the steering uses the same sign).
     - Stops short/overshoots by the same amount each time → `ROT_PWM_SLOW`/`TRAV_PWM_SLOW`
       (lower = gentler arrival; the firmware raises it by itself if the wheels stick) and
       the `*_RAMP_*` values. Creeps forward while rotating → raise `ROT_BALANCE_K`.
  4. **Run the live test** (`src/motion_live_test.py`) — this is the acceptance test for the
     feature, and the first thing for Claude to run on the Jetson once the firmware is
     flashed. It plays the LLM's part: publishes each command once on `:8788`, waits for
     the report, and compares it with the IMU heading / encoder position / servo angles on
     `:8787`. GUI running with `LISTEN=0` (the test needs `:8788`), then:
     ```bash
     conda run --no-capture-output -n logots python src/motion_live_test.py --stage raised  # wheels off the floor
     conda run --no-capture-output -n logots python src/motion_live_test.py --stage floor   # 1 m clear all round, ~3 min
     conda run --no-capture-output -n logots python src/motion_live_test.py --stage tape    # asks a person for tape-measure readings
     ```
     Each prints PASS/FAIL per check, exits non-zero on any FAIL, and saves the text to
     `runs/motion_test_<stage>_<timestamp>.txt`. A preflight (GUI up, Real mode, Arduino
     connected, new firmware) runs first and nothing moves if it fails. `floor` stays within
     ~60 cm of the start: servo sweep, rotations of 15/90/45° both ways, traverses of
     10/30/50 cm both ways, 4×90° back to the same heading, and a 400° request that must be
     limited to 180°. It cannot stop a motion (the contract has no cancel): SPACE in the GUI.
     Its limits (3°, 1.5 cm, …, top of the file) are looser than the controller's targets on
     purpose: it answers "does it work", not "is it tuned". What it can't see is whether the
     sensors themselves are right, which is what `--stage tape` is for. On the Mac it was
     dry-run against a fake Arduino only (88/88, and it refuses to move with old firmware).
  5. LLM side: `docs/v2_architecture/motion_commands.md`.
  Not handled: the IMU yaw drifts slowly and a motion trusts it for the seconds it runs;
  there is no obstacle detection (a traverse is capped at 2 m per command for that reason).
  Recordings show the nominal `ROT_PWM_FAST`/`TRAV_PWM_FAST` in `left_pwm`/`right_pwm` while
  the Arduino is moving the wheels, not the PWM it actually applied.
- **GUI starts the listener again, indicators restored (2026-10-31, commit `5351d40`)**: PR #7
  moved voice out of the GUI, which was the right architecture, but one-command startup and the
  status indicators went with it by accident (the auto-start request was posted 4 minutes before
  merge and never built). Both are back with the processes still separate — see "Voice
  assistant". Asaph tested it on the robot the same day and is happy with the listening.
- **Auto-initiation pushed without drive limits — open discussion for Asaph and Or
  (2026-10-31)**: the listener now runs initiation at launch when no plants are known (see "Voice
  assistant"). **It hasn't run on the robot yet**: clear the floor and be ready at `CLOSE GUI` the first
  time. In the Mac test (real GUI, listener, model and `ActionReader`, no motors, a frozen camera
  frame, log `runs/initiation_20261031_120116.log` on Asaph's Mac) it inspected at steps 1 and 4,
  then chose `approach_plant` 8 times in a row, each time saying it needed "one more approach"
  before a final look. That's 10 drives of 2 s, ~3.3 m at the measured floor speed, then the step
  budget ran out and nothing was written. The frozen frame doesn't explain it, since the model
  never looked again after step 4, so it may well happen live. The prompt's "repeat while it
  makes progress" rule (PR #7) counts position change as progress, and decoding is `temp=0` (see
  Open bug #2). There's no obstacle detection. **Proposed and deliberately not built**: refuse a
  second drive in a row without an `inspect`, and cap driving at ~3 m per initiation run. These
  are hard rules on the LLM, which PR #5 avoided on purpose, so Asaph and Or are to decide
  together. The finish path was only tested with initiation stubbed out.
- **Voice replies were silent 2026-10-20 → 2026-10-31, fixed in `a2fad25`**: `1af9463` deleted
  the module-level `_piper_voice = None` while keeping the code that reads it, so every `speak()`
  raised `NameError`. `speak()` swallows errors by design and only printed `[mouth] speak failed`,
  so `--listen` and `--speak` still decided and drove, and the regression test (which checked
  the decision) passed. **When testing voice, check the output for `[mouth]` errors: a correct
  decision doesn't prove the robot spoke.**
- **PR #6 live test (2026-10-10) — full report: `docs/test_report_2026-10-10.txt`.** Tested
  Asaph's modular prompts + `functions.py --listen` voice mode on the real robot. Summary:
  - **Initiation**: 5 runs, all finished on their own with consistent memory files — **open
    bug #2's `inspect` loop never reproduced** (likely fixed by PR #6's "stop repeating → finish"
    rule). But it named the spider plant correctly only 2/5 (once "Dracaena or similar",
    medium — confidently wrong), always drives exactly once for exactly 2 s (copies the
    `actions.md` example; never uses the `N/0.165` formula since it has no distance estimate),
    and that same anti-repeat rule makes it give up after one drive — from 2.5 m it can't
    succeed. Asks for Asaph are in the report.
  - **`--listen`**: hears every word (Gemma transcribes the clips perfectly) but picked the right
    action ~1/7 live, mostly greetings, and once *spoke* "I will move closer" without calling
    `approach_plant`. **Root cause proven**: `mrt_reflective.LlamaCppVisionBrain.ask()` puts
    the audio and the long identity+actions text in ONE user message; the old
    `audio_on_demand.decide()` sends the prompt as a system message and the audio alone. A/B on
    the same 4 clips: Asaph's exact prompt+schema in the old layout → 4/4; as shipped → 1/4;
    dropping the schema doesn't help. **Left for Asaph to fix — by agreement, his code
    (`functions.py`, `mrt_reflective.py`, `actions.py`) was not modified.** **Fixed by Asaph
    in `a8d210c` (2026-10-19)**: the prompt is now a system message and the audio the user
    turn; his A/B clip flipped from `speak` to `approach_plant`.
  - Fixed on our side the same day: `Ears` end-of-speech detection (see "Voice assistant" above).
  - **Test-recipe gotcha**: an empty `--knowledge-dir` now crashes (prompts are assembled from
    `identity.md`, `functions/initiation.md`, `actions.md`). For a fresh initiation test, copy
    just those tracked files (plus `guidelines.md`) into a new dir — no `roster.md`. Press
    `⌖ POS` after hand-repositioning the robot between runs, or positions accumulate. Since
    2026-10-31, start the GUI with `LISTEN=0` for these runs, or `functions.py` can't get `:8788`.
  - Logs/clips from the session are under `runs/` on the Jetson (gitignored), listed in the report.
- **`action_id` collision across separate `functions.py` runs skipped actuation silently —
  FIXED 2026-09-15** (found testing Asaf's `39038cf` "goal-oriented prompt chaining" patch with
  Or, same session): `ActionsEndpoint._next_id` in `src/actions.py` started at `1` fresh every
  time `functions.py` was launched as a new process, but `ActionReader` (in `logots_ui.py`)
  lives inside the long-running GUI process and keeps its `_seen_id` dedup state across every
  `functions.py` invocation. Reproduced live: first `functions.py` run's `approach_plant` got
  `action_id=1` and drove fine; a second `functions.py` run (same GUI still up) also started its
  own counter at `1` for its first actuator action — `ActionReader` saw `action_id=1` again,
  treated it as already-handled, and silently skipped driving. `wait_for_done()` then correctly
  waited the full `DONE_WAIT_S=120s`, got nothing, and (per the same patch's new honest-completion
  behavior) told the LLM the truth ("no completion signal; position unchanged") instead of
  hanging or faking it — so the *symptom* looked like the script being stuck for 2 minutes, but
  the loop itself was working correctly; the actuation call underneath it was just silently
  dropped. Not something Asaf's patch introduced — it was a gap in the actuation wiring from the
  earlier `51f17fb` commit. **Fix**: `ActionsEndpoint._next_id` (src/actions.py) is now seeded
  from `int(time.time() * 1000)` instead of `1`, so ids stay unique across process restarts while
  still monotonically increasing within one run. Verified live immediately after the fix: two
  back-to-back `functions.py` runs against the same still-running GUI (no restart in between)
  both drove `approach_plant` cleanly, no timeout.
- **`functions.py --speak` added 2026-09-15**: each step's `"thought"` is now spoken aloud
  through the robot's speaker via the same Piper/`"demixer"` TTS path as the voice listener
  (`audio_on_demand.speak()`, imported directly). Opt-in flag, off by default so normal/scheduled runs don't pay the
  Piper load + playback latency per step. Verified live: audible and clear on the robot's
  speaker during a full initiation run.
- **Functions-layer actuation (2026-09-15) — live-tested against the real robot today, mixed
  results. Confirmed working, plus two open bugs — one for Or/hardware, one for Asaf/decoding:**

  **Confirmed working end-to-end:** `ActionReader` in `logots_ui.py` polls Asaf's
  `:8788/latest_action`, drives `approach_plant` on the real motors, and reports completion via
  `POST :8788/action_done` — the real contract implemented in his `src/actions.py`
  (`ActionsEndpoint`/`wait_for_done()`), not the `:8787`-frame-field idea floated first (checked
  against `actions.py` and corrected before testing). One full live run drove the robot, posted
  completion, and `functions.py` received and logged it correctly. Also fixed today:
  `LlamaCppBrain._ensure_server()` (`audio_on_demand.py`) now detects and reuses an
  already-running `llama-server` on `:8789` instead of trying to spawn a second GPU-loaded one
  when `functions.py`'s `LlamaCppVisionBrain` starts — needed since the GUI's embedded voice
  assistant already has one up.

  **Open bug #1 (hardware/Or's side) — motor direction, CLOSED 2026-10-03:** motors rewired to
  M1=right/M4=left; the right wheel came up reversed on the new wiring (bench W-test: left
  encoder climbed, right fell). Fixed at the hardware layer by swapping the two leads on the
  right motor's connector, not firmware or software — kept `+PWM = forward` true at every layer
  instead of adding an asymmetric correction in code (see the bench-calibration entry below for
  the full reasoning and the considered-then-reverted `_send_motors()` approach). Retested: both
  `EL`/`ER` climb positive on W. The old PWM-100-turns-right symptom and the original
  `_send_motors()` global sign flip (from the pre-rewiring single-M1/M4 era) are both
  historical at this point — see the "Stiff right motor" entry below for the follow-up bench
  test that found the turning behavior was near-PWM-threshold stiction, not a hardware
  asymmetry at running speed.

  **Open bug #2 (decoding — for Asaf) — the decision loop gets stuck on `inspect_plant`,
  reproduced 6/6 times today.** (Status 2026-12-12: not seen since; all 5 initiation runs of
  the 2026-10-10 test finished on their own, see that entry above. Treated as closed unless
  it comes back.) Reproduced across substantially different conditions — robot far from the
  plant, robot moved close to the plant, `knowledge/actions.md`'s `approach_plant` wording
  varied and then reverted to original, GUI freshly relaunched, and even **sim mode** (where
  each `inspect_plant` call gets a genuinely different replayed camera frame) — `functions.py`
  reliably calls `inspect_plant` for all 12 steps of its budget and never calls `approach_plant`
  or `finish`. Since the image content clearly varies across these runs yet the decision doesn't,
  this looks like a decoding issue rather than a vision/scene issue. Leading theory: both the
  `llama-server` launch (`--temp 0` in `audio_on_demand.py`) and the per-request payload
  (`"temperature": 0` in `mrt_reflective.py`'s `ask_json()`) use fully greedy/zero-temperature
  decoding, deliberately, per an existing comment ("for reproducibility") — small models under
  greedy decoding are known to fall into repetition loops once a pattern (2+ identical
  `inspect_plant` steps) appears in their own growing prompt history. The one run that *did*
  call `approach_plant` did so at step 3, before such a pattern had "set in" — consistent with
  this theory but not proof. NOT changed — `temp=0` was a deliberate design choice and touches
  shared decoding config also used by the voice assistant, so this needs Asaf's call, not a
  unilateral edit from this side. Options worth considering: a small non-zero temperature or a
  repeat-penalty on `llama-server`; a much larger `--max-steps` to check whether it's a
  slow-breaking loop rather than a permanent one; or an explicit prompt-side rule (in
  `knowledge/guidelines.md` or the `STEP_PROMPT` in `functions.py`) against repeating
  `inspect_plant` without new information.

  **To reproduce today's testing:** GUI running with `LISTEN=0`, then
  `conda run -n logots python src/functions.py --knowledge-dir <fresh-dir>` (since PR #6 the
  dir must hold the tracked prompt files but no roster — see the 2026-10-10 entry above; a
  non-empty/default `knowledge/` dir with plants already on the roster makes it skip
  immediately — see `src/knowledge.py`'s `roster_empty()`). Decision log lands at
  `runs/initiation_<timestamp>.log` (gitignored).

  `knowledge/actions.md` is back at its original content (gitignored, untracked — not part of
  this commit). `git status` shows `src/logots_ui.py`, `src/audio_on_demand.py`, `CLAUDE.md`
  modified — reviewed and committed today.
- **Pan/tilt servo random twitch fixed (2026-09-03, commit `c36d94e`)**: servos made small,
  seemingly random jumps every ~0.5s even with unchanged target angles. Root cause was in
  `src/firmware/logots_motor_control/logots_motor_control.ino` — the I2C `onReceive` ISR
  (`receiveEvent()`) ran `sscanf` and several `Serial.print()` calls directly inside the
  interrupt. AVR interrupts don't nest by default, so this held Timer1's compare-match
  interrupt — which the `Servo` library depends on to end each pulse at the correct
  microsecond — blocked long enough to occasionally stretch a pulse, showing up as a twitch.
  Fixed by making the ISR only buffer bytes and set a flag; `parseMessage()` (the
  sscanf/Serial.print work) now runs from `loop()` instead, outside interrupt context. If
  servo/motor jitter reappears, check first whether new code was added *inside* an ISR —
  anything slow in an AVR ISR reintroduces this exact class of bug. Requires reflashing from
  the MacBook (Arduino IDE) to take effect; user confirmed fixed after flashing.
- **Post-upgrade regressions found and fixed (2026-08-02):** the r36.4.7→r36.5 upgrade reset the boot
  loader's `DEFAULT` to `primary` (see Critical rules #1) — broke the camera, fixed via `jetson-io.py`.
  Separately, the mic/speaker went silent (`sd.InputStream` reads exact `0.0` even with real input) —
  **this one is unrelated to the OS upgrade**: comparing `jetson-io.py`'s live pin config against the
  reference screenshot at `/home/logots/Desktop/logots/header_pinouts.png` (May 28) showed pins 12/35/38/40
  (`i2s2_sclk/fs/din/dout`) as `unused`, while the currently-active custom overlay
  (`/boot/jetson-io-hdr40-user-custom.dtbo`) is dated Jun 4 — one day *after* the last known-good mic
  recording (`logots/logots_unified_test.wav`, Jun 3). Best guess: a manual pin edit on Jun 4 (likely when
  adding the Arduino `i2c2` pins) wasn't incremental and dropped the `i2s2` group. Fixed by re-adding
  `i2s2` via `jetson-io.py` → "Configure header pins manually"; user confirmed all sensors working after.
  If audio drops out again, check that live config against `header_pinouts.png` first (copy in the repo:
  `docs/robot1_system/header_pinouts.png`).
- Camera has pink/IR hue — missing IR cut filter on IMX219-160 fisheye. Need M12 IR cut filter hardware.
- Robot is assembled: motors and servos are physically connected to the Arduino and the I2C command flow drives them. **2026-10-03**: the drive motors' built-in JGA25-370 encoders are now wired up, and the motors were rewired to M1=right, M4=left. The right motor is noticeably stiffer to turn by hand, a likely cause of Open bug #1's drift to the right. The Arduino is now powered from the 12V battery through a 9V buck converter, and the shield takes 12V on EXT_PWR (see `src/pinout.txt` §6; the shield's PWR jumper must be off). Encoder counts are read back to the GUI (see "Arduino firmware protocol"). **Task 2 done 2026-10-03**: `PositionEstimator` now uses them in place of the PWM speed model (see "Recording feature" position note above).
- **Bench calibration (2026-10-03), done on the Jetson**: the firmware from commit `fd843bb` is
  flashed, calibration block still at its defaults (`LEFT_MOTOR_DIR=+1`, `RIGHT_MOTOR_DIR=+1`,
  `PAN_DIR=+1`, `PAN_CENTER_DEG=90`) — no reflash was needed:
  - **encoder signs: DONE.** `LEFT_ENC_DIR = +1`, `RIGHT_ENC_DIR = -1` (mirror-mounted motor).
    Confirmed after reflash: both wheels count up when turned forward by hand (Serial Monitor).
  - **motor directions: DONE, fixed in hardware not firmware.** Wheels-raised W test showed left
    climbing (+9523) and right falling (−7419) — right wheel reversed. Rather than flip
    `RIGHT_MOTOR_DIR` (which would've meant a Mac reflash), the two leads on the right motor's
    connector were swapped by hand. Retested: both `EL`/`ER` climb positive on W. Firmware
    `*_MOTOR_DIR` constants and `_send_motors()` are both untouched/symmetric — considered,
    then reverted, a software-side flip in `_send_motors()` in favor of this hardware fix, since
    it keeps `+PWM = forward` true at every layer instead of carrying an asymmetric correction
    in code. Note the encoder's `RIGHT_ENC_DIR=-1` mirror-mount correction is unaffected — it's
    on the separate Hall-sensor signal path, not the motor power leads.
  - **pan: DONE, no change needed.** GUI slider 0 = front, +45 = left — confirmed correct
    against `PAN_DIR=+1`/`PAN_CENTER_DEG=90` defaults.
  - **Coast-down asymmetry observed (expected, not a bug)**: releasing W, the left wheel coasts
    briefly before stopping while the right stops dead. Firmware's `controlMotor()` calls
    identical `RELEASE` on both motors (L293D has no active brake, just floats the terminals) —
    confirmed symmetric in code. The difference is mechanical: the stiff right motor (below)
    has enough friction to stop immediately; the looser left motor coasts on momentum.
- **Pan GUI-limited to ±45° (2026-10-03, `src/logots_ui.py` `_cam_sliders()`)**: slider range
  narrowed from the firmware's full ±90° to ±45° for now (labels `L 45°`/`R 45°`). Firmware
  `PAN_DIR`/`PAN_CENTER_DEG` still accept the full range — this is a GUI-only cap, no
  calibration-block change, revert by widening the slider's `top`/`bot` back to 90.
- **Counts per wheel revolution: MEASURED 2026-10-03** (hand-turn test, 5 full turns each,
  wheels on the ground): left 27907→44337 (Δ16430 / 5 = **3286 counts/rev**), right
  21805→37847 (Δ16042 / 5 = **3208 counts/rev**) — the two wheels agree within ~2.4%, consistent
  with the earlier half-turn tests' "low thousands" estimate. `encLeft`/`encRight` are
  `volatile int32_t` in RAM (no EEPROM) — they reset on any Arduino power-cycle/reset/reflash,
  *not* on GUI reconnect or Sim-mode toggling; at ~3.2k counts/rev, `int32_t` wraps only after
  roughly 670,000 wheel revolutions, not a practical concern. **Task 2 done 2026-10-03**: fed
  into `PositionEstimator` (with wheel diameter 2.78in, bench-measured) in place of the PWM
  speed model — see "Recording feature" position note and `src/logots_ui.py`'s
  `PositionEstimator`.
- **Encoder-based `PositionEstimator` validated live on the floor (2026-10-03)**: drove the
  robot via the real `ActionReader`/`:8788` `approach_plant` path (not a side-channel — the
  same contract `functions.py` uses) for two ~1m straight-PWM (150/150) runs. Model's computed
  straight-line start→end displacement vs. a physical tape measurement: run 1 wasn't measured
  (no start mark); run 2 — model said **108.3 cm**, measured (average of the two wheels'
  tracks, left 101cm/right 111cm, since the path curved — see below) **106 cm** — **~2%
  high**, a good match given the hand-measured wheel diameter. No constant changes made; this
  is validation, not recalibration.
  - **New finding — floor-load curving, not seen on the raised-wheel bench test**: both runs,
    at equal L=R=150 PWM the whole time, curved substantially instead of driving straight
    (heading drifted ~33-40° over ~6s). The bench test (wheels raised, no load) found the two
    motors roughly speed-matched (ratio 0.958) — this says there's a real asymmetry that only
    shows up under the wheels' actual floor load (weight distribution, tire contact, or the
    stiff right motor behaving differently loaded vs. free-spinning). The position *model*
    handled this correctly regardless (it integrates heading every tick, so a curved path is
    still tracked accurately — confirmed by the measurement match above) but the robot itself
    doesn't drive straight on an equal-PWM command. Worth a future closed-loop straight-drive
    fix (e.g. trim one side's PWM, or steer off the gyro) if driving straight matters for a
    task — not done here, out of scope for this session.
- **Gyro-assisted straight-line trim, added 2026-10-03** (`src/logots_ui.py`,
  `_straight_trim()`/`STRAIGHT_KP`/`STRAIGHT_KI`/`STRAIGHT_I_MAX`/`STRAIGHT_MAX_TRIM`): fixes
  the curving above in software rather than chasing the mechanical cause. Called from
  `_send_motors()` — the single choke point every drive command passes through (joystick,
  keyboard, and `ActionReader`'s autonomous `approach_plant`) — so it applies automatically
  everywhere, with no caller changes. **Since 2026-11-10 it only matters for `approach_plant`**:
  the joystick and hold-to-drive keys are gone, and during a `Mover` motion the wire carries
  0,0 (the firmware owns the wheels; a traverse holds its heading with the S steer instead). Whenever the commanded PWM is equal and nonzero (a
  "drive straight" command), it locks the IMU yaw at that moment and each tick applies a PI
  correction (P on the current heading error, I on the error accumulated over time, to kill
  the P-only controller's steady-state residual) by trimming one wheel down and the other up
  — **only on the bytes actually sent over I2C**; `self.left_pwm`/`right_pwm` (what
  `PositionEstimator`'s PWM fallback, the CSV, the frame API and `ActionReader` all see) stay
  exactly as commanded. Any turn (unequal PWM) or stop passes through untouched and drops the
  lock, so a fresh straight segment always starts clean.
  - **Live-tuned on the floor, 2026-10-03**: uncorrected drift was ~5.6°/s (see the curving
    finding above). First sign guess for which wheel to trim was backwards (positive feedback
    — a 4s drive swung heading +83° instead of holding it); flipped, `STRAIGHT_KP=3.0`
    (P-only) then held drift to ~1.4°/s, reproduced twice (+5.6°, +5.45° over separate 4s
    runs). Tried doubling to `KP=6.0` to tighten further — went unstable instead (+133° in 4s,
    worse than uncorrected) — reverted. Added a small integral term instead
    (`STRAIGHT_KI=0.4`, anti-windup clamped at `STRAIGHT_I_MAX=40`) without touching `KP`,
    which got a 4s run down to +3.87° without instability; the integral needs more time to
    fully wind up, so longer drives should tighten it further. Current settings are a
    deliberate compromise (user confirmed "good as it is") — **don't raise `STRAIGHT_KP`
    without adding tick-by-tick error/trim logging first**, since the instability may be
    partly the IMU being noisier while actually driving (motor electrical
    noise/vibration) than at rest — confirmed rock-solid stationary (0.04° drift over 7s) —
    which a higher P gain would amplify.
  - This does not make driving perfectly straight (small residual lean remains, visually
    confirmed — "right wheel slightly in front of the left") but is a 4-5x+ improvement over
    uncorrected, and works transparently for autonomous `approach_plant` calls exactly as it
    does for manual joystick/keyboard driving.
- **Encoder-based `PositionEstimator` + straight-line trim validated together on real
  autonomous drives, 2026-10-03**: drove the robot via the actual `ActionReader`/`:8788`
  `approach_plant` contract (not a side-channel), with camera frames pulled before each drive
  purely as a safety check (never for distance measurement — physical tape/tile measurements
  were used for that, per the user's instruction). One ~1m run: model computed 108.3cm
  straight-line displacement; physical measurement (average of the two wheels' tracks, which
  differed — 101cm/111cm — since the path curved) was 106cm, a **~2% match**. Confirms the
  bench-measured wheel diameter/counts-per-rev are accurate enough for this model, and that
  the position math correctly integrates a curved (not just straight) path.
- **GUI FPS regression found and fixed, 2026-10-03** — the position map redesign (above)
  initially dropped the live FPS readout from its normal ~10/10 to ~5/10, then ~7.8/10 after a
  partial fix, confirmed fully fixed (~9.7/10) after the real cause was found. In order:
  1. `IMUReader`'s sampling loop (`src/logots_ui.py`) had **no rate limit at all** — no
     `time.sleep()` anywhere in its `while` loop — so it span as fast as the I2C bus allowed
     (likely 1000s of Hz), continuously pegging a CPU core. Capped to ~200Hz
     (`time.sleep(0.005)`), still far faster than the Madgwick filter or the 10Hz capture tick
     need. This alone only took FPS from ~5.3 to ~7.8 — a real fix (this loop looks
     pre-existing, not new today) but not the dominant cause of today's specific regression.
  2. **The actual dominant cause**: `_draw_pos_map()` called `cv.delete('all')` then rebuilt
     every grid line/label/trail/arrow from scratch each call — and this runs inside `_loop()`,
     the same function the FPS readout times. Benchmarked in isolation: `canvas.create_text()`
     specifically cost ~4ms *per call* on this system (not line or polyline items — those were
     cheap, ~0.3-2ms for the same count) — 16 grid labels recreated every tick cost ~65ms,
     nearly the entire 100ms/tick budget, on its own explaining almost all of the FPS drop.
     **Fixed** by rewriting `_position_map()`/`_draw_pos_map()` to pre-create a fixed pool of
     canvas items once (10 gridlines + 10 labels per axis, trail, arrow, dot, origin marker)
     and update them in place each redraw via `coords()`/`itemconfig()` (toggling `state`
     'normal'/'hidden' for the currently-unused pool slots) instead of delete+recreate —
     benchmarked at ~0.3ms for the same 16-label update, a ~200x improvement. No functional
     change to what's drawn, confirmed via screenshot (grid, trail, and arrow all render
     identically to the delete/recreate version, just far cheaper).
  - **Lesson if this class of bug shows up again**: on this system, `tkinter.Canvas`
    `create_*` calls (especially `create_text`) are fine for one-time setup but far too slow
    to call repeatedly inside a hot per-tick loop — always pre-create canvas items once and
    update them via `coords()`/`itemconfig()`/`state` instead.
- **Position map layout bugs found while diagnosing the above, both fixed, 2026-10-03**: the
  200px map (enlarged from 118px — see the map redesign entry above) was being **clipped**, not
  failing to draw — found via `gnome-screenshot` on the Jetson's `:1001.0` display (raising the
  right window first with a small `python-xlib` snippet, since multiple windows can occupy that
  display under NoMachine). `p_ctrl` (the DRIVE & CAM panel, `_main_panels()`) has a
  hard-coded `width=LW,height=TH` with `pack_propagate(False)`, so its content doesn't auto-grow
  the panel — it just silently overflows past the fixed boundary and gets cut off. The map's
  column (pan/tilt sliders + the enlarged map, beside the 244px-wide joystick) needed both more
  height and more width than the old `TH=310`/`LW=375` had. Grown to `TH=430`/`LW=480` (confirmed
  by screenshot: full grid -3..3 both axes, origin crosshair, and the heading arrow all visible).
  `p_audio` shares `LW` and `p_imu` shares `TH` for grid symmetry, so they're a little roomier
  now too — cosmetic only, no functional change there. Also enlarged the heading arrow itself
  (14px/width 2 → 24px/width 3, `arrowshape=(10,12,5)`) since it was hard to spot against the
  bigger canvas even once it was actually visible.
- **Stiff right motor — quantified and closed out (2026-10-03)**: ran a direct I2C bench script
  (bypassing the GUI, same protocol as `_send_motors()`/`_read_encoders()`) to ramp PWM per
  wheel and time encoder counts, wheels raised:
  - **Minimum starting PWM: 65 for both wheels** (right showed a little creep — 4-7 counts — at
    PWM 35-55 before properly turning at 65; left jumped cleanly straight to 65).
  - **Speed at PWM 150, both wheels, 2s**: left 2847 counts/s, right 2973 counts/s — ratio 0.958
    (right if anything slightly *faster*, roughly matched within ~4%).
  - **Conclusion**: no real sustained speed/torque asymmetry between the wheels at running
    PWM. The earlier PWM-100 right-turn drift and the coast-down asymmetry (left coasts, right
    stops dead) are both more likely a near-threshold stiction effect (PWM 100 is close to the
    65 minimum, where small per-wheel differences in exactly when static friction breaks can
    swing the heading) than a hardware defect. **Next**, now that direction is fixed in
    hardware too: retest straight-line driving at a higher PWM (200+) — if it still drifts
    there, look at alignment/weight distribution instead of the motors. (Superseded: since
    2026-11-10 `traverse` holds the heading with the IMU steer; 2026-11-17 tape test: 0.5 cm
    sideways over 100 cm.)
- Staging layer CSV + sim mode + frame API done (Asaph can develop off-robot against `logots_api.get_latest_frame()`). The decision layer exists as Asaph's `functions.py` (initiation + `--listen`, see "Voice assistant"); routines beyond initiation (e.g. watering) are not written yet.
- Color recording not yet exercised on the Jetson (grayscale→color change verified on Mac only) — record a short session next time on the robot and confirm the JPEGs are RGB.
- The capture loop is **drift-compensated**: it waits `PERIOD_MS` minus the time the tick's work took, so the actual rate tracks `TARGET_FPS` (default **10 Hz**, set in `logots_ui.py`) as long as the per-tick work fits inside the period. The header shows a live `FPS:actual/target` readout (green within 10% of target, amber below) — run on the Jetson and, if it can't hold green, set `TARGET_FPS` just under the sustained value. The camera runs at `CAMERA_FPS` (default 15, down from the sensor's 30) since the loop only keeps the latest frame; if `nvarguscamerasrc` rejects that framerate for its sensor mode, raise it or drop frames downstream with a `videorate` element. Recordings are timestamped, so sim playback is unaffected by the exact rate.
- **`ROBOT_MAX_SPEED_MPS` is now a fallback-only constant (2026-10-03)**: `PositionEstimator`'s primary model uses encoder counts for distance (see "Recording feature" position note), so this PWM-speed guess only matters on the rare tick where the encoder read-back fails. Calibrating it is no longer a blocker for `pos_x`/`pos_y` accuracy — if it's ever worth tightening, drive a known distance at full PWM for a known time and set the constant to `distance/time`. Position still assumes no wheel slip and drifts with IMU yaw drift over long sessions.
