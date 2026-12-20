# 492 T-Shirt Cannon: Design Notes (2026 Refresh)

Purpose: a complete, self-contained source for writing the main design document / PowerPoint design deck. It records
what the robot is, how the software works, how to operate and tune it, and what is still open.

How to read it:
- **[Code]** comes from this repository (verified against source on the `dev` branch).
- **[Deck]** comes from the project PowerPoint ("T-shirt project notes").
- **[Email]** comes from the Nov/Dec 2026 team email thread (Eric Nelson, Michael Tsang, Wynston Su, Aaryaman Chopra).
- **TBD** means nobody has measured or decided it yet. Do not present a TBD value as fact.

---

## 1. Project overview

- Robot: Titan Robotics (FRC 492) T-shirt cannon. A triple-barrel pneumatic launcher on a differential (west-coast)
  drive base. Each barrel has its own valve and fires a pulse of air from a shared tank. [Deck][Code]
- 2026 goal: refresh the 2023 robot as a fall mechanical/training project, make it demo-ready before the holiday
  break, and document where we leave off for future upgrades. [Email]
- Software repository: `trc492/FrcTShirtCannon` on GitHub. Work happens on `dev`; reviewed and tested code is pulled
  into `main` through a pull request. [Email] The 2014/2023 code was in Mercurial and was migrated to GitHub; the
  most recent previous code found was from 2022 (RoboRIO + Xbox controllers). [Email]
- Software base: the TRC FRC framework (`trclib` platform-independent library plus `frclib` WPILib layer, both git
  submodules), on WPILib 2026, team number 492, Java. [Code]

### 1.1 2026 goals (deck slide "Goals for 2026")
- Fit in the trunk of a Tesla or SUV (under 22 inches tall).
- Wheels that are kind to wood gym floors (pneumatic tires).
- Fits through a door, or bumpers are easy to remove.
- Triple-barrel shooter.
- Pneumatics charged from a tank, so there is no waiting for a compressor.
- Tank solidly secured; regulator secured and protected.
- Tilt controlled with an absolute encoder, and able to be back-driven for shipping.
- Avoid PVC in pressure areas.
- Analog pressure gauges plus an electronic pressure sensor.
- Indicator to keep students from walking in front of the cannon when armed (lighted streamers, sounds, warning
  light).
- Pretty bumpers with the 492 logo; logo side panels; extra credit for lighting.
- Create a document for use, with design backup info (this document feeds that).

### 1.2 History (deck)
- **2014:** first build. Triple-barrel shooter with wood sides on a small FTC-sized mecanum base ("nanobot"). Old NI
  control system, digital sidecar used for pulse activation. Would fit in a car trunk. Two batteries (one drive, one
  pneumatic charge). Needed several minutes to charge: compressor plus Clippard valve at about 100 psi into a 1.5
  gallon accumulator at about 60 psi. Charging was a mechanical switch and relay with no software control. Used in
  the WIT basement; shirts and wheels got greasy from the floor.
- **2023 refresh:** moved the superstructure onto a pneumatic west-coast drive base (nice for gym floors). The
  pulse-shoot action needed new electronics and "eventually worked pretty well" launching shirts across the field at
  the Redmond shop. Obtained a bag of SWA and Boeing shirts (not used yet). The design was too tall for transport.
  Pneumatics were then controlled from software, but charging took a long time. The software repository was created.
- **2026:** this refresh (tank-charged pneumatics, absolute-encoder tilt, limit switches, pressure sensing).

---

## 2. Hardware

### 2.1 Electrical architecture
Components and where they connect. [Code] unless noted.

| Item | Connection |
|------|-----------|
| roboRIO | Main controller |
| Drive motors (2, left and right) | REV SPARK MAX on CAN IDs 3 (left) and 4 (right). Both configured inverted (carried over from 2023 code; verify direction on the robot) |
| Tilter motor | CTRE Talon SRX, CAN ID 7 |
| Pneumatics Control Module (PCM) | Optional CTRE PCM, CAN ID 30, for the compressor. Disabled with `usePcm = false` |
| PDP/PDH | CAN ID 31 (code support exists but `usePdp = false`) |
| IMU | NavX on the roboRIO MXP SPI port |
| Cannon valves (left, middle, right) | roboRIO relay channels 0, 1, 2 through the FET driver board |
| Tank pressure sensor | roboRIO analog input 3 |
| LEDs | Addressable strip, PWM channel 9, 60 LEDs (planned; `useLED = true`) |
| Tilter encoder | CTRE Mag Encoder on the Talon SRX encoder input (via the combiner/ribbon, see 2.4) |
| Tilter limit switches | Lower and upper, on the Talon SRX limit inputs (via the combiner/ribbon) |

CAN termination: the roboRIO has a 120 ohm terminator by default. Disable the terminator on the PDM and place a
120 ohm terminator at the tilt Talon. [Deck slide 7]

Parts that can be ordered per the deck: roboRIO, PDP, left and right SPARK, tilt Talon. [Deck]

### 2.2 Valve control: FET driver board and relay outputs
- The valves are sprinkler valves. They may draw more current than the PCM can supply, so they are driven by a
  4-channel MOSFET driver board (F5305S based), not by PCM solenoid outputs. [Deck][Code comment]
- Board (deck slide 13): optocoupler isolated input and output; input signal 4 V to 20 V at about 5 mA; output 3.7 V
  to 27 V, up to 10 A per channel; diodes added on the back of the board. Three of the four circuits are used, to
  provide de-spiked 10 A pulses. [Deck]
- Why relay outputs: the board needs more than 3.3 V to turn on. roboRIO DIO pins have passive pullups to 3.3 V until
  configured, which could false-trigger on a power cycle. The roboRIO relay ports have a 40 k ohm pulldown, so the
  FWD (or REV) line is expected to stay at 0 V through power-up and power-down and only assert when software commands
  it. [Deck] **TBD: verify on the robot that no valve opens during power-up/power-down/enable transitions.**
- Driving the FET board from PCM channels inverts the valve (energized closes it), which is another reason the relay
  outputs are used. [Code comment]
- Software uses `Relay.Direction.kForward` on channels 0 (left), 1 (middle), 2 (right). [Code]
- Open question: which relay line (FWD or REV) and channel goes to which pin of the FET board. A wiring table is still
  needed. [Deck] A nicer project box for the controller was also suggested. [Deck]

### 2.3 Pneumatics
- When `usePcm` is enabled, the compressor uses the PCM's digital pressure switch to refill the tank. The code creates the
  `Compressor` explicitly (`CTREPCM`, CAN ID 30) and calls `enableDigital()`; no PCM solenoid is allocated, so without
  this the PCM would never be created and the compressor would never run (the 2023 code allocated a dummy pneumatic
  channel for the same reason). [Code]
- Tank pressure measured by an analog sensor on AIN3: `psi = (V - 0.5) * 50`, which matches the REV analog pressure
  sensor (0.5 V to 4.5 V, 0 to 200 psi). [Code] Mechanical analog gauges are also planned. [Deck]
- **Open question (Mike):** the emails mention both a compressor-filled tank and a CO2 tank / shop air. Decide whether
  both are supported and document the plumbing for each. [Email]
- TBD (mechanical): tank volume, regulator setting, working pressure, barrel size and valve model. These were not in
  the materials I had.

### 2.4 Tilter mechanism
- Tilts the whole barrel assembly. Driven by a Talon SRX. The tilt arm has a 3 inch offset with a gear ratio; at that
  geometry the motor current was estimated at about 3 A, and held continuously (60 W) it would heat the motor.
  Power needs to be assessed under real load. [Deck slide 6]
- Weight and center of gravity of the assembled shooter mechanism still need to be assessed. [Deck]
- Current draw is expected to **rise as the barrels tilt up** because the shooter head's center of gravity shifts and
  the bungee cords stretch. [Email]
- Encoder: CTRE Mag Encoder mounted on the shooter barrels, so the ratio is 1:1 (`GEAR_RATIO = 1.0`), 4096 counts per
  revolution. It is used in absolute mode: at startup the quadrature counter is synced to the absolute reading, so no
  zero calibration is needed. For the absolute reading to be unique the whole tilt travel must be less than one
  encoder revolution, and the absolute zero crossing must be comfortably outside the valid travel. [Code][Email]
- Limit switches: Thrifty magnetic (hall effect) switches, **normally open, closing at the end of travel** (the team
  often wires switches normally closed, but these are normally open). Software is configured with
  `LIMIT_SWITCHES_NORMALLY_CLOSED = false`. The magnets must be taped onto the robot once the up and down range is
  decided. [Email][Code] Limit switches wired to a Talon SRX must be explicitly enabled in firmware; confirm in Phoenix
  Tuner X after robot initialization. [Email]
- Encoder and both limit switches are ribboned together through a combiner circuit into the Talon. [Email][Deck]
- Direction convention: negative Talon output tilts up and positive Talon output tilts down with `MOTOR_INVERTED = true`.
  The upper switch is on the Talon reverse limit input and the lower switch is on the forward limit input.
  `setLimitSwitchesSwapped(true)` maps the dashboard indicators to those inputs. **TBD: confirm on the robot.** [Code]

### 2.5 Drive base
- Differential (west-coast) drive, pneumatic tires. [Deck][Code] Two SPARK MAX controllers (left, right). [Code]
- Dimensions including bumpers: 34.5 in wide by 37.0 in long. Wheel base 23.25 in wide by 25.625 in long. [Code]
- Drive motor odometry: 2.2421 inches per motor revolution. [Code]
- Max velocity 172.9 in/s, max acceleration 799.1 in/s^2, max turn rate 562.5 deg/s. [Code, carried from 2023]
- Drive ramp rates are set to soften starts. [Code] Gyro assist is off. [Code]

### 2.6 Indicators and safety lighting (planned)
- LED strip on PWM 9 (60 LEDs) to show charging and shooting state; `useLED` is enabled in code because Wynston plans
  LEDs. [Email][Code] Warning light/streamers/sounds to keep people from standing in front of the cannon are a design
  goal. [Deck] The LED indicator behavior itself is still template code. TBD.

---

## 3. Software architecture

### 3.1 Layout [Code]
- `src/main/java/teamcode`: season code. `Robot`, `RobotParams`, `FrcTeleOp`, `FrcAuto`, `FrcTest`, `FrcDisabled`,
  `subsystems/` (`Tilter`, `Cannon`, `DriveBase`), plus template leftovers (`autotasks`, `autocommands`, `vision`,
  `indicators`).
- `trclib` and `frclib` are git submodules, pinned to specific commits. Do not edit them in this repo.
- `RobotParams.Preferences` has on/off switches per feature (for example `useTilter`, `useCannon`, `useDriveBase`,
  `usePressureSensor`, `useLED`, `useVision`, `usePdp`). Vision is off. Autonomous and vision code is template code
  that could be removed. [Code][Email]
- Subsystems extend `TrcSubsystem` and publish status to the dashboard through `FrcDashboard`.

### 3.2 Dashboard
Elastic Dashboard layout is saved in `elastic-layout.json` (tabs Preferences, FMSInfo, Dashboard, Tune Subsystems,
Subsystems, DriveBase, **Tilter**, **Cannon**, Vision, Autonomous, TeleOp, Test). Per-subsystem status only updates
while that subsystem's `ShowStatus` toggle is on (default on). [Code]

Tilter keys (`/SmartDashboard/Tilter/...`): `ShowStatus`, `Position` (degrees), `Target`, `Power`, `Current` (amps),
`EncoderCounts`, `LowerLimitActive`, `UpperLimitActive`.

Cannon keys (`/SmartDashboard/Cannon/...`): `ShowStatus`, `Pressure` (psi), `PressureOk`, `CompressorRunning`,
`PressureSwitchLow` (true means the tank is below the PCM switch threshold, so the compressor should run),
`CompressorCurrent` (amps, published but not on the layout), `LeftCannonFiring`/`MidCannonFiring`/`RightCannonFiring`
(published but not on the layout, because a 0.2 s pulse is shorter than the dashboard update), `FireStatus` (text:
`Ready`, `Fired`, `Fired (override)`, or `Fire blocked: pressure X psi`, reverting to `Ready` after 2 s).

### 3.3 Tilter subsystem (`Tilter.java`) [Code]
Parameters (all in `Tilter.Params`):

| Parameter | Value | Note |
|-----------|-------|------|
| Motor | Talon SRX, CAN 7, brake mode, voltage compensation on | `MOTOR_INVERTED = true`, `ENCODER_INVERTED = true` |
| Limit switches | enabled, normally open | `LIMIT_SWITCHES_NORMALLY_CLOSED = false` |
| Encoder | Mag Encoder, 4096 CPR, ratio 1:1 | −0.0879 deg per Talon count so the angle increases as the tilter rises |
| PID | kP 0.5, others 0, tolerance 1.0 degree | currently **software PID**; Mike recommends **hardware PID** tuned in Phoenix Tuner X (TBD decision) |
| Absolute range | `ABS_RANGE_LOW = 0`, `ABS_RANGE_HIGH = 4095`, `ABS_CROSS_ZERO = false` | TBD: measure at the two travel ends |
| `ENC_ZERO_OFFSET`, `POS_OFFSET` | 0.0, 0.0 | TBD: determine on robot |
| Range | `MIN_POS = 0`, `MAX_POS = 45` degrees | placeholders; per Eric 45 degrees is max range |
| Presets | 0, 30 (shop), 45 degrees; tolerance 2 degrees | 30 degrees is for shop testing without hitting the ceiling |
| Power limit | 0.3 | applies to manual tilt and preset moves |
| Current limit | 10 A holding, limit starts above 15 A for 0.5 s | placeholder until current is benchmarked |
| Soft limits | **disabled** | enable only after offsets are known; the Talon enforces them in all modes, so wrong values lock the tilter |

Behavior:
- Manual tilt: right trigger tilts up, left trigger tilts down, scaled by the power limit. The triggers command power
  only while they are in use (and once on release to stop); this prevents the idle 0 power command from cancelling a
  preset move.
- Presets: D-pad up/down moves to the next higher/lower preset using position control with the power limit.
- `resetState()` moves to `MIN_POS`.
- No zero calibration is needed (absolute encoder).

### 3.4 Cannon subsystem (`Cannon.java`) [Code]
- Three relay outputs (left, middle, right) plus the PCM compressor.
- **Pulse firing:** a fire command opens that barrel's valve for a fixed time then closes it (timer in `FrcRelay`).
  Normal pulse **0.2 s (200 ms)**. Override ("high power") pulse **1.2 s (1200 ms)**, selected by holding the driver
  AltFunc (left bumper). The override is the successor of the old "button 6 high power mode", where the valve opens
  longer. Whether the old "extra power mode" should be kept is an open question from Eric. [Deck][Email]
- `cancel()`, `resetState()` and the constructor all close every valve, so Back (Cancel All) closes them. TBD: confirm
  valves also close on robot disable (verify on the robot).
- **Pressure check (optional):** if `MIN_PRESSURE_CHECK_ENABLED` is true and the tank pressure is below
  `MIN_FIRE_PRESSURE`, a fire command is refused and `FireStatus` explains why. Currently **disabled** (and the
  threshold, 40 psi, is a placeholder), because an unplugged analog input reads about 0 V and would block all firing.
  Enable it only after the sensor is verified. [Code][Email: "maybe don't shoot unless some minimum pressure"]

### 3.5 Drive base subsystem [Code]
Differential drive using the framework's drive base with a NavX IMU. Drive mode default: Arcade; orientation default:
Robot. Pure pursuit and PID drive parameters exist from the 2023 port; they are not used in teleop.

---

## 4. Operation

### 4.1 Controller map (Xbox, driver controller on USB port 0) [Code]

| Input | Action |
|-------|--------|
| Left stick Y | Drive forward/back |
| Right stick X | Turn (arcade drive; stick inputs use exponential scaling for fine control at low values) |
| Right trigger | Tilt up (power) |
| Left trigger | Tilt down (power) |
| D-pad up / down | Tilt to next higher / lower preset |
| X | Fire **left** barrel |
| Y | Fire **middle** barrel |
| B | Fire **right** barrel |
| Left bumper (hold) | AltFunc: makes fire buttons use the long (override) pulse |
| Right bumper (hold) | Slow drive (drive scale 0.2, turn scale 0.2; normal 1.0 and 0.75) |
| Back | Cancel all (closes valves, stops tilter); also zero-calibrate unless AltFunc is held |
| Start | Relocalize (vision template; not used on this robot) |
| A, D-pad left/right | Unused |

An operator controller (port 1) exists in code but `hasOperatorGameController` is false.

### 4.2 Old Sidewinder/joystick map (2014 to 2023) for comparison [Deck]
- Fire: buttons 4, 3, 5 = left, middle, right (thumb buttons on the third joystick).
- Safety: hold button 7 while pressing a fire button to fire that barrel (Mike's note).
- High power: hold button 6 with a fire button; the valve opens longer.
- LEDs: button 11 toggles lights (solid or flash, per Mike), button 10 cycles colors (default none/black).
- Tilt: forward/back axis of the third joystick.
- Drive: first joystick forward/back (and twist, needing a Sidewinder); per Mike the left stick crabbed in x and the
  right stick did y and twist. (The original notes and Mike's corrections disagree, so treat this as approximate.)

### 4.3 Differences to call out in the new document
1. **No fire-arm/safety button.** The old robot required holding button 7 to fire. Today a single X/Y/B press fires.
   Decide whether to add an arm button (recommended before public demos).
2. LED color/mode buttons are not mapped.
3. Tilt moved from a joystick axis to triggers, and presets were added.
4. "High power" moved from button 6 to the left bumper (AltFunc).

### 4.4 Theory of operation (what happens on a shot)
1. Compressor fills the tank (PCM digital switch). Pressure shows on the dashboard.
2. Driver drives and tilts to the desired angle (manual or preset).
3. Driver presses X/Y/B (optionally holding the left bumper for override).
4. Software checks the optional minimum-pressure condition, then energizes that barrel's relay for 0.2 s (1.2 s on
   override). The FET board switches the 12 V valve for that time; the valve opens, releasing a pulse of tank air
   behind the shirt, then closes.
5. Distance depends on pressure, pulse length, tilt angle and how the shirt is packed. Mike expects poor repeatability
   (fold, stuffing, how far it is pushed in), so a shooting table is possible but may not be consistent. [Email]
   Benchmark distance versus pulse and pressure during testing.

---

## 5. Setup, tuning and bring-up procedure

### 5.1 Working with the code
- Always `git fetch` before making changes, work on `dev`, and commit and push so everyone is synchronized. Reviewed,
  tested code goes to `main` by pull request. [Email]
- Build with `./gradlew build` (or compile only with `./gradlew compileJava`); deploy with the standard WPILib
  GradleRIO deploy. Team number 492.
- Update submodules with `git submodule update --init --recursive`.

### 5.2 Tilter bring-up (proposed order)
1. With the robot disabled, open Phoenix Tuner X: confirm the Talon sees the Mag Encoder and that both limit switch
   inputs are enabled and normally open; manually trigger each switch and confirm it reads active.
2. Move the tilter by hand to the lowest and highest positions; read `Tilter/EncoderCounts`. Record the absolute
   readings. Set `ABS_RANGE_LOW`, `ABS_RANGE_HIGH`; check whether the reading wraps through 0 (set `ABS_CROSS_ZERO`).
   The wrap point must be well outside the valid travel.
3. Pick the angle reference (what is "0 degrees"/"45 degrees") with the mechanical team. Set `ENC_ZERO_OFFSET` and
   `POS_OFFSET` so the dashboard `Position` reads that angle. Set `MIN_POS`, `MAX_POS`. Rebuild the preset array.
4. Position the magnets so each limit switch closes just beyond `MIN_POS`/`MAX_POS`.
5. Drive up slowly with a low power limit and confirm the reverse limit stops upward motion. Confirm the forward
   limit stops downward motion and each switch allows travel away from its magnet.
6. Enable soft limits (`setSoftPositionLimits(MIN_POS, MAX_POS, true)`).
7. Benchmark current: sweep the full range up and down, watch `Tilter/Current` (and the graph). Set the holding and
   trigger current limit with margin and confirm the tilter still lifts the head at the top of its range.
8. Tune the position PID using the Tune Subsystems tab in Test mode (or hardware PID in Phoenix Tuner X). Target
   tolerance is 1 degree.

### 5.3 Cannon and pneumatics bring-up
1. Verify with the robot enabled/disabled and power cycled that no valve opens unexpectedly.
2. Check each valve fires the right barrel (X left, Y middle, B right).
3. Verify the pressure sensor against the analog gauge. Confirm `Pressure`, `PressureSwitchLow` and
   `CompressorRunning` behave consistently while the compressor fills.
4. Choose the minimum fire pressure and enable `MIN_PRESSURE_CHECK_ENABLED`.
5. Test matrix (planned for Saturday): CO2 tank installed versus shop air, pulse length (normal and override), tank
   pressure, tilt angle, and firing distance. Record results in a table. [Email]

---

## 6. Status at hand-off (as of the dev branch, December 2026)

Done in software:
- Tilter: absolute-encoder setup, limit switches enabled (normally open), presets at 0/30/45, Talon current limit
  config, D-pad preset control.
- Cannon: relay-driven pulses, compressor, pressure display, optional minimum-pressure fire check, fire status.
- Elastic dashboard tabs for Tilter and Cannon.

Not done / needs the robot:
1. Measure `ABS_RANGE_LOW/HIGH`, `ABS_CROSS_ZERO`, `ENC_ZERO_OFFSET`, `POS_OFFSET`, `MIN_POS`, `MAX_POS`; then
   enable soft limits and rebuild presets.
2. Confirm limit switch wiring and motion on the robot (reverse = upper, forward = lower).
3. Benchmark tilter current through the range; set current limit and holding points.
4. Decide hardware vs software PID for the tilter (Mike recommends hardware).
5. Verify pressure sensor, set minimum fire pressure, enable the check; verify relay outputs do not false-trigger.
6. Decide on a fire-arm safety button and the armed indicator (lights/sound).
7. Resolve CO2 tank versus compressor plumbing; document it.
8. Possible clean-up: remove template autonomous/vision/auto-task code; implement LED behavior.
9. Optional ideas: AprilTag/Limelight aiming (drive base would turn to aim; no turret), and a shooting table (tilt and
   pulse length to distance), noting the repeatability concern above. [Email]

## 7. People and roles
- Eric Nelson: coordinates the mechanical subteam and the project; wrote the programming task list and test plan.
- Michael (Mike) Tsang: reviews the code and set the repo protocol (`dev` branch, then pull request to `main`).
- Wynston Su: student programmer; drove Wednesday's testing, tilt and motors working.
- Aaryaman Chopra: student programmer; code and documentation.
- Others on the thread: Noah Fang, Gail Cell (roles not stated in the emails).

## 8. Source documents
- Project deck: "T-shirt project notes" (history, goals, electrical notes, controls notes).
- Email thread "T-Shirt Cannon - Programming Support / Saturday Programming Prep" (Nov 16 to Dec 18, 2026).
- Repository: `trc492/FrcTShirtCannon`, branch `dev`.
