# T-Shirt Cannon Design Notes (2026 refresh)

Source for the design deck write-up. Values marked **TBD** must be measured or decided on the robot.

## Controller map (Xbox, driver controller on port 0)

Replaces the old Sidewinder joystick map (buttons 3/4/5 fire, 7 safety, 6 high power, 10/11 LEDs, joystick Y tilt).

| Input | Action |
|-------|--------|
| Left stick / right stick | Arcade drive (differential drive base) |
| Right trigger / left trigger | Tilt up / tilt down (power, scaled by `Tilter.Params.POWER_LIMIT`) |
| D-pad up / down | Tilt to next higher / lower preset |
| X / Y / B | Fire left / middle / right barrel |
| Left bumper (hold) | AltFunc: fire with the long "override" pulse (replaces old button 6 high-power mode) |
| Right bumper (hold) | Slow drive |
| Back | Cancel all (closes all valves, stops tilter); also zero calibrate unless AltFunc held |

Differences from the 2022 behavior: the old map required holding button 7 (safety) to fire. The Xbox map has **no
arm/safety button**, so a single press of X/Y/B fires. LED buttons are not mapped yet.

## Theory of operation (pulses)

- Each barrel has a sprinkler valve driven by a 4-channel FET board from a roboRIO relay channel. The relay outputs
  are expected to stay at 0V through power-up and power-down so the valves cannot false-trigger. **TBD: verify this
  on the robot**; the design deck only assumes it (the roboRIO DIO pins have pullups, so they were not used).
- Pressing a fire button opens that valve for a timed pulse (`Cannon.Params`):
  - Normal: 0.2 s (200 ms)
  - Override / "extra power" (left bumper held): 1.2 s (1200 ms)
- The PCM compressor refills the tank (digital pressure switch). A CO2 tank / shop air option is a mechanical
  question still open with Mike (TBD).
- Tank pressure is read from an analog sensor on AIN3 (`(V - 0.5) * 50` psi) and published as `Cannon/Pressure` and
  `Cannon/PressureOk`. Firing is blocked below `Cannon.Params.MIN_FIRE_PRESSURE` only when
  `MIN_PRESSURE_CHECK_ENABLED` is true (currently false until the sensor is verified).

## Tilter

- Talon SRX + CTRE Mag Encoder (1:1 with barrels, 4096 CPR); lower/upper Thrifty hall-effect limit switches are
  normally open and close at the end of travel, all wired through the combiner board to the Talon.
- Presets: 0 (min, TBD), 30 deg (shop, clears ceiling), 45 deg (max range).
- Supply current limit configured on the Talon (`Tilter.Params.CURRENT_*`), values TBD pending benchmark.

## Open items (robot time)

1. Determine `ABS_RANGE_LOW/HIGH`, `ABS_CROSS_ZERO`, `ENC_ZERO_OFFSET`, `POS_OFFSET`, `MIN_POS`, `MAX_POS`; then enable soft limits.
2. Confirm limit switch wiring vs `MOTOR_INVERTED`/swap setting; check in Phoenix Tuner X.
3. Benchmark tilter current across the range, then set the current limit.
4. Decide hardware vs software PID (Mike recommends hardware, tuned in Tuner X).
5. Verify the pressure sensor, pick the minimum fire pressure, and enable the check.
6. Decide whether to add a fire-arm (safety) button.
7. Trim unused template code (auto, vision) and set up the Elastic layout.
