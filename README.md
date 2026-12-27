# ESP32 T-Display mecanum robocar

PlatformIO firmware for the **original ESP32 LilyGO/TTGO T-Display, 1.14-inch
135×240 ST7789**, four 12 V 60 RPM JGA25-370 encoder gearmotors, two TB6612FNG
dual drivers, and DualShock 4 controller **8C:41:F2:AE:E2:B9**.
Not for the ESP32-S3 T-Display: DS4 requires Bluetooth Classic.

The confirmed chassis has mecanum rollers forming an **X viewed from above**.
Ordinary omniwheels mounted like conventional car wheels cannot use this mixer.

**The shipped configuration cannot drive motors.** Configure and verify encoder
counts per gearbox-output revolution in `include/Config.h`, then explicitly set
`kCalibrationConfirmed = true`. The configured gearbox ratio is **103:1**,
giving **1,133 counts per wheel revolution** assuming 11 A pulses per motor
revolution; hardware verification is still required.

## Wiring

Directions refer to the car facing forward. Driver 1 handles the front axle;
driver 2 handles the rear axle. GPIO numbers are ESP32 GPIO labels, not header
positions. Keep the board's USB serial, display, battery circuitry and buttons free.

| Wheel | TB6612 channel | IN1 GPIO | IN2 GPIO | Encoder A GPIO | Encoder B GPIO |
| --- | --- | --- | --- | --- | --- |
| Front left (FL) | Driver 1 A | 25 | 26 | 36 | 13 |
| Front right (FR) | Driver 1 B | 27 | 32 | 39 | 17 |
| Rear left (RL) | Driver 2 A | 33 | 21 | 37 | 2 |
| Rear right (RR) | Driver 2 B | 22 | 12 | 38 | 15 |

Connect each motor to its channel's O1/O2 outputs.

### Important: this uses direction-input PWM

There are not enough header GPIOs for standard three-pin-per-motor control plus
eight encoder signals. This firmware uses eight 20 kHz LEDC outputs, one on each
IN1/IN2 input, and **ties each driver's PWMA and PWMB to 3.3 V**. Positive output
PWMs IN1 with IN2 LOW; negative output PWMs IN2 with IN1 LOW. Both LOW coasts
(high impedance), as specified by the TB6612 truth table. This differs from
PWM-pin modulation, whose off phase short-brakes. Do not wire it as a conventional
PWMA/PWMB speed-control project.

- Both driver VCC logic supplies: **3.3 V**; both VM motor supplies: fused 12 V.
- Both driver STBY pins: common hardware RUN line with **10 kΩ pull-down to GND**.
  A maintained RUN switch connects it to 3.3 V; opening the switch disables both
  drivers. Remove any module's hard-wired STBY pull-up/enable jumper if necessary.
  This firmware does not control or sense STBY.
- Add an independent, accessible motor-power disconnect. Keep RUN off during
  startup, flashing, calibration and debugging.
- Add **10 kΩ pull-downs on all eight IN1/IN2 signals**, especially GPIO12.
  These prevent floating motor commands during reset; STBY remains the primary
  hardware gate.
- Common logic/driver/encoder/supply ground; route motor return currents separately
  from encoder and ESP32 ground wiring.
- GPIO36–39 have **no internal pull-ups**. Open-collector encoders need external
  4.7–10 kΩ pull-ups to **3.3 V** on A/B; push-pull encoders need compatible levels
  rather than arbitrary pull-ups.
- Encoder supply voltage depends on the actual encoder PCB. ESP32 GPIOs are
  **not 5 V tolerant**. If the encoder requires 5 V, verify its output type and
  level-shift both A and B appropriately; never assume its outputs are 3.3 V.
- GPIO2 and GPIO15 are encoder-B **strapping pins**. GPIO2 must be LOW or floating
  to enter the serial bootloader; isolate/disconnect RL encoder B when flashing
  if needed. GPIO15 LOW suppresses ROM boot messages. Do not attach strong external
  pulls without considering the boot requirements.
- GPIO12 selects flash voltage at reset and **must stay LOW** on this board.
  Its external motor-input pull-down is required; verify the driver module does
  not pull this line HIGH.
- GPIO37/38 exist on the original bare-chip T-Display headers. Verify your board
  revision; WROOM clones may not expose them. Such boards require revised wiring
  and likely additional I/O hardware.

### Power and current checks

Never connect 12 V to the T-Display's USB/5V/3V3/LiPo socket. Power it from a
proper regulated 5 V buck supply or USB; avoid backfeeding USB from the buck.
The onboard JST socket is for one Li-ion cell, not the motor battery.

Verify the exact motor's **stall current** before connecting it. “JGA25-370”
does not specify one electrical winding. The TB6612 is rated 1.2 A average per
channel under its stated conditions; the 3.2 A figure is a short single-pulse
absolute limit, not a continuous rating. Dual-channel thermal limits can be
lower. If motor startup/stall current exceeds the usable module rating, choose
larger drivers or hardware current limiting. PID duty caps and software stall
detection are **not current protection**.

The normal VM operating maximum is 13.5 V (15 V absolute maximum); account for
fully charged battery voltage, regeneration and transients. Provide supply
decoupling near each module (follow its schematic and Toshiba's reference
application), adequate bulk capacitance, motor noise suppression, proper wiring
and fusing.

## Build, test and upload

Install PlatformIO Core, then run from this directory:

```sh
pio run
python3 tests/run_tests.py
```

The tests use a local C++ compiler and Python's standard library, with address
and undefined-behavior sanitizers. They exercise kinematics, speed limiting,
deadzone, slew limiting, PID anti-windup, arming/fault transitions, reversal
timing including timer rollover, and GPIO uniqueness.

With motor power disconnected and RUN off:

```sh
pio device list
pio run -t upload
pio device monitor
```

If port autodetection is ambiguous, supply `--upload-port /dev/cu.YOUR_PORT`
for upload and `--port /dev/cu.YOUR_PORT` for the monitor. GPIO2 encoder levels
can prevent download mode: disconnect that signal before retrying.

`platformio.ini` pins Espressif32 6.10.0, TFT_eSPI 2.5.43 and a specific commit
of the PlatformIO-packaged Bluepad32 Arduino framework. Bluepad32 is part of this
custom Arduino core, **not** a normal `lib_deps` library. The framework package
metadata says 4.0.2; do not interpret that as the upstream Espressif Arduino
core version. The third-party packaging source is linked below. `huge_app.csv`
provides sufficient application space on the 4 MB board; OTA is not enabled.

## Pairing and driving

1. Power the board with RUN off. Hold **SHARE + PS** on the DS4 until its light
   flashes rapidly. The allowlisted controller should connect; the light turns
   blue and the display shows DS4 OK.
2. The address is the **controller's** Bluetooth MAC, not a spoofed ESP32 host
   address. No rewriting of the controller's host MAC is required. Connections
   from another MAC or a non-DS4 model are rejected. An address allowlist is not
   a cryptographic identity guarantee.
3. Pairing keys persist across resets. Do not erase them on every boot. If an
   old pairing prevents discovery, power off the previous host and put the DS4
   back in SHARE+PS pairing mode.
4. After commissioning, center the left stick, release L1/R1 and R2, and wait
   for READY. Close hardware RUN only when the car is secured.
5. **Press R2 while still centered**, then keep R2 held and move the left stick:
   up/down drives forward/back; left/right strafes. L1 rotates counterclockwise;
   R1 rotates clockwise. R2 is a deadman (>200/1023), not a speed axis.
6. Releasing R2 coasts all motors and requires the neutral/release sequence
   again. **Circle** latches a software stop. With R2 released and all movement
   controls neutral, release Circle and press **Cross (X)** once to clear a
   fault; then rearm. Use the physical stop for an independent shutdown.

No new input packets for 250 ms, disconnects, a control gap over 100 ms, missing
or reversed encoder feedback under substantial drive for 1 s, and implausible
wheel RPM stop the outputs. Faults latch. A task watchdog requests a reset if
the main task stops servicing it for about 1 s. These are software mitigations,
not safety-rated brakes or protection against a failed driver/MCU.

## Encoder calibration and commissioning

1. Keep motor power disconnected, RUN off, and the chassis raised. Power only
   the ESP32 and encoders. With the default calibration lock active, the firmware
   still reports **raw signed counts** over serial.
2. Mark each output shaft/wheel. Record its count, manually turn it precisely
   10 full revolutions in the direction that rolls that corner forward, and
   record the new count. Use `abs(end - start) / 10` as counts per wheel revolution.
   Turn slowly and verify repeatability in both directions. Gearboxes may be
   difficult to back-drive; do not force them. Obtain the exact gearbox ratio
   or use a safely isolated, current-limited calibration fixture instead.
3. This decoder counts **A rising edges only**, with B sampled for direction.
   If “11 pulses” means 11 A cycles per motor revolution, expected counts per
   output revolution are **11 × 103 = 1,133** for the configured **103:1** gearbox.
   No ×2 or ×4 multiplier applies.
   If the vendor quotes combined edges rather than A cycles, that figure will
   differ; the measured count is authoritative. **60 RPM cannot determine ratio.**
4. Verify all four motors have the same counts/revolution. The current shared
   calibration assumes identical gearboxes; differing ratios need per-wheel
   counts configuration before use.
5. Set each `encoderSign` so manually rolling that corner forward increases
   its reported count. Set `kCountsPerWheelRev` to the verified measurement and
   `kCalibrationConfirmed = true`. Rebuild and upload with RUN off.
6. Start with a current-limited motor supply, wheels off the ground, low
   `kMaxRpm`/`kMaxDuty`, and the physical stop within reach. Briefly command
   forward. Each wheel must rotate to roll that corner forward, and all measured
   RPM must be positive. If a motor rotates backward, turn RUN off and reverse
   its motor leads or `motorSign`. Do not change the encoder sign to disguise a
   physically backward wheel. Never deliberately stall a motor to test software.
7. Tune each wheel's gains individually using telemetry. The supplied gains are
   **starting values, not hardware-tuned values**. Temporarily set Ki/Kd to zero,
   tune feedforward and Kp conservatively, then add Ki for load error; use Kd only
   if needed. Reduce limits if current or oscillation is excessive. Recheck
   missing-feedback timeout and reversal behavior under realistic loads.
8. Check forward, backward, strafe and rotation against the X roller layout.
   Test R2 release, Circle stop and controller power-off with the car raised.
   Verify the physical STBY switch independently. Only then test slowly on
   the ground in a clear area.

Default limits are 40 RPM target, 65% duty, 45 RPM/s target slew and a 100 ms
zero-output interval before changing motor polarity. The lower duty limit may
make 40 RPM unattainable under load; tune conservatively. Centering the stick
ramps targets toward zero, while deadman/fault stops bypass the ramp.
Coasting does not hold position and the fixed reversal delay does not measure
whether a wheel has stopped. No battery-voltage/current sensing is installed.

## Dedicated encoder verification firmware

The separate **`encoder_verify`** build is a bench instrument, not driving
firmware. `tdisplay` remains the default build. It does not use Bluetooth, PID,
or change `kCalibrationConfirmed`. Its default configuration **cannot energize
motors**. Verify on the original T-Display only, not the S3 variant.

### Passive test: no extra reference sensor

Keep motor power disconnected, hardware RUN off, and all wheels clear of the
bench. Verify encoder power, common ground and 3.3 V-safe signals as described
above. Do not force a gearbox that resists back-driving.

Build and upload explicitly, with GPIO0/LEFT released during reset/flashing:

```sh
pio run -e encoder_verify
pio run -e encoder_verify -t upload --upload-port /dev/cu.YOUR_PORT
python3 -m venv .venv
.venv/bin/python -m pip install pyserial
.venv/bin/python tools/encoder_verify.py --port /dev/cu.YOUR_PORT --mode passive --wheel all
```

Close any other serial monitor before running the tool. GPIO2 encoder B may
need isolation for flashing, then reconnection for the test. On opening the
serial port, a board reset is normal; never open another monitor during a trial.

The runner observes stationary encoders for 30 seconds, then guides one
measurement forward and backward per wheel. Mark the **output hub/shaft**, not
a mecanum roller. Start stopped at the mark, turn exactly ten complete
revolutions without reversing, and stop at the same mark. The tool waits for
stable endpoints. Only the selected encoder may change. Forward movement must
increase its count; correct a wrong `encoderSign` with motor power disconnected,
rebuild, and repeat. Physical wheel identity/direction still need your observation.

Expected: **11,330 A-rising-edge counts / 10 turns = 1,133 counts/revolution**.
The proposed bench tolerance is ±0.5%, not a manufacturer-specified tolerance.
Passive mode does not establish same-direction repeatability from its single
trial in each direction; repeat the procedure for more evidence.

### Powered indexed test: optional additional hardware

First verify the exact motor's driver-current suitability and physical direction.
Secure the raised chassis, use a current-limited motor supply, and keep an
independent motor-power disconnect accessible. Retain the hardware RUN/STBY
switch and all reset pull-downs; this firmware neither controls nor senses RUN.
Low duty and software timeouts are **not current protection**.

1. Fit an independent sensor generating **one clean falling edge per output-shaft
   revolution**. Connect its output to **GPIO35**, with common ground and a
   verified 3.3 V-compatible signal. For an open-collector output, use an
   appropriate external pull-up (typically 4.7–10 kΩ to 3.3 V). GPIO35 has no
   internal pull-up. Verify pulse quality and one-pulse-per-turn behavior
   independently before use.
2. GPIO35 is shared with the onboard RIGHT button: **do not press that button
   with the index sensor configured**. It is not then a stop button.
3. In `include/VerificationConfig.h`, explicitly set both
   `kOutputIndexEnabled` and `kPoweredTestsEnabled` to `true`. Rebuild and upload
   `encoder_verify` with motor power disconnected and RUN off. This opt-in
   intentionally permits restricted diagnostic motion without unlocking the
   driving configuration.
4. Start the runner and follow the session, sensor-attachment, and per-trial
   confirmations. Move the sensor to the prompted wheel only while motor power
   is disconnected. Reconnect power/close RUN only after securing the setup.

```sh
.venv/bin/python tools/encoder_verify.py --port /dev/cu.YOUR_PORT --mode indexed --wheel FL --trials 3 --duties 20,25
```

Each trial requires releasing GPIO0/LEFT, then freshly pressing and **holding**
it after the command. Release to abort. The button must be released for at least
50 ms, and the authorization window is 15 seconds. Do not hold it during boot.
Only one wheel runs, at 20% duty by default (25% only when requested), with a
conservative ramp. No automatic duty increase or retry occurs after a stall.
Low duty may be insufficient to move the motor; investigate rather than forcing
it. Check actual physical direction immediately and disconnect power if wrong.

The first index edge establishes the boundary; the eleventh completes ten
measured revolutions. ISR-captured encoder endpoints exclude partial startup
and post-stop coasting. Trials repeat three times in each polarity for each
requested duty, with fresh physical authorization every time. Dwell requires
at least one second stopped and one second without encoder edges; this is
**not** a safety-rated indication of standstill.

Heartbeat loss after 300 ms, button release, malformed commands, unexpected
other-wheel activity, reversed/inconsistent feedback, excessive pulse rate,
missing index/progress, a loop overrun, or a 90-second running limit aborts the
test. Startup allows two seconds for encoder progress, then one second without
progress aborts; the index timeout is 15 seconds. Outputs coast rather than
brake. A task watchdog requests a reset on a stalled main loop, but cannot
guarantee a safe physical stop. Always use the motor-power disconnect if needed.

### Results, abort recovery and restoring driving firmware

The runner writes timestamped JSON plus status/results CSV under
`encoder-results/`, or a custom `--output-prefix`. It captures count signs,
reference type, counts/revolution, error, duty, repeatability, and inferred
ratio. Indexed results also include independent index-derived average
`reference_rpm`; manual duration includes operator pauses and is not a speed
measurement. PASS applies only to the reported checks. Missing evidence is
NOT_MEASURED; interrupted tests record an abort. No real hardware has been
verified by the software's host tests.

**Counts per output revolution verify encoder resolution × gearbox ratio.**
The reported ratio is explicitly **inferred assuming 11 A cycles per motor
revolution**, not an independent proof of 103:1. Validate the encoder resolution
with a motor-shaft index/logic analyzer, or independently count motor turns per
output turn. A single output-index channel cannot determine physical direction.
Never use configured-RPM telemetry as independent ratio evidence.

After an abort, open RUN and disconnect motor power, release the buttons, and
investigate the reported fault. Do not restart automatically. The serial
protocol supports explicit `RESET` only while stopped with GPIO0 released;
it clears session authorization. Restart the runner/board for a fresh session
after correcting the cause. In passive configuration only, RIGHT also latches
a stop.

For diagnostics, the bounded 115200-baud protocol accepts newline-terminated
`HELLO`, `HB`, `STATUS`, `CONFIRM BENCH`, `MANUAL FL 10`, `END`,
`RUN FL 1 20 10`, `STOP`, and `RESET`. RUN arguments are wheel, polarity
(`1`/`-1`), duty percent (1–25) and output turns (1–50).
Responses are JSON lines, with status at 5 Hz. The supplied runner maintains
heartbeats even during operator prompts; a serial monitor alone does not.

When finished, disconnect motor power, set both verification opt-ins back to
`false`, and restore the driving firmware explicitly:

```sh
pio run -e tdisplay -t upload --upload-port /dev/cu.YOUR_PORT
```

Keep `kCalibrationConfirmed = false` until the full driving commissioning
procedure is complete. Run all portable C++/Python regression tests with
`python3 tests/run_tests.py`; no pyserial package is needed for these tests.

## Telemetry and source layout

The landscape screen refreshes at 5 Hz with state, DS4 link/battery, and each
wheel's target RPM, measured RPM and signed applied duty. DS4 battery is an
approximate controller-reported percentage, not motor-battery charge.

Serial runs at 115200 baud. After startup/library messages, CSV records contain:
`ms,state,FL_target,FL_rpm,FL_duty,FL_count,FR_target,FR_rpm,FR_duty,FR_count,RL_target,RL_rpm,RL_duty,RL_count,RR_target,RR_rpm,RR_duty,RR_count`.
State IDs: 0 locked, 1 wait-neutral, 2 ready, 3 driving, 4 fault. Duty is -1 to +1;
counts are signed, cumulative since boot (32-bit wrap). CSV frames may be dropped
if the serial TX buffer is full so telemetry does not block motor control.

- `include/Config.h`: pin map, encoder calibration, per-wheel signs/PID gains,
  timing and speed limits.
- `include/Control.h`: portable mecanum, PID, safety and reversal logic.
- `src/main.cpp`: hardware initialization, interrupts, Bluetooth, 50 Hz control
  and display/serial integration.
- `src/encoder_verify.cpp`: isolated bench firmware and bounded serial adapter.
- `include/EncoderVerification.h`, `include/VerificationConfig.h`: portable
  measurement/interlock logic and explicit bench-only opt-ins.
- `tools/encoder_verify.py`: interactive serial runner and CSV/JSON capture.
- `tests/`: host-side regression tests; not a substitute for hardware validation.

## Hardware/library references

- [LilyGO original T-Display](https://github.com/Xinyuan-LilyGO/TTGO-T-Display)
- [Toshiba TB6612FNG datasheet](https://toshiba.semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660)
- [Bluepad32](https://github.com/ricardoquesada/bluepad32)
- [Bluepad32 PlatformIO framework packaging](https://github.com/maxgerhardt/pio-framework-bluepad32)
- [TFT_eSPI T-Display setup](https://github.com/Bodmer/TFT_eSPI/blob/master/User_Setups/Setup25_TTGO_T_Display.h)
