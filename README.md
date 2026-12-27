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
- `tests/`: host-side regression tests; not a substitute for hardware validation.

## Hardware/library references

- [LilyGO original T-Display](https://github.com/Xinyuan-LilyGO/TTGO-T-Display)
- [Toshiba TB6612FNG datasheet](https://toshiba.semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660)
- [Bluepad32](https://github.com/ricardoquesada/bluepad32)
- [Bluepad32 PlatformIO framework packaging](https://github.com/maxgerhardt/pio-framework-bluepad32)
- [TFT_eSPI T-Display setup](https://github.com/Bodmer/TFT_eSPI/blob/master/User_Setups/Setup25_TTGO_T_Display.h)
