# ESP32-WROVER + SSD1306 robocar

Standalone PlatformIO project for the same four-wheel, **X-layout mecanum**
chassis, four 12 V 60 RPM JGA25-370 encoder gearmotors, two TB6612FNG drivers,
and DualShock 4 **8C:41:F2:AE:E2:B9**. Ordinary omniwheels mounted like standard
car wheels require different kinematics; this preserves the confirmed chassis
and mixer from the original project.

This project is independent of the T-Display project in the parent directory.
It includes driving firmware, separate encoder-verification firmware, the
interactive host tool, and portable regression tests.

**Motor output is calibration-locked by default.** Powered bench tests are also
disabled by default. Do not enable either until the hardware checks below are
complete.

## Board assumptions

- Classic ESP32-WROVER with Bluetooth Classic and PSRAM, not ESP32-S2/S3/C3.
- PlatformIO target: `esp-wrover-kit`, with PSRAM enabled explicitly. The board
  ID selects the ESP32 build profile; it does not guarantee your carrier pinout.
- “WROVER-8” is not a complete module/carrier specification. The 8 may refer to
  **8 MB PSRAM, not flash**. The project deliberately uses a 4 MB flash profile
  and `huge_app.csv` (no OTA), also usable within larger flash devices. Confirm
  the shield marking and carrier schematic before wiring.
- All assigned GPIOs must be exposed and free of onboard peripheral loads.
  Disconnect conflicting LCD, camera, SD-card or JTAG connections/jumpers.
  A camera-equipped WROVER board cannot use this wiring with its camera attached.
- GPIO6–11 and GPIO16/17 belong to flash/PSRAM; do not use them. GPIO37/38 are
  not available on the WROVER module. GPIO1/3 remain USB-UART serial.

## Wiring

Numbers below are **GPIO numbers**, not physical header positions. This is
**not pin-compatible with the T-Display wiring**.

### SSD1306 I2C OLED, 128×64

- VCC → **3.3 V**; GND → common GND.
- SDA → **GPIO21**; SCL → **GPIO22**.
- Default 7-bit address: **0x3C**. If the module selects 0x3D, change
  `config::kOledAddress` in `include/Config.h`.
- Use a module compatible with 3.3 V supply and logic. Pull SDA/SCL up to
  **3.3 V only**, typically with 4.7 kΩ if not already fitted. Do not use
  onboard pull-ups to 5 V. Keep I2C wiring short.
- Assumes a four-pin module with automatic/power-on reset; no GPIO reset line
  is allocated. This is SSD1306 firmware, not SH1106 or a 128×32 panel.

The eight text rows show state, DS4 link/controller battery, four wheel
target/measured RPM and duty values, and a fault or control hint. Values are
rounded on the OLED; serial retains decimal telemetry. Controller battery is
not the car's battery voltage.

Frames are requested at 5 Hz; the adapter transfers one 16-byte framebuffer
chunk per loop at 400 kHz with a 3 ms I2C timeout, rather than blocking for a
whole frame. Busy frames are skipped. A missing OLED does not prevent serial
operation. An I2C transfer error disables further display updates until reboot;
a frozen display is **not** evidence that the motors are stopped.

### RGB status LED (one WS2812/NeoPixel)

Driving and `encoder_verify` firmware support **one external 800 kHz, GRB-order
WS2812 RGB LED**. This is not a four-pin analog RGB LED or an RGBW pixel.

- LED VDD → regulated **5 V**, GND → common logic ground. Budget for the
  pixel's full rated current (typically up to 60 mA), not just its dim setting.
  Never connect it to the 12 V motor supply.
- **GPIO2 → 74AHCT125 input**, powered from 5 V; its output → **330 Ω series
  resistor → LED DIN** (not DOUT). Tie that buffer channel's active-LOW OE to
  GND and terminate unused buffer inputs. Fit 100 nF at the buffer supply and
  100 nF plus approximately 100 µF across the pixel supply near the LED.
  Use a proper 3.3-to-5 V logic buffer: a 5 V WS2812 does not guarantee reliable
  operation from direct 3.3 V data. Never feed 5 V back into an ESP32 GPIO.
- Add **10 kΩ from GPIO2 to GND** on the ESP32/buffer-input side. GPIO2 is a
  boot strap and must be LOW or floating for serial download. Do not use a
  module with a pull-up on this line; check carrier/onboard LED loads. Power
  the buffer and pixel together, keep wiring short, and avoid driving unpowered
  devices. Disconnect the data connection if it interferes with programming.

Configure `kStatusLedEnabled`, `kStatusLedPin` and `kStatusLedBrightness` in
`include/Config.h`. Defaults are enabled, GPIO2 and **24/255** maximum per-channel
brightness. Disable it if not fitted; no LED acknowledgement is expected.
GPIO21/22 remain dedicated to the OLED; GPIO0/15 remain bench interlocks.
Compile-time checks reject motor, encoder, OLED, bench and memory pin conflicts.
Do not substitute GPIO12 without checking flash-voltage strapping.

Driving indications, highest priority first:

- **Flashing red, 4 Hz:** latched software fault/stop; inspect OLED/serial.
- **Steady amber:** calibration locked (also takes priority over missing input).
- **Flashing blue, 1 Hz:** controller input missing or stale.
- **Flashing yellow, 2 Hz:** center controls and release R2 to rearm.
- **Steady green:** ready; press R2 while centered to enable driving.
- **Steady cyan:** drive-enabled, even if targets are zero; not measured motion.
- **White:** initialization, before the main loop starts.

Bench indications: steady violet = idle; violet flashing at 1 Hz = manual
measurement; yellow flashing at 2 Hz = waiting for deadman release/press;
cyan flashing at 4 Hz = powered trial; steady green = completed PASS;
steady red = completed FAIL/not measured; red flashing at 4 Hz = bench fault.
These indicate session status, not an independent authorization to apply power.

The native RMT channel 0 generates the waveform and >300 µs latch asynchronously.
Updates run after motor safety/control work, skip busy transfers and unchanged
colors, and add no LED libraries, motor PWM channels or animation delays.
Driver errors disable LED updates until reboot without changing motor logic.
A disconnected pixel is not detectable; a frozen/green/off LED does **not**
prove that motors are stopped or hardware RUN is off. Physical color, electrical
and control-timing verification still require raised-wheel hardware testing.

### Motors and encoders

Driver 1 handles the front axle; driver 2 handles the rear axle.

- **FL / driver 1 A:** IN1 25, IN2 26, encoder A 36, encoder B 18.
- **FR / driver 1 B:** IN1 27, IN2 32, encoder A 39, encoder B 19.
- **RL / driver 2 A:** IN1 33, IN2 13, encoder A 34, encoder B 4.
- **RR / driver 2 B:** IN1 14, IN2 23, encoder A 35, encoder B 5.

Connect each motor to its channel's O1/O2. The firmware uses **direction-input
PWM**: tie each driver's **PWMA and PWMB to 3.3 V**. IN1 and IN2 receive 20 kHz
LEDC PWM, with the inactive input LOW. Both LOW coasts; it does not brake.
Do not wire this as conventional three-pin-per-motor PWM control.

- Driver logic VCC: 3.3 V. VM: fused motor supply appropriate to the motor and
  driver limits. All logic, encoder and supply grounds must be common.
- Both STBY pins: common hardware RUN line with a **10 kΩ pull-down to GND**.
  A maintained switch connects RUN to 3.3 V. Remove any module STBY pull-up or
  enable jumper. Firmware neither controls nor senses RUN.
- Install **10 kΩ pull-downs on all eight IN1/IN2 lines** and an accessible,
  independent motor-power disconnect. Keep RUN off for reset, upload and setup.
- GPIO34/35/36/39 are input-only with **no internal pulls**. All encoder pins
  use `INPUT`; open-collector A/B signals need external 4.7–10 kΩ pull-ups to
  3.3 V. Verify actual encoder supply/output specifications; ESP32 is **not
  5 V tolerant**. Level-shift incompatible outputs.
- GPIO5 is a strapping pin controlling **SDIO-slave timing**, not flash voltage
  or UART download selection. An encoder may change that sampled strap; this
  project does not use SDIO-slave mode. Check carrier-specific circuitry.
- GPIO2 is the status LED data pin; GPIO12 is unused. Preserve the exact
  module's boot/flash-voltage requirements.
- GPIO13/14 are used as motor outputs, so their JTAG functions are unavailable.

### Power

A **bare WROVER module requires regulated 3.3 V**, adequate decoupling, EN/BOOT
circuitry, and a supply capable of at least 500 mA. Never feed 5 V or 12 V to
its 3V3 pin. A USB development board may accept regulated 5 V on its documented
USB/VIN input; check the carrier and avoid USB backfeeding. Never feed motor
voltage directly into the ESP32 board.

Verify the motor's actual **stall current** against the TB6612 module's usable
rating and thermal conditions. Its 1.2 A average/channel rating is conditional;
3.2 A is a short single-pulse absolute limit, not continuous current. Replace
undersized drivers or add hardware current limiting as needed. Software duty
limits and feedback timeouts are not current protection.

TB6612 VM normally must remain at or below 13.5 V (15 V absolute maximum).
Account for full battery charge, regeneration and transients. Fit local ceramic
and bulk supply decoupling, motor-noise suppression, appropriate wiring and
fusing; route motor return currents away from encoder/MCU grounds.

## Build, test and upload

Run from this subdirectory, or pass `-d wrover-ssd1306` to PlatformIO from the
repository root:

```sh
pio run -e wrover
pio run -e encoder_verify
python3 tests/run_tests.py
```

The project pins Espressif32 6.10.0, the same Bluepad32 Arduino framework commit
as the original project, SSD1306 2.5.13, GFX 1.11.11, and BusIO 1.17.0.
Bluepad32 is supplied by the custom framework, not a normal `lib_deps` entry.
Tests need a local C++ compiler and Python, but no ESP32 or pyserial.

With motor power disconnected and RUN off:

```sh
pio device list
pio run -e wrover -t upload --upload-port /dev/cu.YOUR_PORT
pio device monitor --port /dev/cu.YOUR_PORT
```

Automatic bootloader entry depends on the carrier's USB-UART circuit. For a
bare module use a 3.3 V UART adapter, common ground, suitable separate power,
and the module's EN/GPIO0 download sequence. Release GPIO0 for normal boot.
This task does not flash or operate hardware.

## Calibration and driving

`include/Config.h` retains the assumed **103:1 gearbox** and **11 A rising
edges per motor revolution**, giving **1,133 counts/output revolution**.
This is an assumption requiring measurement, not a verified motor specification.
This decoder counts A rising edges only; do not multiply by two or four.

1. Disconnect motor power, open RUN and raise the chassis. Power only logic
   and encoders. Record raw serial counts, turn one output shaft precisely
   ten revolutions, and divide the absolute count difference by ten. Repeat
   slowly in both directions on all wheels. Do not force a gearbox that will
   not back-drive; use an appropriately isolated calibration fixture instead.
2. Correct each `encoderSign` so forward wheel movement increases counts.
   Set the verified `kCountsPerWheelRev`; the shared value assumes all four
   gearboxes are identical. Only then set `kCalibrationConfirmed = true`.
3. Upload with RUN off. Start with current-limited power, raised wheels and
   reduced RPM/duty limits. Check each motor's physical direction. Correct
   `motorSign` or motor leads separately from encoder polarity.
4. Tune the supplied starting PID/feedforward gains conservatively, one wheel
   at a time. Validate forward, reverse, strafe and turn against the X layout.
5. Verify deadman release, software stop, link loss and hardware RUN/power
   disconnect before any low-speed floor test.

Pair the allowlisted DS4 with **SHARE + PS**. Pairing keys persist across resets.
Center the left stick and release L1/R1/R2 until READY, then press R2 while
centered and keep holding it:

- Left stick: forward/back and strafe.
- L1/R1: counterclockwise/clockwise rotation.
- R2: deadman, not a speed axis. Releasing it coasts and requires neutral rearming.
- Circle: latched software stop.
- Cross (X): clear a fault only with neutral controls, R2 released and Circle
  released. Investigate the fault before rearming.

Defaults remain 40 RPM, 65% duty, 45 RPM/s slew, 100 ms reversal coast,
250 ms input timeout, 100 ms maximum control gap, and 1 s missing/reversed
feedback detection under substantial drive. Implausible RPM also faults.
A task watchdog requests reset if the loop stalls. Coasting does not hold
position; these are software mitigations, not safety-rated protections.

Serial CSV is unchanged: `ms,state`, followed by `(target_rpm,actual_rpm,duty,
signed_count)` for FL, FR, RL, RR. States: 0 locked, 1 wait-neutral, 2 ready,
3 driving, 4 fault. Serial rate is 115200; telemetry is 5 Hz.

## Separate encoder bench firmware

`encoder_verify` has no Bluetooth driving control. Both opt-ins in
`include/VerificationConfig.h` ship **false** and do not change driving
calibration. The SSD1306 displays the bench state and raw counts.

Unlike the T-Display, this board has no assumed LEFT/RIGHT buttons:

- **GPIO0:** normally-open momentary deadman button to GND; add a 10 kΩ
  pull-up to 3.3 V if the carrier has none. A carrier BOOT button may serve
  this purpose only if actually wired to GPIO0. Release it during reset,
  boot and upload, or the ESP32 enters the bootloader.
- **GPIO15:** external **10 kΩ pull-up to 3.3 V**, plus a normally-open stop
  button to GND in passive mode. LOW at reset suppresses boot ROM serial
  messages. GPIO15 is also a strap; preserve carrier requirements.
- For indexed powered tests, disconnect the GPIO15 stop button and use that
  input for **one clean falling edge per output-shaft revolution**, at
  3.3 V-safe levels. GPIO35 is already RR encoder A, **not the index input**.
  The hardware motor-power stop remains mandatory.

Upload bench firmware with motor power disconnected and RUN off:

```sh
pio run -e encoder_verify -t upload --upload-port /dev/cu.YOUR_PORT
python3 -m venv .venv
.venv/bin/python -m pip install pyserial
.venv/bin/python tools/encoder_verify.py --port /dev/cu.YOUR_PORT --mode passive --wheel all
```

The passive runner observes 30 s of stationary encoders, then guides ten-turn
manual measurements forward and backward on each output hub, not a roller.
Only the selected encoder may change. The default expected result is
11,330 counts over ten turns. Never force a resistant gearbox.

For optional powered testing, first verify motor/driver current suitability
and physical direction, secure the raised chassis, fit and independently
verify the output index, then explicitly set **both** `kOutputIndexEnabled`
and `kPoweredTestsEnabled` true, rebuild and upload with RUN off:

```sh
.venv/bin/python tools/encoder_verify.py --port /dev/cu.YOUR_PORT --mode indexed --wheel FL --trials 3 --duties 20,25
```

Follow the per-session, sensor and per-trial confirmations. Release GPIO0,
then freshly press and hold it when prompted; release aborts. Every trial
requires fresh authorization. Move the sensor only with motor power removed.
One wheel runs at a time, at the requested duty up to 25%, with a ramp,
heartbeat/interlock checks, no automatic retry, and an independent output index.
The first index starts measurement; the eleventh completes ten revolutions.

Close other serial monitors before running the tool. It maintains heartbeats
during prompts; a terminal alone does not. Heartbeat loss, deadman release,
unexpected motion, bad feedback/index, malformed commands and overruns abort.
After an abort, open RUN, disconnect motor power and investigate; do not
automatically restart. Full fault strings and results remain available over
serial even when an OLED line is too short to show them.

Results are timestamped JSON/CSV under `encoder-results/`. Ratio is inferred
**assuming 11 A cycles per motor turn**; measuring output counts alone cannot
independently prove a 103:1 ratio. Host tests do not verify physical hardware.

When finished, disconnect motor power, restore both bench opt-ins to false,
and restore drive firmware explicitly:

```sh
pio run -e wrover -t upload --upload-port /dev/cu.YOUR_PORT
```

## References

- [Espressif WROVER-E/IE datasheet](https://documentation.espressif.com/esp32-wrover-e_esp32-wrover-ie_datasheet_en.pdf)
- [TB6612FNG datasheet](https://toshiba.semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660)
- [Bluepad32](https://github.com/ricardoquesada/bluepad32)
- [Bluepad32 PlatformIO packaging](https://github.com/maxgerhardt/pio-framework-bluepad32)
- [Adafruit SSD1306](https://github.com/adafruit/Adafruit_SSD1306)
