# DS4 → T-Display → ESP-NOW → WROVER robocar

Independent PlatformIO project for a **two-board** controller:

- **`tdisplay_bridge`**: original ESP32 LilyGO/TTGO T-Display (135×240 ST7789)
  pairs to DualShock 4 **8C:41:F2:AE:E2:B9** using Bluetooth Classic/Bluepad32.
  It relays controller samples over native encrypted ESP-NOW unicast.
- **`wrover_car`**: the onboard ESP32-WROVER receives commands, controls all
  four encoder motors through two TB6612FNG drivers, and returns telemetry.
  It is **headless: no I2C screen is connected**, with one optional RGB status LED.
- **`encoder_verify`**: separate, local USB bench firmware for the WROVER,
  with no wireless driving. The included host tool measures encoder counts;
  bench telemetry is mirrored over ESP-NOW to the T-Display.

No router or Internet connection is required. The earlier projects in this
repository are unchanged; this project has its own sources, configuration,
tests and commissioning tools.

The mixer assumes the same confirmed **X-pattern mecanum rollers viewed from
above**. Ordinary omniwheels mounted as standard car wheels need different
kinematics. Motors remain 12 V 60 RPM JGA25-370 encoder gearmotors.

**The default build cannot drive:** radio peers/keys are unconfigured and
`kCalibrationConfirmed` is false. Powered encoder bench tests are also disabled.
Build success is not hardware or RF validation.

## Build targets

Install PlatformIO Core. From this project directory:

```sh
pio run
pio run -e encoder_verify
python3 tests/run_tests.py
```

`pio run` builds both `tdisplay_bridge` and `wrover_car`. From the repository
root, add `-d espnow-robocar` to PlatformIO commands. Tests use Python's standard
library, a C++ compiler, AddressSanitizer and UndefinedBehaviorSanitizer. No
ESP32, radio, or pyserial is needed for host tests.

The configuration pins Espressif32 6.10.0 and the existing Bluepad32 Arduino
framework commit, plus TFT_eSPI 2.5.43 on the bridge only. Neither WROVER
environment has display-library dependencies. ESP-NOW uses the framework's ESP-IDF 4.4 C API, not Arduino 3.x's
`ESP32_NOW` wrappers. The bridge checks that software RF coexistence is enabled
in the compiled framework.

Both profiles use a conservative 4 MB flash layout with `huge_app.csv`, without
OTA. “WROVER-8” may mean 8 MB **PSRAM**, not 8 MB flash. Confirm the module and
carrier markings. WROVER PSRAM is enabled; GPIO16/17 are not available for I/O.

## First upload and private link provisioning

Keep motor power disconnected, hardware RUN off, and wheels raised throughout
setup. There is no automatic discovery/enrollment of arbitrary peers.
The headless telemetry layout uses application protocol **version 2**: rebuild
and upload **both boards** when upgrading from version 1. Old packets are rejected;
the existing private MAC/key configuration does not need to change.

1. Build and upload the unconfigured firmware to the correct boards. The bridge
   is the **original classic ESP32 T-Display**, not the S3 version: DS4 requires
   Bluetooth Classic.
2. Open each board's serial monitor at 115200 baud and record its printed
   **Wi-Fi STA MAC**. These are different from the DS4's Bluetooth address,
   the ESP32 Bluetooth address and any SoftAP address.
3. Generate one local configuration using both actual STA MACs. Replace the
   symbolic values below with the addresses printed by your boards.

```sh
pio device list
pio run -e tdisplay_bridge -t upload --upload-port /dev/cu.BRIDGE_PORT
pio run -e wrover_car -t upload --upload-port /dev/cu.CAR_PORT
pio device monitor --port /dev/cu.BRIDGE_PORT
pio device monitor --port /dev/cu.CAR_PORT
python3 tools/provision_link.py --bridge BRIDGE_STA_MAC --car CAR_STA_MAC
```

The helper creates **`include/PrivateLinkConfig.h`**, exclusively, with mode
0600 on POSIX systems. It generates a PMK and LMK locally, writes them directly
to that git-ignored header, and never prints them. It refuses to overwrite an
existing configuration or accept duplicate/multicast/zero MACs.

Do not commit or share that header, generated firmware binaries, or verbose
diagnostics that contain private configuration. The same local header must be
used to build **both boards**. Losing it requires deliberate reprovisioning of
both devices; the helper does not silently rotate keys. This is application
link protection, not secure boot, flash encryption, or a safety-rated system.

4. Rebuild and upload both configured targets. The firmware checks that the
   local STA MAC matches the board role and configures the expected peer with
   native ESP-NOW encryption. An incorrect identity or setup failure disables
   relay/driving operation.

```sh
pio run -e tdisplay_bridge -t upload --upload-port /dev/cu.BRIDGE_PORT
pio run -e wrover_car -t upload --upload-port /dev/cu.CAR_PORT
```

Both boards use station mode on fixed Wi-Fi **channel 1** by default. Change
`link_config::kChannel` in `include/LinkConfig.h` on both builds if necessary,
within local regulations. Do not join a router or add channel scans/hopping:
ESP-NOW peers must stay on the same channel. Keep default connectionless
coexistence settings unless separately hardware-tested.

For a bare WROVER, provide an appropriate 3.3 V UART adapter and the module's
EN/GPIO0 programming circuit. Carrier auto-reset/USB behavior varies.

## Displays and physical placement

The T-Display is a **remote bridge**, not the motor controller. Do not attach
motor-driver or encoder wiring to it. Its TFT shows:

- DS4 sample freshness and controller-reported battery (not car battery).
- Whether application telemetry from the car is current.
- Receiver state, per-wheel target/measured RPM and applied PWM.
- All four signed encoder counts, receiver uptime, calibration/input flags,
  receiver-side radio/sample ages, frame/command-ACK numbers and full fault name.

Loss of telemetry replaces motor status with **NO CONFIRMED CAR STATUS**.
A successful ESP-NOW send callback alone is not proof that the receiver
accepted a command or that the car has stopped.

**Do not attach an I2C display to the WROVER.** Neither driving nor bench firmware
initializes I2C, probes a display address, or allocates a local framebuffer.
GPIO21/22 are unassigned and need no display wiring or pull-ups. The T-Display
is the only screen in this project. The older `wrover-ssd1306/` project is a
separate standalone variant; it supports the same RGB status LED.

Driving telemetry travels over ESP-NOW at 10 Hz. The TFT refreshes at 5 Hz and
alternates between wheel metrics and encoder/link diagnostics every three
seconds; state, fault and link freshness remain visible. USB CSV is retained
as an optional diagnostic copy, not as the only source of encoder counts.

With `encoder_verify` installed, the same T-Display automatically shows bench
state, fault, counts, raw encoder edges, duty, index progress, configured
resolution and the most recent measurement result on three rotating pages.
Bench results include counts/revolution, error, inferred ratio, duration and
reference RPM. This is a best-effort 5 Hz radio mirror of the USB bench:
the DS4 cannot authorize tests, and the existing USB heartbeat and physical
interlocks still control powered trials. If the radio is unconfigured or lost,
the USB bench tool remains available, but no remote status is confirmed.

Bluetooth and ESP-NOW share the bridge's 2.4 GHz radio. Real latency, range,
packet loss and interference behavior require physical testing; no particular
range or worst-case stopping time is guaranteed by these software tests.

## WROVER car wiring

This reuses the WROVER project's GPIO map, **not** the original T-Display map.
GPIO numbers are chip GPIO labels, not header positions. All chosen pins must
be exposed and free of carrier LCD/camera/SD-card/JTAG loads. Disconnect any
conflicting peripherals. Do not attach a camera to this wiring simultaneously.

Driver 1 serves the front axle, driver 2 the rear:

- **FL / driver 1 A:** IN1 25, IN2 26, encoder A 36, encoder B 18.
- **FR / driver 1 B:** IN1 27, IN2 32, encoder A 39, encoder B 19.
- **RL / driver 2 A:** IN1 33, IN2 13, encoder A 34, encoder B 4.
- **RR / driver 2 B:** IN1 14, IN2 23, encoder A 35, encoder B 5.

Connect motors to their O1/O2 pairs. The project uses **20 kHz direction-input
PWM** on IN1/IN2; tie each driver's **PWMA/PWMB to 3.3 V**. The inactive direction
input is LOW. Both LOW coasts rather than brakes; this is not conventional
three-pin-per-motor PWM wiring.

- Driver VCC logic: 3.3 V; VM: fused motor supply suitable for the exact motor
  and driver. Use common logic/encoder/driver grounds and keep motor return
  currents away from ESP32/encoder wiring.
- Both STBY pins: common maintained hardware RUN switch to 3.3 V, with a
  **10 kΩ pull-down to GND**. Remove module enable jumpers/STBY pull-ups.
  Firmware neither controls nor senses RUN.
- Fit **10 kΩ pull-downs on every IN1/IN2 signal**, plus an accessible,
  independent motor-power disconnect. Keep RUN off for startup, reset and upload.
- GPIO34/35/36/39 are input-only and have no internal pulls. All encoder inputs
  use `INPUT`; open-collector outputs need appropriate external 4.7–10 kΩ
  pull-ups to 3.3 V. Verify the encoder PCB's supply and signal levels.
  ESP32 GPIOs are **not 5 V tolerant**; level-shift incompatible A/B outputs.
- GPIO5 is an SDIO-slave timing strap; this project does not use SDIO-slave
  mode. Check carrier constraints. GPIO2 is the status LED data pin; GPIO12
  is unused. Preserve the module's boot/flash-voltage strapping requirements.
- GPIO6–11 and GPIO16/17 are reserved for memory; GPIO37/38 are unavailable
  on WROVER modules. GPIO1/3 remain serial. GPIO13/14 cannot also serve JTAG.

### RGB status LED (one WS2812/NeoPixel)

Both `wrover_car` and `encoder_verify` support **one external 800 kHz, GRB-order
WS2812 RGB LED**. The remote T-Display is unchanged. This is not a four-pin
analog RGB LED or an RGBW pixel.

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
GPIO21/22 are still free (GPIO21 is an alternative data pin for this headless
project only); GPIO0/15 remain bench interlocks. Compile-time checks reject
motor, encoder, bench and memory pin conflicts. Do not substitute GPIO12
without checking flash-voltage strapping.

Driving indications, highest priority first:

- **Flashing red, 4 Hz:** software fault/stop; inspect T-Display/serial details.
- **Steady amber:** calibration locked (also takes priority over missing input).
- **Flashing blue, 1 Hz:** controller input missing/stale, including a lost bridge.
- **Flashing yellow, 2 Hz:** center controls and release R2 to rearm.
- **Steady green:** ready; press R2 while centered to enable driving.
- **Steady cyan:** drive-enabled, even if targets are zero; not measured motion.
- **White:** initialization, before the main loop starts.

Fault indication reflects the current receiver safety state; existing
calibration-lock/fault-reset behavior is unchanged. A link lost while driving
normally faults rather than showing blue.

Bench indications: steady violet = idle; violet flashing at 1 Hz = manual
measurement; yellow flashing at 2 Hz = waiting for deadman release/press;
cyan flashing at 4 Hz = powered trial; steady green = completed PASS;
steady red = completed FAIL/not measured; red flashing at 4 Hz = bench fault.
Bench LED status is local: it does not depend on the read-only radio mirror,
and does not authorize tests or replace USB heartbeat/physical interlocks.

The native RMT channel 0 generates the waveform and >300 µs latch asynchronously.
Updates run after motor safety/control work, skip busy transfers and unchanged
colors, and add no LED libraries, motor PWM channels or animation delays.
Driver errors disable LED updates until reboot without changing motor logic.
A disconnected pixel is not detectable; a frozen/green/off LED does **not**
prove that motors are stopped or hardware RUN is off. Physical color, electrical
and control-timing verification still require raised-wheel hardware testing.

### Electrical checks

A bare WROVER requires regulated **3.3 V**, suitable EN/BOOT circuitry and
decoupling, and supply capacity of at least 500 mA. Never feed 5 V or motor
voltage into its 3V3 pin. Development boards may accept regulated 5 V on their
documented USB/VIN input; check the exact carrier and avoid USB backfeeding.
The T-Display's battery socket is for one Li-ion cell, not a 12 V motor battery.

Verify each motor's actual **stall current** against the TB6612 module's
electrical and thermal limits. Its conditional 1.2 A average/channel rating
and short 3.2 A single-pulse absolute limit do not make it suitable for every
JGA25-370 winding. Replace undersized drivers or add hardware current limiting.
Duty caps and software feedback timeouts are not current protection.

TB6612 VM normally must remain at or below 13.5 V (15 V absolute maximum),
including full battery charge, regeneration and transients. Fit appropriate
local ceramic/bulk decoupling, motor-noise suppression, wiring and fusing.

## Pairing and driving

1. With RUN off, put the DS4 into **SHARE + PS** pairing mode. Only the existing
   allowlisted MAC and DS4 model are accepted by the bridge. Pairing keys persist
   across bridge restarts. No host-MAC spoofing is needed.
2. Establish fresh car telemetry and verify the T-Display's receiver state. Receiver
   calibration must be completed separately before it can drive.
3. Center the left stick, release L1/R1 and R2, and wait for READY. Secure the
   raised chassis before closing hardware RUN.
4. **Press R2 while still centered**, keep it held, then move the left stick:
   forward/back and strafe. L1/R1 turn counterclockwise/clockwise.
5. R2 release coasts and requires neutral rearming. Circle latches a software
   stop. Cross resets a fault only with neutral movement controls, R2 released
   and Circle released. Investigate the fault first.

Only the WROVER computes wheel targets and applies PID/output commands.
Receiver defaults remain 40 RPM, 65% duty, 45 RPM/s slew, 100 ms reversal coast,
100 ms maximum control gap, and 1 s bad-feedback detection under substantial
drive. Implausible wheel RPM also faults. These are starting settings requiring
hardware tuning.

### Link behavior and failure recovery

- Bridge command period: nominal 20 ms. New DS4 samples have their own sequence
  and age; periodic radio sends cannot make an old sample fresh.
- Receiver radio timeout: **150 ms** since the last accepted new command.
  DS4 sample timeout: **250 ms**, tracked independently. These are software
  thresholds, not guaranteed physical stopping times.
- Receiver telemetry: nominal 100 ms. If bridge feedback is absent for **500 ms**,
  the bridge stops marking relayed input usable even if DS4 input continues.
- Commands have explicit little-endian encoding, version/type/length checks,
  bounded integer fields, sender filtering, session identifiers and serial
  number ordering. Duplicated/reordered frames do not refresh receiver freshness.
- Receiver session changes on link/input expiry; either board's reboot or a
  session change requires a new handshake and neutral/R2-release sequence.
  A held R2 cannot restart the car after reconnection.
- Stop/reset event counters preserve sampled edges across radio packet loss.
  Stop wins when event ordering is ambiguous. A lost Bluetooth report cannot
  be reconstructed; use the physical power disconnect for independent stopping.
- Callbacks only copy to a seven-event usable fixed queue. Queue overflow,
  setup/watchdog failure or an ambiguous TX stall prevents continued motion.
  Queue faults need investigation; setup/TX failures require reboot.
- Motors coast on shutdown; software cannot hold position or guarantee that a
  wheel has stopped before a reversal. An approximately 1 s task watchdog
  requests reset if the application loop stalls.

After any unexpected stop, open RUN and disconnect motor power before
investigating. Do not automatically restart. Radio commands are **not** an
independent emergency stop or a safety-rated motion system.

## Encoder calibration and local bench environment

`include/Config.h` retains an **unverified** 103:1 gearbox ratio and 11 encoder
A cycles per motor revolution: **1,133 A-rising-edge counts/output revolution**.
There is no ×2/×4 multiplier in this decoder. Sixty RPM alone cannot identify
the ratio, and output counts alone only establish encoder resolution × ratio.

With motor power disconnected, RUN off and wheels raised, measure each output
shaft over ten exact turns in both directions. Expected from the current
assumptions: **11,330 counts/ten turns**. Never force a gearbox that resists
back-driving; use an appropriately isolated calibration fixture instead.
Correct each encoder sign so forward movement increases counts. Verify all
four gearboxes match before using the shared counts/revolution setting.

For the independent WROVER USB bench firmware:

- GPIO0: external normally-open hold-to-run button to GND, with 10 kΩ pull-up
  to 3.3 V if the carrier has none. Release during boot/reset/upload.
- GPIO15: external 10 kΩ pull-up to 3.3 V plus a passive-mode stop button to
  GND, **or** a verified 3.3 V-safe output index generating exactly one clean
  falling edge per output turn. Disconnect that stop button when using index
  mode. GPIO35 is RR encoder A, not the index input.
- GPIO0/15 are straps; GPIO0 LOW selects the bootloader and GPIO15 LOW
  suppresses boot messages. Preserve carrier requirements.

```sh
pio run -e encoder_verify -t upload --upload-port /dev/cu.CAR_PORT
python3 -m venv .venv
.venv/bin/python -m pip install pyserial
.venv/bin/python tools/encoder_verify.py --port /dev/cu.CAR_PORT --mode passive --wheel all
```

Close other serial monitors. Passive mode observes idle noise for 30 s, then
guides one ten-turn measurement per direction per wheel. Only the selected
encoder may change. Mark the output hub, not a mecanum roller.

Optional powered testing requires independently verified output-index hardware,
known motor direction and driver-current suitability, a secured raised chassis,
current-limited supply and physical stop. Only then explicitly enable **both**
bench opt-ins in `include/VerificationConfig.h`, rebuild and upload with RUN off:

```sh
.venv/bin/python tools/encoder_verify.py --port /dev/cu.CAR_PORT --mode indexed --wheel FL --trials 3 --duties 20,25
```

Follow the per-session/per-trial confirmations and freshly release/press/hold
GPIO0 as prompted. Release aborts. One wheel runs at a time, up to 25% duty,
with no automatic retry. The first index starts measurement; the eleventh
finishes ten revolutions. Move the sensor only with motor power removed.
The host maintains heartbeats during operator prompts and writes JSON/CSV to
`encoder-results/`. Its inferred ratio explicitly assumes 11 A cycles/motor turn.

When finished, disconnect motor power and restore both bench opt-ins to false.
Set measured `kCountsPerWheelRev` and independently verified motor/encoder signs
in `include/Config.h`. Set `kCalibrationConfirmed = true` only after commissioning,
then restore **`wrover_car`**, not the direct-Bluetooth WROVER firmware:

```sh
pio run -e wrover_car -t upload --upload-port /dev/cu.CAR_PORT
```

Tune gains conservatively with a current-limited supply and raised wheels before
floor tests. Receiver serial output retains the original 115200-baud 5 Hz CSV:
`ms,state` followed by target RPM, measured RPM, signed duty, signed count for
FL/FR/RL/RR. State IDs: 0 locked, 1 wait-neutral, 2 ready, 3 driving, 4 fault.

## Required hardware verification

Before driving on the ground, verify with the chassis raised and a physical stop
within reach: neutral arming, motor/encoder signs, forward/reverse/strafe/turn,
R2 release, Circle stop, Cross reset restrictions, DS4 power-off, bridge power-off,
car reboot, return-link loss, interference/range loss, and reconnection with R2
held. Confirm there is **no automatic motion resume** and verify hardware RUN
and motor-power disconnection independently. Confirm telemetry-loss indications.
Do not stall motors deliberately to test software.

Host tests cover control/encoder logic, headless build constraints, full driving
and bench telemetry serialization, wire parsing, freshness,
sequence/timer rollover, event retention, sessions/rearming, radio adapter
backpressure/queue bounds and provisioning. Radio adapter tests use SDK mocks
and ephemeral test-only keys; they do not test RF delivery or ESP-NOW encryption
on physical hardware.

## References

- [Bluepad32](https://github.com/ricardoquesada/bluepad32)
- [Bluepad32 PlatformIO framework packaging](https://github.com/maxgerhardt/pio-framework-bluepad32)
- [Espressif ESP32 RF coexistence](https://docs.espressif.com/projects/esp-idf/en/v4.4.7/esp32/api-guides/coexist.html)
- [Espressif ESP-NOW API](https://docs.espressif.com/projects/esp-idf/en/v4.4.7/esp32/api-reference/network/esp_now.html)
- [WROVER-E/IE datasheet](https://documentation.espressif.com/esp32-wrover-e_esp32-wrover-ie_datasheet_en.pdf)
- [TB6612FNG datasheet](https://toshiba.semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660)
