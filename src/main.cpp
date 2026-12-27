#include "Control.h"
#include "Config.h"

#include <Arduino.h>
#include <Bluepad32.h>
#include <TFT_eSPI.h>
#include <driver/gpio.h>
#include <esp_task_wdt.h>
#include <cstring>
#include <uni.h>

namespace {
struct Encoder {
    volatile uint32_t count = 0;
    gpio_num_t b = GPIO_NUM_13;
    int sign = 1;
};

Encoder encoders[4];
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
uint32_t previousCounts[4] = {};
uint32_t totals[4] = {};
float rpm[4] = {};
float targets[4] = {};
float duties[4] = {};
uint32_t badFeedbackMs[4] = {};

control::Pid makePid(unsigned i) {
    const auto& w = config::kWheels[i];
    return {w.kp, w.ki, w.kd, w.kf, config::kMaxDuty};
}
control::Pid pids[4] = {makePid(0), makePid(1), makePid(2), makePid(3)};
control::ReversalGuard reversals[4] = {
    control::ReversalGuard(config::kReversalCoastMs),
    control::ReversalGuard(config::kReversalCoastMs),
    control::ReversalGuard(config::kReversalCoastMs),
    control::ReversalGuard(config::kReversalCoastMs)
};
control::Safety safety;
ControllerPtr gamepad = nullptr;
TFT_eSPI tft;
TFT_eSprite screen(&tft);
bool spriteReady = false;
bool receivedInput = false;
bool deadman = false;
bool stopButton = false;
bool acknowledge = false;
bool previousCross = false;
float forward = 0;
float right = 0;
float turn = 0;
uint8_t controllerBattery = 0;
uint32_t lastInputMs = 0;
uint32_t lastControlUs = 0;

void IRAM_ATTR encoderRise(void* arg) {
    auto* e = static_cast<Encoder*>(arg);
    const int delta = gpio_get_level(e->b) ? e->sign : -e->sign;
    portENTER_CRITICAL_ISR(&encoderMux);
    e->count += static_cast<uint32_t>(delta);
    portEXIT_CRITICAL_ISR(&encoderMux);
}

void writeMotor(unsigned i, float duty) {
    duty = control::clamp(duty, -config::kMaxDuty, config::kMaxDuty);
    const float physical = duty * config::kWheels[i].motorSign;
    const uint32_t pwm = static_cast<uint32_t>(
        std::fabs(physical) * ((1U << config::kPwmBits) - 1));
    // Always remove the inactive input first. Both LOW means coast, not brake.
    if (physical >= 0) {
        ledcWrite(2 * i + 1, 0);
        ledcWrite(2 * i, pwm);
    } else {
        ledcWrite(2 * i, 0);
        ledcWrite(2 * i + 1, pwm);
    }
    duties[i] = duty;
}

void stopAll(uint32_t now) {
    for (unsigned i = 0; i < 4; ++i) {
        writeMotor(i, 0);
        reversals[i].apply(0, now);
        pids[i].reset(rpm[i]);
        targets[i] = 0;
        badFeedbackMs[i] = 0;
    }
}

void connected(ControllerPtr ctl) {
    const auto properties = ctl->getProperties();
    if (gamepad || std::memcmp(properties.btaddr, config::kControllerAddress, 6) != 0 ||
        ctl->getModel() != Controller::CONTROLLER_TYPE_PS4Controller) {
        ctl->disconnect();
        return;
    }
    gamepad = ctl;
    receivedInput = false;
    previousCross = false;
    ctl->setColorLED(0, 40, 180);
    Serial.println("Allowed DS4 connected; release R2 and center controls.");
}

void disconnected(ControllerPtr ctl) {
    if (ctl != gamepad) return;
    gamepad = nullptr;
    receivedInput = false;
    deadman = false;
    if (safety.state == control::State::Driving) safety.trip("DISCONNECTED");
    stopAll(millis());
}

void pollController(uint32_t now) {
    acknowledge = false;
    const bool updated = BP32.update();
    if (!updated || !gamepad || !gamepad->isConnected() ||
        !gamepad->isGamepad() || !gamepad->hasData()) return;

    const auto stick = control::deadzone(
        gamepad->axisX() / 512.0f, -gamepad->axisY() / 512.0f, config::kDeadzone);
    right = stick.x;
    forward = stick.y;
    turn = (static_cast<int>(gamepad->r1()) - static_cast<int>(gamepad->l1())) * 0.5f;
    deadman = gamepad->throttle() > 200;
    stopButton = gamepad->b();  // Circle
    acknowledge = gamepad->a() && !previousCross;
    previousCross = gamepad->a();
    controllerBattery = gamepad->battery();
    receivedInput = true;
    lastInputMs = now;
}

bool freshInput(uint32_t now) {
    return gamepad && gamepad->isConnected() && receivedInput &&
           static_cast<uint32_t>(now - lastInputMs) <= config::kInputTimeoutMs;
}

void sampleEncoders(float dt) {
    portENTER_CRITICAL(&encoderMux);
    for (unsigned i = 0; i < 4; ++i) totals[i] = encoders[i].count;
    portEXIT_CRITICAL(&encoderMux);
    for (unsigned i = 0; i < 4; ++i) {
        // Unsigned accumulation and subtraction avoid signed ISR overflow.
        const int32_t delta = static_cast<int32_t>(totals[i] - previousCounts[i]);
        previousCounts[i] = totals[i];
        const float measured = config::kCountsPerWheelRev > 0
            ? delta * 60.0f / (config::kCountsPerWheelRev * dt) : 0;
        rpm[i] += dt / (0.08f + dt) * (measured - rpm[i]);
    }
}

void controlTick(uint32_t now, uint32_t gapUs) {
    const float dt = gapUs * 1.0e-6f;
    sampleEncoders(dt);
    if (gapUs > config::kMaxControlGapUs) safety.trip("LOOP OVERRUN");
    const bool neutral = forward == 0 && right == 0 && turn == 0;
    const bool drive = safety.update(config::calibrated(), freshInput(now), neutral,
                                     deadman, stopButton, acknowledge);
    if (!drive) {
        stopAll(now);
        return;
    }
    const auto requested = control::mix(forward, right, turn, config::kMaxRpm);
    for (unsigned i = 0; i < 4; ++i) {
        targets[i] = control::slew(targets[i], requested[i],
                                   config::kAccelerationRpmPerSecond * dt);
        float output = 0;
        if (std::fabs(targets[i]) < 0.5f) {
            pids[i].reset(rpm[i]);
        } else {
            output = pids[i].update(targets[i], rpm[i], dt);
            // Do not use active reverse torque as a speed brake.
            if (output * targets[i] < 0) output = 0;
        }
        const float guarded = reversals[i].apply(output, now);
        if (guarded == 0 && output != 0) pids[i].reset(rpm[i]);
        writeMotor(i, guarded);

        // Missing, reversed, or implausible encoder feedback latches a fault.
        const bool commanded = std::fabs(targets[i]) > 12 && std::fabs(duties[i]) > 0.25f;
        const bool wrongFeedback = commanded &&
            (std::fabs(rpm[i]) < 2 || rpm[i] * targets[i] < 0);
        badFeedbackMs[i] = wrongFeedback ? badFeedbackMs[i] + gapUs / 1000 : 0;
        if (badFeedbackMs[i] >= config::kFeedbackFaultMs ||
            std::fabs(rpm[i]) > config::kRatedRpm * 1.5f) {
            safety.trip(config::kWheels[i].name);
            stopAll(now);
            break;
        }
    }
}

const char* stateName() {
    switch (safety.state) {
        case control::State::Locked: return "CALIBRATION LOCK";
        case control::State::WaitNeutral: return "RELEASE R2 / CENTER";
        case control::State::Ready: return "READY - HOLD R2";
        case control::State::Driving: return "DRIVING";
        case control::State::Fault: return "FAULT - X TO RESET";
    }
    return "?";
}

void telemetry(uint32_t now) {
    // One compact 5 Hz frame. Serial writes are skipped if the TX buffer is full.
    char line[240];
    const int length = snprintf(line, sizeof(line),
        "%lu,%u,%.1f,%.1f,%.2f,%ld,%.1f,%.1f,%.2f,%ld,"
        "%.1f,%.1f,%.2f,%ld,%.1f,%.1f,%.2f,%ld\n",
        static_cast<unsigned long>(now), static_cast<unsigned>(safety.state),
        targets[0], rpm[0], duties[0], static_cast<long>(static_cast<int32_t>(totals[0])),
        targets[1], rpm[1], duties[1], static_cast<long>(static_cast<int32_t>(totals[1])),
        targets[2], rpm[2], duties[2], static_cast<long>(static_cast<int32_t>(totals[2])),
        targets[3], rpm[3], duties[3], static_cast<long>(static_cast<int32_t>(totals[3])));
    if (length > 0 && length < static_cast<int>(sizeof(line)) &&
        Serial.availableForWrite() >= length) Serial.write(
            reinterpret_cast<const uint8_t*>(line), length);

    if (!spriteReady) return;
    screen.fillSprite(TFT_BLACK);
    screen.setTextFont(1);
    screen.setTextSize(1);
    screen.setTextColor(safety.state == control::State::Driving ? TFT_GREEN : TFT_YELLOW);
    screen.setCursor(0, 0);
    screen.println(stateName());
    screen.setTextColor(TFT_WHITE);
    screen.printf("DS4:%s  Bat:", freshInput(now) ? "OK" : "OFF");
    if (controllerBattery == 0 || !gamepad) screen.println("--");
    else screen.printf("%u%%\n", (controllerBattery - 1) * 100 / 254);
    screen.println("    TARGET  ACTUAL   PWM");
    for (unsigned i = 0; i < 4; ++i) {
        screen.printf("%s  %6.1f  %6.1f  %4.0f%%\n",
                      config::kWheels[i].name, targets[i], rpm[i], duties[i] * 100);
    }
    screen.println("RPM at gearbox output");
    if (safety.state == control::State::Fault) screen.printf("Fault: %s\n", safety.fault);
    else if (!config::calibrated()) screen.println("Set counts/rev + confirm");
    else screen.println("L-stick XY | L1/R1 turn");
    screen.println("R2 enable | O stop | X reset");
    screen.pushSprite(0, 0);
}
}  // namespace

void setup() {
    // Establish inactive motor inputs before starting display or Bluetooth.
    for (const auto& wheel : config::kWheels) {
        digitalWrite(wheel.in1, LOW);
        digitalWrite(wheel.in2, LOW);
        pinMode(wheel.in1, OUTPUT);
        pinMode(wheel.in2, OUTPUT);
    }
    for (unsigned i = 0; i < 4; ++i) {
        const auto& w = config::kWheels[i];
        for (unsigned j = 0; j < 2; ++j) {
            ledcSetup(2 * i + j, config::kPwmHz, config::kPwmBits);
            ledcWrite(2 * i + j, 0);
            ledcAttachPin(j == 0 ? w.in1 : w.in2, 2 * i + j);
        }
        encoders[i].b = static_cast<gpio_num_t>(w.encoderB);
        encoders[i].sign = w.encoderSign;
        pinMode(w.encoderA, INPUT);
        pinMode(w.encoderB, INPUT);
        attachInterruptArg(w.encoderA, encoderRise, &encoders[i], RISING);
    }
    Serial.setTxBufferSize(512);
    Serial.begin(115200);
    Serial.println("\nMecanum car: motor output locked unless calibration confirmed.");
    Serial.println("CSV: ms,state,(target_rpm,actual_rpm,duty,signed_count) x FL,FR,RL,RR");
    tft.init();
    tft.setRotation(1);
    tft.fillScreen(TFT_BLACK);
    pinMode(TFT_BL, OUTPUT);
    digitalWrite(TFT_BL, HIGH);
    screen.setColorDepth(8);
    spriteReady = screen.createSprite(240, 135) != nullptr;

    BP32.setup(connected, disconnected);
    BP32.enableVirtualDevice(false);
    // Persist exactly one controller in the allowlist; also check every callback.
    bd_addr_t address;
    std::memcpy(address, config::kControllerAddress, sizeof(address));
    uni_bt_allowlist_remove_all();
    uni_bt_allowlist_add_addr(address);
    uni_bt_allowlist_set_enabled(true);
    BP32.enableNewBluetoothConnections(true);
    // Retain pairing keys across restarts. Do not forget keys on each boot.

    esp_task_wdt_init(1, true);
    esp_task_wdt_add(nullptr);
    lastControlUs = micros();
}

void loop() {
    esp_task_wdt_reset();
    const uint32_t now = millis();
    pollController(now);
    // Act on these stops without waiting for the next PID tick.
    if (stopButton || !freshInput(now) || !deadman) {
        if (stopButton) safety.trip("STOP");
        else if (!freshInput(now) && safety.state == control::State::Driving)
            safety.trip("LINK TIMEOUT");
        else if (!deadman && safety.state == control::State::Driving)
            safety.state = control::State::WaitNeutral;
        stopAll(now);
    }
    const uint32_t timeUs = micros();
    const uint32_t gap = timeUs - lastControlUs;
    // Preserve a Cross rising edge until a control tick consumes it.
    static bool pendingAcknowledge = false;
    pendingAcknowledge = pendingAcknowledge || acknowledge;
    if (gap >= config::kControlPeriodUs) {
        lastControlUs = timeUs;
        acknowledge = pendingAcknowledge;
        controlTick(now, gap);
        pendingAcknowledge = false;
    }
    static uint32_t lastTelemetryMs = 0;
    if (static_cast<uint32_t>(now - lastTelemetryMs) >= 200) {
        lastTelemetryMs = now;
        telemetry(now);
    }
    delay(1);
}
