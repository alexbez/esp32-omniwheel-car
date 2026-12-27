#include "Control.h"
#include "Config.h"
#include "Radio.h"
#include "RemoteControl.h"
#include "StatusLed.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_task_wdt.h>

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
remote::Receiver receiver(1);
control::Safety& safety = receiver.safety;
Radio radio;
status_led::StatusLed statusLed;
bool watchdogReady = false;
bool radioBroken = false;
uint32_t lastControlUs = 0;

void IRAM_ATTR encoderRise(void* arg) {
    auto* e = static_cast<Encoder*>(arg);
    const int delta = gpio_get_level(e->b) ? e->sign : -e->sign;
    portENTER_CRITICAL_ISR(&encoderMux);
    e->count += static_cast<uint32_t>(delta);
    portEXIT_CRITICAL_ISR(&encoderMux);
}

int16_t scaled(float value, float factor) {
    if (!std::isfinite(value)) return 0;
    return static_cast<int16_t>(std::lround(control::clamp(value * factor, -32767, 32767)));
}

void returnTelemetry(uint32_t now) {
    static uint32_t sequence = 0;
    wire::Telemetry frame;
    frame.carSession = receiver.session();
    frame.bridgeSession = receiver.bridgeSession();
    frame.sequence = ++sequence;
    frame.commandSequence = receiver.sequence();
    frame.state = static_cast<uint8_t>(safety.state);
    frame.fault = wire::faultCode(safety.fault);
    frame.flags = (config::calibrated() ? 1 : 0) | (receiver.fresh(now) ? 2 : 0);
    frame.battery = receiver.battery();
    frame.radioAgeMs = wire::age16(receiver.radioAge(now));
    frame.sourceAgeMs = wire::age16(receiver.sourceAge(now));
    frame.uptimeMs = now;
    for (unsigned i = 0; i < 4; ++i) {
        frame.target[i] = scaled(targets[i], 10);
        frame.rpm[i] = scaled(rpm[i], 10);
        frame.duty[i] = scaled(duties[i], 1000);
        frame.counts[i] = wire::signedCount(totals[i]);
    }
    uint8_t packet[wire::kTelemetrySize];
    wire::encode(frame, packet);
    radio.send(packet, sizeof(packet), now);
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

void receiveRadio(uint32_t now) {
    if (radio.takeOverflow()) {
        receiver.trip(wire::Fault::Queue);
        receiver.rotate(newSession());
    }
    RadioEvent event;
    // Capacity is seven queued events. New arrivals cannot starve control work.
    for (unsigned n = 0; n < 7 && radio.pop(event); ++n) {
        wire::Command command;
        if (wire::decode(event.data, event.size, command))
            receiver.receive(command, event.at, now);
    }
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

void controlTick(uint32_t now, uint32_t gapUs, bool drive) {
    const float dt = gapUs * 1.0e-6f;
    sampleEncoders(dt);
    if (gapUs > config::kMaxControlGapUs) {
        receiver.trip(wire::Fault::Overrun);
        drive = false;
    }
    if (!drive) {
        stopAll(now);
        return;
    }
    const auto requested = control::mix(receiver.forward(), receiver.right(),
                                        receiver.turn(), config::kMaxRpm);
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
}
}  // namespace

void setup() {
    // Establish inactive motor inputs before starting the radio. No local display.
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
    statusLed.begin(millis());
    Serial.setTxBufferSize(512);
    Serial.begin(115200);
    Serial.println("\nESP-NOW WROVER car: motor output locked unless calibration confirmed.");
    Serial.println("CSV: ms,state,(target_rpm,actual_rpm,duty,signed_count) x FL,FR,RL,RR");
    const bool radioReady = radio.begin(false);
    receiver.rotate(newSession());
    if (!radioReady) receiver.trip(wire::Fault::Radio);
    const esp_err_t watchdogInit = esp_task_wdt_init(1, true);
    watchdogReady = watchdogInit == ESP_OK && esp_task_wdt_add(nullptr) == ESP_OK;
    if (!watchdogReady) receiver.trip(wire::Fault::Watchdog);
    lastControlUs = micros();
}

void loop() {
    if (watchdogReady) esp_task_wdt_reset();
    const uint32_t now = millis();
    receiveRadio(now);
    if (radio.stalled(now)) {
        radioBroken = true;  // Reboot required; never guess at late TX completion.
        receiver.trip(wire::Fault::Radio);
    }
    bool drive = watchdogReady && radio.ready() && !radioBroken &&
                 receiver.tick(config::calibrated(), now);
    if (receiver.rotateRequested) {
        receiver.rotate(newSession());
        drive = false;
    }
    if (!drive) stopAll(now);  // Do not wait for the next 50 Hz PID tick.
    const uint32_t timeUs = micros();
    const uint32_t gap = timeUs - lastControlUs;
    if (gap >= config::kControlPeriodUs) {
        lastControlUs = timeUs;
        controlTick(now, gap, drive);
    }
    static uint32_t lastReturnMs = 0;
    if (now - lastReturnMs >= link_config::kTelemetryPeriodMs) {
        lastReturnMs = now;
        returnTelemetry(now);
    }
    static uint32_t lastTelemetryMs = 0;
    if (static_cast<uint32_t>(now - lastTelemetryMs) >= 200) {
        lastTelemetryMs = now;
        telemetry(now);
    }
    statusLed.update(status_led::driving(safety.state, receiver.fresh(now)), now);
    delay(1);
}
