#include "EncoderVerification.h"
#include "Radio.h"
#include "StatusLed.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_task_wdt.h>
#include <cstdarg>

namespace {
namespace limits = verification_config;
verification::Session session;
struct Encoder {
    volatile uint32_t count = 0;
    volatile uint32_t edges = 0;
    gpio_num_t b = GPIO_NUM_13;
    int sign = 1;
};
Encoder encoders[4];
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
struct IndexEdge {
    uint32_t ms;
    uint32_t counts[4];
};
constexpr unsigned kIndexCapacity = 16;
IndexEdge indexQueue[kIndexCapacity];
volatile unsigned indexHead = 0;
volatile unsigned indexTail = 0;
volatile bool indexOverflow = false;
volatile bool collectIndex = false;

// Event messages are retried without blocking; periodic status may be skipped.
constexpr unsigned kTxCapacity = 8;
constexpr unsigned kMessageSize = 640;
char tx[kTxCapacity][kMessageSize];
unsigned txHead = 0;
unsigned txTail = 0;
char input[96];
unsigned inputLength = 0;
bool discardInput = false;
uint32_t inputAt = 0;
Radio radio;
status_led::StatusLed statusLed;
uint32_t benchSession = 0;
bool resultSeen = false;
bool watchdogReady = false;

void IRAM_ATTR encoderRise(void* arg) {
    auto* encoder = static_cast<Encoder*>(arg);
    const int delta = gpio_get_level(encoder->b) ? encoder->sign : -encoder->sign;
    portENTER_CRITICAL_ISR(&encoderMux);
    encoder->count += static_cast<uint32_t>(delta);
    ++encoder->edges;
    portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR outputIndex() {
    portENTER_CRITICAL_ISR(&encoderMux);
    if (collectIndex) {
        const unsigned next = (indexHead + 1) % kIndexCapacity;
        if (next == indexTail) {
            indexOverflow = true;
        } else {
            indexQueue[indexHead].ms = millis();
            for (unsigned i = 0; i < 4; ++i)
                indexQueue[indexHead].counts[i] = encoders[i].count;
            indexHead = next;
        }
    }
    portEXIT_CRITICAL_ISR(&encoderMux);
}

verification::Snapshot snapshot() {
    verification::Snapshot sample;
    portENTER_CRITICAL(&encoderMux);
    for (unsigned i = 0; i < 4; ++i) {
        sample.counts[i] = encoders[i].count;
        sample.edges[i] = encoders[i].edges;
    }
    portEXIT_CRITICAL(&encoderMux);
    return sample;
}

bool popIndex(IndexEdge& edge) {
    bool available = false;
    portENTER_CRITICAL(&encoderMux);
    if (indexTail != indexHead) {
        edge = indexQueue[indexTail];
        indexTail = (indexTail + 1) % kIndexCapacity;
        available = true;
    }
    portEXIT_CRITICAL(&encoderMux);
    return available;
}

void outputs(uint32_t now) {
    const float requested = limits::kPoweredTestsEnabled && watchdogReady
        ? session.duty(now) : 0;
    for (unsigned i = 0; i < 4; ++i) {
        const float physical = i == session.wheel
            ? requested * config::kWheels[i].motorSign : 0;
        const uint32_t pwm = static_cast<uint32_t>(
            std::fabs(physical) * ((1U << config::kPwmBits) - 1));
        if (physical >= 0) {
            ledcWrite(i * 2 + 1, 0);
            ledcWrite(i * 2, pwm);
        } else {
            ledcWrite(i * 2, 0);
            ledcWrite(i * 2 + 1, pwm);
        }
    }
    portENTER_CRITICAL(&encoderMux);
    const bool running = session.state == verification::State::Running;
    if (!running || !collectIndex) {
        indexTail = indexHead;
        indexOverflow = false;
    }
    collectIndex = running;
    portEXIT_CRITICAL(&encoderMux);
}

void message(const char* format, ...) {
    const unsigned next = (txHead + 1) % kTxCapacity;
    if (next == txTail) {
        session.abort("TX_BACKPRESSURE", millis());
        return;
    }
    va_list args;
    va_start(args, format);
    const int size = vsnprintf(tx[txHead], kMessageSize, format, args);
    va_end(args);
    if (size <= 0 || size >= static_cast<int>(kMessageSize)) {
        session.abort("TX_MESSAGE_OVERFLOW", millis());
        return;
    }
    txHead = next;
}

void flushMessage() {
    if (txTail == txHead) return;
    const size_t length = std::strlen(tx[txTail]);
    if (Serial.availableForWrite() >= static_cast<int>(length)) {
        Serial.write(reinterpret_cast<const uint8_t*>(tx[txTail]), length);
        txTail = (txTail + 1) % kTxCapacity;
    }
}

void hello() {
    message("{\"type\":\"hello\",\"protocol\":1,\"powered\":%s,\"index\":%s,"
            "\"expected_cpr\":%.0f,\"encoder_pulses\":%.0f}\n",
            limits::kPoweredTestsEnabled ? "true" : "false",
            limits::kOutputIndexEnabled ? "true" : "false",
            config::kCountsPerWheelRev, limits::kEncoderPulsesPerMotorRev);
}

void status(uint32_t now, const verification::Snapshot& sample) {
    message("{\"type\":\"status\",\"state\":\"%s\",\"wheel\":\"%s\","
            "\"counts\":[%ld,%ld,%ld,%ld],\"duty\":%.3f,\"fault\":\"%s\","
            "\"index_edges\":%u,\"ms\":%lu,\"edges\":[%lu,%lu,%lu,%lu]}\n",
            verification::stateName(session.state),
            session.active() || session.state == verification::State::Complete
                ? config::kWheels[session.wheel].name : "-",
            static_cast<long>(verification::difference(sample.counts[0], 0)),
            static_cast<long>(verification::difference(sample.counts[1], 0)),
            static_cast<long>(verification::difference(sample.counts[2], 0)),
            static_cast<long>(verification::difference(sample.counts[3], 0)),
            session.duty(now), session.fault, session.indexEdges,
            static_cast<unsigned long>(now),
            static_cast<unsigned long>(sample.edges[0]),
            static_cast<unsigned long>(sample.edges[1]),
            static_cast<unsigned long>(sample.edges[2]),
            static_cast<unsigned long>(sample.edges[3]));
}

void events() {
    // Consume only when queue space exists, so result/abort events are not dropped.
    if ((txHead + 1) % kTxCapacity == txTail) return;
    if (session.abortReady) {
        message("{\"type\":\"abort\",\"reason\":\"%s\"}\n", session.fault);
        session.abortReady = false;
    }
    if ((txHead + 1) % kTxCapacity == txTail || !session.resultReady) return;
    const auto& r = session.result;
    resultSeen = true;
    char numbers[240];
    char referenceRpm[32] = "null";
    if (r.indexed && r.durationMs)
        snprintf(referenceRpm, sizeof(referenceRpm), "%.5f", r.referenceRpm);
    if (!std::strcmp(r.status, "NOT_MEASURED")) {
        std::strcpy(numbers, "\"cpr\":null,\"error_pct\":null,\"ratio_inferred\":null");
    } else {
        snprintf(numbers, sizeof(numbers),
                 "\"cpr\":%.5f,\"error_pct\":%.5f,\"ratio_inferred\":%.5f",
                 r.cpr, r.errorPercent, r.inferredRatio);
    }
    message("{\"type\":\"result\",\"mode\":\"%s\",\"wheel\":\"%s\","
            "\"command_direction\":%d,\"direction\":%d,\"turns\":%u,"
            "\"delta\":%ld,%s,\"status\":\"%s\",\"reference\":\"%s\","
            "\"ratio_status\":\"%s\",\"expected_cpr\":%.0f,"
            "\"duration_ms\":%lu,\"reference_rpm\":%s}\n",
            r.indexed ? "indexed" : "manual", config::kWheels[r.wheel].name,
            r.commandDirection, (r.delta > 0) - (r.delta < 0), r.turns,
            static_cast<long>(r.delta), numbers, r.status,
            r.indexed ? "output_index" : "manual_output_turns",
            r.delta ? "INFERRED_ASSUMING_11" : "NOT_MEASURED",
            config::kCountsPerWheelRev,
            static_cast<unsigned long>(r.durationMs), referenceRpm);
    session.resultReady = false;
}

const char* commandName(verification::Kind kind) {
    switch (kind) {
        case verification::Kind::Confirm: return "CONFIRM";
        case verification::Kind::Reset: return "RESET";
        case verification::Kind::Stop: return "STOP";
        case verification::Kind::Manual: return "MANUAL";
        case verification::Kind::End: return "END";
        case verification::Kind::Run: return "RUN";
        default: return "";
    }
}

void receive(uint32_t now, const verification::Snapshot& sample, bool held) {
    // A truncated command is never retained indefinitely or interpreted as a prefix.
    if (inputLength && now - inputAt > limits::kHeartbeatMs) {
        inputLength = 0;
        discardInput = true;
        session.abort("TRUNCATED_COMMAND", now);
    }
    for (unsigned processed = 0; processed < sizeof(input) && Serial.available(); ++processed) {
        const int value = Serial.read();
        if (value < 0) break;
        const char c = static_cast<char>(value);
        if (c == '\n') {
            if (discardInput) {
                discardInput = false;
                inputLength = 0;
                return;
            }
            input[inputLength] = '\0';
            const auto cmd = verification::parse(input);
            inputLength = 0;
            if (!session.command(cmd, now, sample, held)) return;
            if (cmd.kind == verification::Kind::Hello) hello();
            else if (cmd.kind == verification::Kind::Status) status(now, sample);
            else if (cmd.kind != verification::Kind::Heartbeat)
                message("{\"type\":\"ack\",\"command\":\"%s\"}\n", commandName(cmd.kind));
            return;  // At most one complete command per loop.
        }
        if (discardInput) continue;
        if ((static_cast<unsigned char>(c) < 32 && c != '\r' && c != '\t') ||
            static_cast<unsigned char>(c) > 126 || inputLength == sizeof(input) - 1) {
            discardInput = true;
            inputLength = 0;
            session.abort("INVALID_SERIAL_FRAME", now);
            continue;
        }
        input[inputLength++] = c;
        inputAt = now;
    }
}

void radioTelemetry(uint32_t now, const verification::Snapshot& sample) {
    static uint32_t sequence = 0;
    wire::BenchTelemetry frame;
    frame.session = benchSession;
    frame.sequence = ++sequence;
    frame.uptimeMs = now;
    frame.state = static_cast<uint8_t>(session.state);
    frame.wheel = session.wheel;
    frame.flags = (limits::kPoweredTestsEnabled ? 1 : 0) |
                  (limits::kOutputIndexEnabled ? 2 : 0) |
                  (resultSeen ? 4 : 0) | (resultSeen && session.result.indexed ? 8 : 0);
    for (unsigned i = 0; i < 4; ++i) {
        frame.counts[i] = verification::difference(sample.counts[i], 0);
        frame.edges[i] = sample.edges[i];
    }
    frame.duty = static_cast<int16_t>(wire::scaled32(session.duty(now)));
    frame.indexEdges = session.indexEdges;
    std::strncpy(frame.fault, session.fault, sizeof(frame.fault) - 1);
    frame.expectedCprMilli = wire::scaled32(config::kCountsPerWheelRev);
    frame.encoderPulsesMilli = wire::scaled32(limits::kEncoderPulsesPerMotorRev);
    if (resultSeen) {
        const auto& r = session.result;
        frame.resultStatus = !std::strcmp(r.status, "PASS") ? 1
            : !std::strcmp(r.status, "FAIL") ? 2 : 0;
        frame.delta = r.delta;
        frame.turns = r.turns;
        frame.direction = r.commandDirection;
        frame.resultWheel = r.wheel;
        frame.cprMilli = wire::scaled32(r.cpr);
        frame.errorMilli = wire::scaled32(r.errorPercent);
        frame.ratioMilli = wire::scaled32(r.inferredRatio);
        frame.durationMs = r.durationMs;
        frame.referenceRpmMilli = wire::scaled32(r.referenceRpm);
    }
    uint8_t packet[wire::kBenchTelemetrySize];
    wire::encode(frame, packet);
    radio.send(packet, sizeof(packet), now);  // Read-only best-effort display mirror.
}
}  // namespace

void setup() {
    // Set inactive direction inputs before initializing anything else.
    for (const auto& wheel : config::kWheels) {
        digitalWrite(wheel.in1, LOW);
        digitalWrite(wheel.in2, LOW);
        pinMode(wheel.in1, OUTPUT);
        pinMode(wheel.in2, OUTPUT);
    }
    for (unsigned i = 0; i < 4; ++i) {
        const auto& w = config::kWheels[i];
        for (unsigned j = 0; j < 2; ++j) {
            ledcSetup(i * 2 + j, config::kPwmHz, config::kPwmBits);
            ledcWrite(i * 2 + j, 0);
            ledcAttachPin(j ? w.in2 : w.in1, i * 2 + j);
        }
        encoders[i].b = static_cast<gpio_num_t>(w.encoderB);
        encoders[i].sign = w.encoderSign;
        pinMode(w.encoderA, INPUT);
        pinMode(w.encoderB, INPUT);
        attachInterruptArg(w.encoderA, encoderRise, &encoders[i], RISING);
    }
    pinMode(limits::kDeadmanPin, INPUT_PULLUP);
    pinMode(limits::kIndexOrStopPin, INPUT);  // External 10k pull-up to 3V3.
    if (limits::kOutputIndexEnabled)
        attachInterrupt(limits::kIndexOrStopPin, outputIndex, FALLING);
    statusLed.begin(millis());
    Serial.setTxBufferSize(2048);
    Serial.begin(115200);
    // Startup diagnostics precede the USB protocol hello. Radio is display-only:
    // USB heartbeat and the physical bench interlocks remain authoritative.
    radio.begin(false);
    benchSession = newSession();
    const esp_err_t watchdogInit = esp_task_wdt_init(1, true);
    const esp_err_t watchdogAdd = watchdogInit == ESP_OK
        ? esp_task_wdt_add(nullptr) : watchdogInit;
    watchdogReady = watchdogInit == ESP_OK && watchdogAdd == ESP_OK;
    session.tick(millis(), snapshot(), digitalRead(limits::kDeadmanPin) == LOW);
    if (!watchdogReady) session.abort("WATCHDOG_SETUP_FAILED", millis());
    hello();
}

void loop() {
    if (watchdogReady) esp_task_wdt_reset();
    const uint32_t now = millis();
    const auto sample = snapshot();
    const bool held = digitalRead(limits::kDeadmanPin) == LOW;
    const bool stop = !limits::kOutputIndexEnabled &&
                      digitalRead(limits::kIndexOrStopPin) == LOW;
    session.tick(now, sample, held, stop);
    if (!watchdogReady && session.state != verification::State::Fault)
        session.abort("WATCHDOG_SETUP_FAILED", now);
    bool overflow;
    portENTER_CRITICAL(&encoderMux);
    overflow = indexOverflow;
    portEXIT_CRITICAL(&encoderMux);
    if (overflow) session.abort("INDEX_QUEUE_OVERFLOW", now);
    IndexEdge edge;
    for (unsigned n = 0; n < kIndexCapacity && popIndex(edge); ++n)
        session.index(edge.ms, edge.counts[session.wheel], now);
    // Apply safety decisions before parsing, telemetry or serial I/O.
    outputs(now);
    events();
    receive(now, sample, held);
    outputs(now);
    events();
    static uint32_t lastStatus = 0;
    if (now - lastStatus >= 200) {
        lastStatus = now;
        if (txHead == txTail) status(now, sample);
        radioTelemetry(now, sample);
    }
    // Discard all inbound radio commands: the bench is controlled ONLY by USB.
    RadioEvent ignored;
    for (unsigned n = 0; n < 7 && radio.pop(ignored); ++n) {}
    radio.takeOverflow();
    // Never reapply duty using stale interlocks after telemetry/serial work.
    const uint32_t afterIo = millis();
    session.tick(afterIo, snapshot(), digitalRead(limits::kDeadmanPin) == LOW,
                 !limits::kOutputIndexEnabled &&
                 digitalRead(limits::kIndexOrStopPin) == LOW);
    outputs(afterIo);
    events();
    flushMessage();
    outputs(millis());  // Applies any TX queue fault before the next iteration.
    statusLed.update(status_led::bench(session.state, session.result.status), millis());
    delay(1);
}
