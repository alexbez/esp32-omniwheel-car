#include "BridgeInput.h"
#include "Config.h"
#include "Radio.h"
#include "RemoteControl.h"

#include <Bluepad32.h>
#include <TFT_eSPI.h>
#include <cstring>
#include <esp_task_wdt.h>
#include <uni.h>
#include <sdkconfig.h>

#if !CONFIG_ESP32_WIFI_SW_COEXIST_ENABLE
#error "This bridge requires a framework built with Wi-Fi/Bluetooth coexistence."
#endif

namespace {
Radio radio;
remote::BridgeInput source;
remote::Feedback feedback;
remote::BenchFeedback benchFeedback;
ControllerPtr gamepad = nullptr;
TFT_eSPI tft;
TFT_eSprite screen(&tft);
bool screenReady = false, watchdogReady = false, radioBroken = false;
uint32_t bridgeSession = 0, commandSequence = 0;

void connected(ControllerPtr ctl) {
    const auto properties = ctl->getProperties();
    if (gamepad || std::memcmp(properties.btaddr, config::kControllerAddress, 6) ||
        ctl->getModel() != Controller::CONTROLLER_TYPE_PS4Controller) {
        ctl->disconnect();
        return;
    }
    gamepad = ctl;
    source.disconnect();  // A connection alone is not fresh controller input.
    ctl->setColorLED(0, 40, 180);
    Serial.println("Allowed DS4 connected; release R2 and center controls.");
}

void disconnected(ControllerPtr ctl) {
    if (ctl != gamepad) return;
    gamepad = nullptr;
    source.disconnect();
}

void pollController(uint32_t now) {
    const bool updated = BP32.update();
    if (!updated || !gamepad || !gamepad->isConnected() ||
        !gamepad->isGamepad() || !gamepad->hasData()) return;
    uint16_t buttons = 0;
    if (gamepad->throttle() > 200) buttons |= wire::Deadman;
    if (gamepad->b()) buttons |= wire::Stop;
    if (gamepad->a()) buttons |= wire::Cross;
    if (gamepad->l1()) buttons |= wire::Left;
    if (gamepad->r1()) buttons |= wire::Right;
    source.sample(gamepad->axisX(), -gamepad->axisY(), buttons,
                  gamepad->battery(), now);
}

const char* stateName(uint8_t state) {
    switch (state) {
        case 0: return "CALIBRATION LOCK";
        case 1: return "RELEASE R2 / CENTER";
        case 2: return "READY - HOLD R2";
        case 3: return "DRIVING";
        case 4: return "FAULT - X TO RESET";
        default: return "?";
    }
}

void displayBench(uint32_t now) {
    const auto& bench = benchFeedback.value;
    const unsigned page = (now / 3000) % 3;
    screen.printf("ENCODER BENCH - USB ONLY [%u/3]\n", page + 1);
    screen.printf("%s / %s\n", wire::benchStateName(bench.state),
                  config::kWheels[bench.wheel].name);
    screen.printf("Fault: %s\n", bench.fault[0] ? bench.fault : "--");
    if (page == 0) {
        screen.printf("Powered:%s Index:%s\n", bench.flags & 1 ? "YES" : "OFF",
                      bench.flags & 2 ? "YES" : "OFF");
        screen.printf("Duty:%+.1f%% Index edges:%u\n", bench.duty * 0.1f, bench.indexEdges);
        for (unsigned i = 0; i < 4; ++i)
            screen.printf("%s count: %ld\n", config::kWheels[i].name,
                          static_cast<long>(bench.counts[i]));
        screen.printf("Car uptime: %lu ms\n", static_cast<unsigned long>(bench.uptimeMs));
    } else if (page == 1) {
        screen.println("RAW ENCODER EDGES");
        for (unsigned i = 0; i < 4; ++i)
            screen.printf("%s: %lu\n", config::kWheels[i].name,
                          static_cast<unsigned long>(bench.edges[i]));
        screen.printf("Expected CPR: %.3f\n", bench.expectedCprMilli * 0.001f);
        screen.printf("Pulses/motor rev: %.3f\n", bench.encoderPulsesMilli * 0.001f);
        screen.printf("Telemetry sequence: %lu\n", static_cast<unsigned long>(bench.sequence));
    } else if (bench.flags & 4) {
        screen.printf("LAST %s RESULT: %s\n", bench.flags & 8 ? "INDEXED" : "MANUAL",
                      bench.resultStatus == 1 ? "PASS" : bench.resultStatus == 2 ? "FAIL" : "N/A");
        screen.printf("%s turns:%u command:%+d\n", config::kWheels[bench.resultWheel].name,
                      bench.turns, bench.direction);
        screen.printf("Delta: %ld\n", static_cast<long>(bench.delta));
        screen.printf("CPR: %.3f Error: %.3f%%\n", bench.cprMilli * 0.001f, bench.errorMilli * 0.001f);
        screen.printf("Ratio (assumes 11): %.3f\n", bench.ratioMilli * 0.001f);
        screen.printf("Reference RPM: %.3f\n", bench.referenceRpmMilli * 0.001f);
        screen.printf("Duration: %lu ms\n", static_cast<unsigned long>(bench.durationMs));
    } else {
        screen.println("No completed result yet");
        screen.println("Use USB host tool + GPIO0");
        screen.println("DS4 cannot run bench motors");
    }
}

void display(uint32_t now) {
    if (!screenReady) return;
    const bool benchLive = benchFeedback.fresh(now);
    const bool live = (feedback.fresh(now) || benchLive) && radio.ready() && !radioBroken;
    const auto& car = feedback.value;
    screen.fillSprite(TFT_BLACK);
    screen.setTextFont(1);
    screen.setTextSize(1);
    screen.setCursor(0, 0);
    screen.setTextColor(live ? TFT_GREEN : TFT_YELLOW);
    screen.println("DS4 -> ESP-NOW -> WROVER");
    screen.setTextColor(TFT_WHITE);
    screen.printf("DS4:%s Bat:", source.fresh(now) ? "OK" : "OFF");
    if (!source.battery() || !source.fresh(now)) screen.println("--");
    else screen.printf("%u%%\n", (source.battery() - 1) * 100 / 254);
    screen.printf("CAR feedback:%s Ch:%u\n", live ? "OK" : "LOST", link_config::kChannel);
    if (live && benchLive) {
        displayBench(now);
    } else if (live) {
        screen.println(stateName(car.state));
        if ((now / 3000) % 2 == 0) {
            screen.println("    TARGET  ACTUAL   PWM  [1/2]");
            for (unsigned i = 0; i < 4; ++i)
                screen.printf("%s  %6.1f  %6.1f  %4.0f%%\n", config::kWheels[i].name,
                              car.target[i] * 0.1f, car.rpm[i] * 0.1f, car.duty[i] * 0.1f);
            screen.printf("Calibrated:%s Input:%s\n", car.flags & 1 ? "YES" : "NO",
                          car.flags & 2 ? "FRESH" : "STALE");
        } else {
            screen.println("ENCODER COUNTS / LINK          [2/2]");
            for (unsigned i = 0; i < 4; ++i)
                screen.printf("%s: %ld\n", config::kWheels[i].name, static_cast<long>(car.counts[i]));
            screen.printf("Car uptime: %lu ms\n", static_cast<unsigned long>(car.uptimeMs));
            screen.printf("RX DS4 battery raw: %u\n", car.battery);
            screen.printf("Frame:%lu Command ACK:%lu\n", static_cast<unsigned long>(car.sequence),
                          static_cast<unsigned long>(car.commandSequence));
        }
        screen.printf("RX age:%u DS4 age:%u ms\n", car.radioAgeMs, car.sourceAgeMs);
        if (car.state == 4) screen.printf("Fault: %s\n", wire::faultName(car.fault));
        else screen.println("R2 run | O stop | X reset");
    } else {
        screen.println("NO CONFIRMED CAR STATUS");
        if (!link_config::configured()) screen.println("Provision STA MACs + keys");
        else if (!radio.ready() || radioBroken) screen.println("Radio fault: reboot/check");
        else screen.println("Check car power / peer / channel");
        screen.println("No automatic motion resume");
    }
    screen.pushSprite(0, 0);
}
}  // namespace

void setup() {
    Serial.setTxBufferSize(512);
    Serial.begin(115200);
    Serial.println("\nT-Display DS4 / ESP-NOW bridge. No motor outputs.");
    tft.init();
    tft.setRotation(1);
    tft.fillScreen(TFT_BLACK);
    pinMode(TFT_BL, OUTPUT);
    digitalWrite(TFT_BL, HIGH);
    screen.setColorDepth(8);
    screenReady = screen.createSprite(240, 135) != nullptr;

    radio.begin(true);  // Start Wi-Fi STA before Bluetooth; never join a router.
    bridgeSession = newSession();
    BP32.setup(connected, disconnected);
    BP32.enableVirtualDevice(false);
    bd_addr_t address;
    std::memcpy(address, config::kControllerAddress, sizeof(address));
    uni_bt_allowlist_remove_all();
    uni_bt_allowlist_add_addr(address);
    uni_bt_allowlist_set_enabled(true);
    BP32.enableNewBluetoothConnections(true);
    const esp_err_t watchdogInit = esp_task_wdt_init(1, true);
    watchdogReady = watchdogInit == ESP_OK && esp_task_wdt_add(nullptr) == ESP_OK;
    if (!watchdogReady) Serial.println("Watchdog setup failed: control relay disabled.");
}

void loop() {
    if (watchdogReady) esp_task_wdt_reset();
    const uint32_t now = millis();
    pollController(now);
    if (radio.takeOverflow()) {
        feedback.invalidate();
        benchFeedback.invalidate();
        radioBroken = true;  // Fail closed; reboot after investigating overflow.
    }
    if (radio.stalled(now)) radioBroken = true;
    RadioEvent event;
    for (unsigned n = 0; n < 7 && radio.pop(event); ++n) {
        wire::Telemetry frame;
        wire::BenchTelemetry bench;
        if (wire::decode(event.data, event.size, frame)) {
            if (feedback.accept(frame, event.at, now, bridgeSession))
                benchFeedback.invalidate();
        } else if (wire::decode(event.data, event.size, bench)) {
            if (benchFeedback.accept(bench, event.at, now))
                feedback.invalidate();
        }
    }
    static uint32_t lastSend = 0;
    if (now - lastSend >= link_config::kCommandPeriodMs) {
        lastSend = now;
        // Session nonce comes from application telemetry, not delivery callbacks.
        if (feedback.value.carSession && !benchFeedback.fresh(now)) {
            const bool live = watchdogReady && !radioBroken && feedback.fresh(now);
            const auto command = source.command(feedback.value.carSession, bridgeSession,
                                                  ++commandSequence, now, live);
            uint8_t packet[wire::kCommandSize];
            wire::encode(command, packet);
            radio.send(packet, sizeof(packet), now);
        }
    }
    static uint32_t lastDisplay = 0;
    if (now - lastDisplay >= 200) {
        lastDisplay = now;
        display(now);
    }
    delay(1);
}
