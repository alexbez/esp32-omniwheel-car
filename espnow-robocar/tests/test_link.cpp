#include "BridgeInput.h"
#include "RemoteControl.h"

#include <cassert>
#include <iostream>
#include <vector>

namespace {
wire::Command command(uint32_t sequence = 1, uint16_t buttons = wire::Connected) {
    wire::Command c;
    c.carSession = 10;
    c.bridgeSession = 20;
    c.sequence = c.sample = sequence;
    c.ageMs = 0;
    c.buttons = buttons;
    return c;
}
bool deliver(remote::Receiver& r, wire::Command c, uint32_t now) {
    uint8_t bytes[wire::kCommandSize];
    wire::encode(c, bytes);
    wire::Command decoded;
    assert(wire::decode(bytes, sizeof(bytes), decoded));
    return r.receive(decoded, now, now);
}
void arm(remote::Receiver& r, uint32_t now = 0) {
    assert(deliver(r, command(), now));
    assert(!r.tick(true, now));
    assert(r.safety.state == control::State::Ready);
    assert(deliver(r, command(2, wire::Connected | wire::Deadman), now + 20));
    assert(r.tick(true, now + 20));
}
void testProtocol() {
    static_assert(wire::kCommandSize < 250 && wire::kTelemetrySize < 250, "ESP-NOW v1 limits");
    auto c = command(0x12345678, wire::Connected | wire::Deadman | wire::Right);
    c.x = -512; c.y = 511; c.ageMs = 123;
    c.stopEvent = UINT32_MAX; c.resetEvent = 8; c.battery = 255;
    uint8_t bytes[wire::kCommandSize];
    wire::encode(c, bytes);
    assert(bytes[0] == 'O' && bytes[4] == wire::kVersion && bytes[5] == 1);
    assert(bytes[6] == 44 && bytes[7] == 0);
    assert(bytes[16] == 0x78 && bytes[19] == 0x12);
    wire::Command d;
    assert(wire::decode(bytes, sizeof(bytes), d));
    assert(d.x == -512 && d.y == 511 && d.ageMs == 123 && d.battery == 255);
    assert(d.stopEvent == UINT32_MAX && d.resetEvent == 8 && d.sequence == c.sequence);
    for (size_t size = 0; size < sizeof(bytes); ++size)
        assert(!wire::decode(bytes, size, d));
    assert(!wire::decode(nullptr, sizeof(bytes), d));
    assert(!wire::decode(bytes, sizeof(bytes) + 1, d));
    for (unsigned byte : {0U, 4U, 5U, 6U, 41U, 42U, 43U}) {
        uint8_t copy[wire::kCommandSize];
        std::memcpy(copy, bytes, sizeof(copy));
        copy[byte] ^= 0x80;
        assert(!wire::decode(copy, sizeof(copy), d));
    }
    for (auto invalid : {513, -513, 32767, -32768}) {
        c.x = invalid;
        wire::encode(c, bytes);
        assert(!wire::decode(bytes, sizeof(bytes), d));
    }
    c = command();
    c.buttons = 0; c.x = 1;
    assert(!wire::valid(c));
    c.x = 0; c.buttons = wire::Deadman;
    assert(!wire::valid(c));
    c.buttons = wire::Connected | 128;
    assert(!wire::valid(c));
    c = command(); c.carSession = 0;
    assert(!wire::valid(c));

    wire::Telemetry t, out;
    t.carSession = 10; t.bridgeSession = 20; t.sequence = UINT32_MAX;
    t.state = 4; t.fault = wire::Fault::FL; t.flags = 3;
    t.target[0] = -400; t.rpm[0] = -723; t.duty[0] = -650;
    uint8_t telemetry[wire::kTelemetrySize];
    wire::encode(t, telemetry);
    assert(wire::decode(telemetry, sizeof(telemetry), out));
    assert(out.target[0] == -400 && out.rpm[0] == -723 && out.duty[0] == -650);
    assert(out.fault == wire::Fault::FL && out.sequence == UINT32_MAX);
    assert(!wire::decode(telemetry, sizeof(telemetry), d));  // Wrong packet type.
    for (size_t size = 0; size < sizeof(telemetry); ++size)
        assert(!wire::decode(telemetry, size, out));
    telemetry[24] = 5;
    assert(!wire::decode(telemetry, sizeof(telemetry), out));
    t.target[0] = 601;
    wire::encode(t, telemetry);
    assert(!wire::decode(telemetry, sizeof(telemetry), out));
    t.target[0] = 0; t.duty[0] = 1001;
    wire::encode(t, telemetry);
    assert(!wire::decode(telemetry, sizeof(telemetry), out));
    assert(wire::age16(UINT32_MAX) == UINT16_MAX);
    assert(wire::newer(0, UINT32_MAX));
    assert(!wire::newer(UINT32_MAX, 0) && !wire::newer(1, 1));
}
void testArming() {
    remote::Receiver r(10);
    auto c = command(1, wire::Connected | wire::Deadman);
    assert(deliver(r, c, 0));
    assert(!r.tick(true, 0));  // R2 held at startup never arms.
    c = command(2);
    c.x = 512;
    assert(deliver(r, c, 20) && !r.tick(true, 20));
    assert(deliver(r, command(3), 40) && !r.tick(true, 40));
    assert(r.safety.state == control::State::Ready);
    c = command(4, wire::Connected | wire::Deadman);
    c.y = 512;
    assert(deliver(r, c, 60) && !r.tick(true, 60));  // Non-neutral press.
    assert(deliver(r, command(5), 80) && !r.tick(true, 80));
    assert(deliver(r, command(6, wire::Connected | wire::Deadman), 100));
    assert(r.tick(true, 100));
    c = command(7, wire::Connected | wire::Deadman | wire::Right);
    c.y = 512;
    assert(deliver(r, c, 120) && r.tick(true, 120));
    assert(r.forward() == 1 && r.turn() == 0.5f);
    assert(deliver(r, command(8), 140) && !r.tick(true, 140));  // Release stops.
    remote::Receiver locked(10);
    assert(deliver(locked, command(), 0) && !locked.tick(false, 0));
    assert(locked.safety.state == control::State::Locked);

    remote::Receiver queued(10);
    arm(queued);
    assert(deliver(queued, command(3), 40));  // Release, then press before tick.
    assert(deliver(queued, command(4, wire::Connected | wire::Deadman), 41));
    assert(!queued.tick(true, 41));
    remote::Receiver invalidPress(10);
    assert(deliver(invalidPress, command(), 0) && !invalidPress.tick(true, 0));
    c = command(2, wire::Connected | wire::Deadman); c.x = 512;
    assert(deliver(invalidPress, c, 20));  // Displaced press, then held centered.
    assert(deliver(invalidPress, command(3, wire::Connected | wire::Deadman), 21));
    assert(!invalidPress.tick(true, 21));
}
void testFreshness() {
    remote::Receiver r(10);
    arm(r);
    const auto c = command(2, wire::Connected | wire::Deadman);
    assert(!deliver(r, c, 100));  // Duplicate must not refresh the radio deadline.
    assert(!r.tick(true, 171) && r.rotateRequested);
    assert(r.safety.state == control::State::Fault);

    remote::Receiver repeated(10);
    arm(repeated);
    auto heartbeat = command(3, wire::Connected | wire::Deadman);
    heartbeat.sample = 2;
    for (uint32_t now : {100U, 200U}) {
        heartbeat.ageMs = 0;  // Even a falsely reset age cannot renew this sample.
        assert(deliver(repeated, heartbeat, now));
        assert(repeated.tick(true, now));
        ++heartbeat.sequence;
    }
    assert(!repeated.tick(true, 271) && repeated.rotateRequested);
    assert(!std::strcmp(repeated.safety.fault, "DS4 TIMEOUT"));

    remote::Receiver stale(10);
    auto old = command();
    old.ageMs = 251;
    assert(deliver(stale, old, 1000));
    assert(!stale.tick(true, 1000) && stale.rotateRequested);
    remote::Receiver queued(10);
    assert(!queued.receive(command(), 0, 151));

    remote::Receiver gap(10);
    arm(gap);
    assert(!deliver(gap, command(3), 171));  // A new packet cannot hide an expired gap.
    assert(gap.rotateRequested);
    remote::Receiver disconnect(10);
    arm(disconnect);
    assert(deliver(disconnect, command(3, 0), 40));
    assert(!disconnect.tick(true, 40) && disconnect.rotateRequested);
}
void testEventsAndOrdering() {
    remote::Receiver r(10);
    arm(r);
    auto c = command(3);
    c.stopEvent = 1;  // Press and release were both between radio sends.
    assert(deliver(r, c, 40) && !r.tick(true, 40));
    assert(r.safety.state == control::State::Fault);
    auto old = command(2, wire::Connected | wire::Deadman);
    assert(!deliver(r, old, 60));
    c.sequence = c.sample = 4;
    c.resetEvent = 1;
    c.buttons |= wire::Deadman;
    assert(deliver(r, c, 60) && !r.tick(true, 60));
    assert(r.safety.state == control::State::Fault);  // Unsafe reset consumed, not deferred.
    c.sequence = c.sample = 5; c.buttons = wire::Connected;
    assert(deliver(r, c, 80) && !r.tick(true, 80));
    assert(r.safety.state == control::State::Fault);
    c.sequence = c.sample = 6; ++c.resetEvent;
    assert(deliver(r, c, 100) && !r.tick(true, 100));
    assert(r.safety.state == control::State::WaitNeutral);
    assert(!deliver(r, c, 110));  // Reset event cannot execute twice.

    // New stop and reset seen together are ambiguous: stop wins.
    c.sequence = c.sample = 7; ++c.stopEvent; ++c.resetEvent;
    assert(deliver(r, c, 120) && !r.tick(true, 120));
    assert(r.safety.state == control::State::Fault);
    // A later stop also cancels an earlier unconsumed reset in the same loop.
    c.sequence = c.sample = 8; ++c.resetEvent;
    assert(deliver(r, c, 140));
    c.sequence = c.sample = 9; ++c.stopEvent;
    assert(deliver(r, c, 141) && !r.tick(true, 141));
    assert(r.safety.state == control::State::Fault);
    // Older sample or event counters cannot refresh an otherwise newer packet.
    auto bad = c; ++bad.sequence; --bad.sample;
    assert(!deliver(r, bad, 150));
    bad = c; ++bad.sequence; ++bad.sample; --bad.stopEvent;
    assert(!deliver(r, bad, 150));
}
void testSessionsAndRollover() {
    remote::Receiver r(10);
    arm(r);
    auto c = command(3);
    c.bridgeSession = 21;
    assert(!deliver(r, c, 40) && r.rotateRequested);
    assert(r.safety.state == control::State::Fault);
    r.rotate(11);
    assert(!deliver(r, c, 60));  // Old receiver challenge is invalid.
    c.carSession = 11;
    c.buttons |= wire::Deadman;
    assert(deliver(r, c, 60) && !r.tick(true, 60));
    assert(r.safety.state == control::State::Fault);  // Never auto-clear on reconnect.

    remote::Receiver reboot(12);
    c.carSession = 12;
    assert(deliver(reboot, c, 0) && !reboot.tick(true, 0));
    assert(reboot.safety.state == control::State::WaitNeutral);

    remote::Receiver wrap(10);
    c = command(UINT32_MAX);
    c.stopEvent = c.resetEvent = UINT32_MAX;
    assert(deliver(wrap, c, UINT32_MAX - 30));
    assert(!wrap.tick(true, UINT32_MAX - 30));
    c.sequence = c.sample = 0; c.buttons |= wire::Deadman;
    assert(deliver(wrap, c, 10) && wrap.tick(true, 10));
    c.sequence = c.sample = 1; c.stopEvent = 0; c.buttons = wire::Connected;
    assert(deliver(wrap, c, 20) && !wrap.tick(true, 20));
    assert(wrap.safety.state == control::State::Fault);
    c.sequence = c.sample = 2; c.resetEvent = 0;
    assert(deliver(wrap, c, 30) && !wrap.tick(true, 30));
    assert(wrap.safety.state == control::State::WaitNeutral);
}
void testBridgeAndFeedback() {
    remote::BridgeInput bridge;
    assert(!bridge.fresh(0));
    bridge.sample(900, -900, wire::Deadman | wire::Stop | wire::Cross, 255, 0);
    auto c = bridge.command(10, 20, 1, 20, true);
    assert(c.x == 512 && c.y == -512 && c.ageMs == 20);
    assert(c.stopEvent == 1 && c.resetEvent == 0);  // Unsafe Cross is never authorized.
    bridge.sample(0, 0, wire::Stop | wire::Cross, 255, 20);
    c = bridge.command(10, 20, 2, 40, true);
    assert(c.stopEvent == 1 && c.resetEvent == 0);
    const uint32_t sample = c.sample;
    c = bridge.command(10, 20, 3, 271, true);
    assert(c.sample == sample && !(c.buttons & wire::Connected) && c.x == 0 && c.y == 0);
    c = bridge.command(10, 20, 4, 40, false);  // Return path lost.
    assert(!(c.buttons & (wire::Connected | wire::Deadman)));
    bridge.disconnect();
    assert(!bridge.fresh(40));
    bridge.sample(0, 0, 0, 0, UINT32_MAX - 10);
    assert(bridge.fresh(10));
    bridge.sample(0, 0, wire::Cross, 0, 20);
    assert(bridge.command(10, 20, 5, 20, true).resetEvent == 1);
    bridge.sample(0, 0, wire::Cross, 0, 21);
    assert(bridge.command(10, 20, 6, 21, true).resetEvent == 1);

    remote::Feedback feedback;
    wire::Telemetry t;
    t.carSession = 10; t.bridgeSession = 20; t.sequence = 1;
    assert(feedback.accept(t, 0, 0, 20) && feedback.fresh(500));
    assert(!feedback.accept(t, 400, 400, 20) && !feedback.fresh(501));
    ++t.sequence; t.bridgeSession = 30;
    assert(!feedback.accept(t, 501, 501, 20));
    t.bridgeSession = 20;
    assert(!feedback.accept(t, 0, 501, 20));  // Backlogged telemetry is not live.
    assert(feedback.accept(t, 600, 600, 20));
    t.carSession = 11; t.bridgeSession = 0; t.sequence = 1;
    assert(feedback.accept(t, 700, 700, 20));  // Reboot handshake before binding.
    feedback.invalidate();
    assert(!feedback.fresh(700));

    // Deterministic byte-pattern inputs exercise all length gates under ASan.
    uint32_t random = 1;
    for (unsigned trial = 0; trial < 2000; ++trial) {
        uint8_t packet[wire::kMaxSize];
        for (auto& byte : packet) {
            random = random * 1664525U + 1013904223U;
            byte = static_cast<uint8_t>(random >> 24);
        }
        wire::Command ignored;
        wire::Telemetry status;
        wire::decode(packet, trial % (sizeof(packet) + 1), ignored);
        wire::decode(packet, trial % (sizeof(packet) + 1), status);
    }
}
}  // namespace
int main() {
    testProtocol();
    testArming();
    testFreshness();
    testEventsAndOrdering();
    testSessionsAndRollover();
    testBridgeAndFeedback();
    std::cout << "PASS: link wire format, arming, freshness, events, sessions/wrap, bridge/feedback\n";
}
