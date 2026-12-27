#include "EncoderVerification.h"

#include <cassert>
#include <iostream>
#include <limits>
#include <string>

namespace {
using verification::Command;
using verification::Kind;
using verification::Session;
using verification::Snapshot;
using verification::State;

struct Rig {
    Session s;
    Snapshot sample;
    uint32_t now;
    bool held = false;

    explicit Rig(bool powered = true, bool index = true, uint32_t start = 0)
        : s(powered, index), now(start) {
        s.tick(now, sample, held);
        advance(1100);
    }

    bool send(const char* text) {
        return s.command(verification::parse(text), now, sample, held);
    }

    void advance(uint32_t ms, bool heartbeat = true) {
        while (ms) {
            const uint32_t step = std::min(ms, 20U);
            now += step;
            if (heartbeat) send("HB");
            s.tick(now, sample, held);
            ms -= step;
        }
    }

    void move(int delta, unsigned wheel = 0) {
        sample.counts[wheel] += static_cast<uint32_t>(delta);
        sample.edges[wheel] += verification::magnitude(delta);
        advance(20);
    }

    void request(const char* run = "RUN FL 1 20 10") {
        assert(send("CONFIRM BENCH"));
        assert(send(run));
        assert(s.state == State::WaitRelease);
    }

    void start(const char* run = "RUN FL 1 20 10") {
        request(run);
        advance(60);
        assert(s.state == State::WaitPress);
        held = true;
        advance(20);
        assert(s.state == State::Running);
    }

    void edge(uint32_t count) {
        s.index(now, count, now);
    }
};

void fault(const Rig& rig, const char* expected) {
    assert(rig.s.state == State::Fault);
    assert(std::string(rig.s.fault) == expected);
    assert(rig.s.duty(rig.now) == 0);
}

void parser() {
    assert(verification_config::kDeadmanPin != verification_config::kIndexOrStopPin);
    for (const auto& wheel : config::kWheels) {
        for (auto pin : {wheel.in1, wheel.in2, wheel.encoderA, wheel.encoderB}) {
            assert(pin != verification_config::kDeadmanPin);
            assert(pin != verification_config::kIndexOrStopPin);
        }
    }
    assert(verification::parse("RUN FL -1 25 10").kind == Kind::Run);
    assert(verification::parse("MANUAL RR 50\r").wheel == 3);
    const char* bad[] = {"", "RUN", "RUN XX 1 20 10", "RUN FL 0 20 10",
                         "RUN FL 1 26 10", "RUN FL 1 20 0", "RUN FL 1 20 51",
                         "RUN FL 1 20 10 extra", "MANUAL FL 1junk", "MANUAL FL -1",
                         "HB RUN FL 1 20 10", "CONFIRM", "CONFIRM YES", "RESET now",
                         "RUN FL 1.0 20 10", "RUN FL 1 99999999999999 10"};
    for (const char* text : bad) assert(verification::parse(text).kind == Kind::Invalid);
    const std::string huge(96, 'A');
    assert(verification::parse(huge.c_str()).kind == Kind::Invalid);
    assert(verification::parse(nullptr).kind == Kind::Invalid);
}

void optInsAndAuthorization() {
    Rig disabled(false, true);
    assert(disabled.send("CONFIRM BENCH"));
    assert(!disabled.send("RUN FL 1 20 10"));
    fault(disabled, "POWERED_NOT_AUTHORIZED");
    Rig noReference(true, false);
    assert(noReference.send("CONFIRM BENCH"));
    assert(!noReference.send("RUN FL 1 20 10"));
    fault(noReference, "POWERED_NOT_AUTHORIZED");
    Rig noConfirm;
    assert(!noConfirm.send("RUN FL 1 20 10"));
    fault(noConfirm, "POWERED_NOT_AUTHORIZED");
    Rig expired;
    assert(expired.send("CONFIRM BENCH"));
    expired.advance(301, false);
    expired.send("HB");
    assert(!expired.send("RUN FL 1 20 10"));
    fault(expired, "POWERED_NOT_AUTHORIZED");
    Rig r;
    r.request();
    r.held = true;
    r.advance(200);
    assert(r.s.state == State::WaitRelease);
    assert(r.s.duty(r.now) == 0);
    r.held = false;
    r.advance(60);
    assert(r.s.state == State::WaitPress);
    r.held = true;
    r.advance(20);
    assert(r.s.state == State::Running);
    r.advance(200);
    assert(r.s.duty(r.now) > 0 && r.s.duty(r.now) <= 0.20f);
    r.held = false;
    r.advance(1);
    fault(r, "DEADMAN_RELEASED");
    r.advance(1100);
    assert(r.send("RESET"));
    assert(!r.send("RUN FL 1 20 10"));  // Confirmation is not persisted.
    fault(r, "POWERED_NOT_AUTHORIZED");
}

void boundariesAndDirections() {
    for (int direction : {1, -1}) {
        Rig r;
        r.start(direction == 1 ? "RUN FL 1 20 10" : "RUN FL -1 25 10");
        r.move(direction * 12);  // Startup is outside measurement.
        r.edge(r.sample.counts[0]);
        for (unsigned revolution = 0; revolution < 10; ++revolution) {
            for (unsigned chunk = 0; chunk < 22; ++chunk) r.move(direction * 50);
            r.move(direction * 33);
            assert(std::fabs(r.s.duty(r.now)) <= 0.25f);
            r.edge(r.sample.counts[0]);
        }
        assert(r.s.state == State::Complete);
        assert(r.s.resultReady && r.s.result.indexed);
        assert(r.s.result.delta == direction * 11330);
        assert(std::fabs(r.s.result.cpr - 1133) < 0.001f);
        assert(std::fabs(r.s.result.inferredRatio - 103) < 0.001f);
        assert(r.s.result.durationMs == 4600);
        assert(std::fabs(r.s.result.referenceRpm - 600000.0f / 4600) < 0.001f);
        assert(std::string(r.s.result.status) == "PASS");
        r.edge(r.sample.counts[0] + 100);  // Extra/coast-down edges ignored.
        assert(r.s.result.delta == direction * 11330);
        assert(r.s.duty(r.now) == 0);
        assert(!r.send("RUN FL -1 20 10"));  // Dwell cannot be bypassed.
        fault(r, "NOT_READY");
    }
}

void manualAndUnknown() {
    Rig r(false, false);
    assert(r.send("MANUAL FL 10"));
    for (unsigned i = 0; i < 1133; ++i) r.move(10);
    r.advance(1100);
    assert(r.send("END"));
    assert(r.s.resultReady && !r.s.result.indexed);
    assert(r.s.result.referenceRpm == 0);
    assert(std::string(r.s.result.status) == "PASS");
    r.advance(1100);
    assert(r.send("MANUAL FL 10"));
    r.advance(1100);
    assert(r.send("END"));
    assert(std::string(r.s.result.status) == "NOT_MEASURED");
    assert(r.s.result.inferredRatio == 0);
    r.advance(1100);
    assert(r.send("MANUAL FL 1"));
    r.move(100);
    r.move(-1);  // Manual direction reversals invalidate an otherwise close count.
    r.move(1034);
    r.advance(1100);
    assert(r.send("END"));
    assert(r.s.result.cpr == 1133);
    assert(std::string(r.s.result.status) == "FAIL");
    r.advance(1100);
    assert(r.send("MANUAL FL 10"));
    r.move(1, 2);
    fault(r, "OTHER_WHEEL_ACTIVITY");
}

void faults() {
    {
        Rig r; r.start(); r.advance(301, false);
        fault(r, "HEARTBEAT_TIMEOUT");
        assert(!r.send("RESET"));  // Still physically held.
        assert(r.s.duty(r.now) == 0);
    }
    {
        Rig r; r.start();
        r.now += 101; r.send("HB"); r.s.tick(r.now, r.sample, true);
        fault(r, "LOOP_OVERRUN");
    }
    {
        Rig r; r.start(); r.advance(2000);
        fault(r, "NO_ENCODER_PROGRESS");
    }
    {
        Rig r; r.start(); r.move(5); r.advance(1000);
        fault(r, "NO_ENCODER_PROGRESS");
    }
    {
        Rig r; r.start(); r.move(-1);
        fault(r, "REVERSED_ENCODER");
    }
    {
        Rig r; r.start(); r.sample.edges[0] += 2; r.advance(20);
        fault(r, "INCONSISTENT_ENCODER_DIRECTION");
    }
    {
        Rig r; r.start(); r.move(1000);
        fault(r, "EXCESSIVE_ENCODER_RATE");
    }
    {
        Rig r; r.start(); r.move(1, 1);
        fault(r, "OTHER_WHEEL_ACTIVITY");
    }
    {
        Rig r; r.start(); r.edge(0); r.advance(20); r.edge(1);
        fault(r, "IMPLAUSIBLE_INDEX_INTERVAL");
    }
    {
        Rig r; r.start(); r.edge(0); r.advance(260); r.edge(0);
        fault(r, "INDEX_WITHOUT_FORWARD_COUNTS");
    }
    {
        Rig r; r.start();
        for (unsigned i = 0; i < 750; ++i) r.move(1);
        fault(r, "INDEX_TIMEOUT");
    }
    {
        Rig r; r.request(); r.advance(15000);
        fault(r, "AUTHORIZATION_TIMEOUT");
    }
    {
        Rig r; r.start(); assert(!r.send("RUN FL 1 20 10"));
        fault(r, "NOT_READY");  // Commands cannot queue a second trial.
    }
    {
        Rig r; r.start(); assert(!r.send("RUN FL 1 26 10"));
        fault(r, "INVALID_COMMAND");
    }
    {
        Rig r; r.start(); r.s.tick(r.now, r.sample, true, true);
        fault(r, "STOP_BUTTON");
    }
    {
        Rig r; r.start(); assert(r.send("STOP"));
        fault(r, "HOST_STOP");
    }
    {
        Rig r; r.request(); r.move(1);
        fault(r, "MOTION_BEFORE_AUTHORIZATION");
    }
    {
        Rig r(false, false); assert(r.send("MANUAL FL 1"));
        r.move(1); assert(!r.send("END"));
        fault(r, "END_NOT_STATIONARY");
    }
    {
        Rig r; r.start(); r.send("STOP"); r.held = false; r.advance(1100);
        assert(r.send("RESET"));
        assert(r.s.state == State::Idle && !r.s.abortReady);
        r.start();
        assert(r.s.state == State::Running);
    }
    {
        Rig r(false, false); assert(r.send("MANUAL FL 1"));
        r.advance(600000);
        fault(r, "MANUAL_TIMEOUT");
    }
}

void timeoutAndWrap() {
    assert(verification::difference(2, UINT32_MAX - 2) == 5);
    assert(verification::difference(UINT32_MAX - 2, 2) == -5);
    assert(verification::magnitude(INT32_MIN) == 2147483648U);
    Rig wrap(true, true, UINT32_MAX - 1200);
    wrap.sample.counts[0] = UINT32_MAX - 100;
    wrap.advance(20);
    wrap.start("RUN FL 1 20 1");
    wrap.edge(wrap.sample.counts[0]);
    for (unsigned i = 0; i < 22; ++i) wrap.move(50);
    wrap.move(33);
    wrap.edge(wrap.sample.counts[0]);
    assert(wrap.s.state == State::Complete);
    assert(wrap.s.result.delta == 1133);
    Rig duration;
    duration.start("RUN FL 1 20 50");
    // Realistic but very slow index stream; encoder progress continues.
    for (unsigned step = 0; step < 4500 && duration.s.active(); ++step) {
        duration.move(1);
        if (step % 500 == 0) duration.edge(duration.sample.counts[0]);
    }
    fault(duration, "TRIAL_TIMEOUT");
    Rig mismatch;
    mismatch.start("RUN FL 1 20 1");
    mismatch.edge(0);
    for (unsigned i = 0; i < 20; ++i) mismatch.move(50);
    mismatch.edge(mismatch.sample.counts[0]);
    assert(mismatch.s.state == State::Complete);
    assert(std::string(mismatch.s.result.status) == "FAIL");
    Rig noise(false, false);
    noise.move(1);
    assert(!noise.send("MANUAL FL 1"));
    fault(noise, "NOT_READY");
}
}  // namespace

int main() {
    parser();
    optInsAndAuthorization();
    boundariesAndDirections();
    manualAndUnknown();
    faults();
    timeoutAndWrap();
    std::cout << "PASS: verification parser, interlocks, indexing, manual, faults, wrap (6 groups)\n";
}
