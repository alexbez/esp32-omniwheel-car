#include "StatusLed.h"

#include <cassert>
#include <iostream>

namespace {
using status_led::Status;
using status_led::Color;

void expectColor(Status status, uint32_t elapsed, Color expected) {
    assert(status_led::color(status, elapsed, 24) == expected);
}

Color transmitted() {
    const auto* items = mock_rmt::pending;
    assert(items);
    uint8_t grb[3] = {};
    for (unsigned bit = 0; bit < 24; ++bit) {
        assert(items[bit].level0 == 1 && items[bit].level1 == 0);
        const bool one = items[bit].duration0 == 32;
        assert(items[bit].duration0 == (one ? 32U : 16U));
        assert(items[bit].duration1 == (one ? 18U : 34U));
        grb[bit / 8] |= (one ? 0x80U : 0U) >> (bit % 8);
    }
    assert(items[24].level0 == 0 && items[24].level1 == 0);
    assert(items[24].duration0 + items[24].duration1 > 12000);
    return {grb[1], grb[0], grb[2]};
}

void testPatterns() {
    using control::State;
    assert(status_led::driving(State::Fault, false) == Status::Fault);
    assert(status_led::driving(State::Locked, false) == Status::Locked);
    for (State state : {State::WaitNeutral, State::Ready, State::Driving})
        assert(status_led::driving(state, false) == Status::NoInput);
    assert(status_led::driving(State::WaitNeutral, true) == Status::WaitNeutral);
    assert(status_led::driving(State::Ready, true) == Status::Ready);
    assert(status_led::driving(State::Driving, true) == Status::Driving);
    expectColor(Status::Startup, 0, {24, 24, 24});
    expectColor(Status::Locked, 1000, {24, 8, 0});
    expectColor(Status::Ready, 1000, {0, 24, 0});
    expectColor(Status::Driving, 1000, {0, 24, 24});
    for (Status status : {Status::Fault, Status::NoInput, Status::WaitNeutral,
                         Status::BenchWait, Status::BenchManual, Status::BenchRunning}) {
        const unsigned halfPeriod = status == Status::NoInput || status == Status::BenchManual
            ? 500 : status == Status::WaitNeutral || status == Status::BenchWait ? 250 : 125;
        assert(!(status_led::color(status, 0, 24) == Color{0, 0, 0}));
        assert(status_led::color(status, halfPeriod - 1, 24) ==
               status_led::color(status, 0, 24));
        expectColor(status, halfPeriod, {0, 0, 0});
        assert(status_led::color(status, 2 * halfPeriod, 24) ==
               status_led::color(status, 0, 24));
    }
    for (unsigned n = 0; n <= static_cast<unsigned>(Status::BenchFail); ++n)
        assert((status_led::color(static_cast<Status>(n), 0, 0) == Color{0, 0, 0}));
    using Bench = verification::State;
    assert(status_led::bench(Bench::Idle, "") == Status::BenchIdle);
    assert(status_led::bench(Bench::Manual, "") == Status::BenchManual);
    assert(status_led::bench(Bench::WaitRelease, "") == Status::BenchWait);
    assert(status_led::bench(Bench::WaitPress, "") == Status::BenchWait);
    assert(status_led::bench(Bench::Running, "") == Status::BenchRunning);
    assert(status_led::bench(Bench::Complete, "PASS") == Status::BenchPass);
    for (const char* result : {"FAIL", "NOT_MEASURED", ""})
        assert(status_led::bench(Bench::Complete, result) == Status::BenchFail);
    assert(status_led::bench(Bench::Complete, nullptr) == Status::BenchFail);
    assert(status_led::bench(Bench::Fault, "PASS") == Status::Fault);
    expectColor(Status::BenchIdle, 0, {24, 0, 24});
    expectColor(Status::BenchPass, 0, {0, 24, 0});
    expectColor(Status::BenchFail, 0, {24, 0, 0});
    for (const auto& wheel : config::kWheels) {
        assert(!status_led::clearOfWheels(wheel.in1));
        assert(!status_led::clearOfWheels(wheel.in2));
        assert(!status_led::clearOfWheels(wheel.encoderA));
        assert(!status_led::clearOfWheels(wheel.encoderB));
    }
    for (uint8_t pin : {0, 1, 3, 6, 7, 8, 9, 10, 11, 16, 17, 34, 35, 36, 37, 38, 39})
        assert(!status_led::outputPin(pin));
}

void testTransport() {
    mock_rmt::reset();
    status_led::StatusLed led;
    assert(led.begin(100));
    assert(led.begin(101));  // No double installation.
    assert(mock_rmt::installs == 1 && mock_rmt::writes == 1);
    assert((transmitted() == Color{24, 24, 24}));
    mock_rmt::waitResult = ESP_ERR_TIMEOUT;
    led.update(Status::Fault, 110);
    assert(mock_rmt::writes == 1);
    assert((transmitted() == Color{24, 24, 24}));  // In-flight buffer unchanged.
    mock_rmt::waitResult = ESP_OK;
    led.update(Status::Fault, 111);
    assert((transmitted() == Color{24, 0, 0}));
    led.update(Status::Fault, 234);
    assert(mock_rmt::writes == 2);  // Unchanged colors aren't retransmitted.
    led.update(Status::Fault, 235);
    assert((transmitted() == Color{0, 0, 0}));
    led.update(Status::NoInput, UINT32_MAX - 99);
    assert((transmitted() == Color{0, 0, 24}));
    led.update(Status::NoInput, 399);  // 499 ms across millis() wrap.
    assert((transmitted() == Color{0, 0, 24}));
    led.update(Status::NoInput, 400);
    assert((transmitted() == Color{0, 0, 0}));
    led.update(Status::Ready, 401);  // A new state displays immediately.
    assert((transmitted() == Color{0, 24, 0}));
}

void testFailures() {
    for (unsigned failure = 0; failure < 4; ++failure) {
        mock_rmt::reset();
        status_led::StatusLed led;
        if (failure == 0) mock_rmt::configResult = ESP_FAIL;
        if (failure == 1) mock_rmt::installResult = ESP_FAIL;
        if (failure == 2) mock_rmt::writeResult = ESP_FAIL;
        if (failure < 3) assert(!led.begin(0));
        else {
            assert(led.begin(0));
            mock_rmt::waitResult = ESP_FAIL;
            led.update(Status::Fault, 1);
        }
        const unsigned before = mock_rmt::writes;
        for (unsigned n = 0; n < 100; ++n) led.update(Status::Fault, n * 100);
        assert(mock_rmt::writes == before);  // Errors disable retries.
        assert(!led.begin(10000));
        assert(mock_rmt::configurations == 1);
    }
}
}  // namespace

int main() {
    testPatterns();
    testTransport();
    testFailures();
    std::cout << "PASS: RGB status priorities, timing, rollover, GRB/RMT and failures\n";
}
