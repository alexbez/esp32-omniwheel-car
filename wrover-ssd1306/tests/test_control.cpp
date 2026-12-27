#include "Control.h"
#include "Config.h"
#include "VerificationConfig.h"

#include <cassert>
#include <iostream>
#include <limits>
#include <set>

namespace {
void near(float actual, float expected) {
    assert(std::fabs(actual - expected) < 0.0001f);
}

void testMixing() {
    for (float v : control::mix(1, 0, 0, 40)) near(v, 40);
    auto w = control::mix(0, 1, 0, 40);
    near(w[0], 40); near(w[1], -40); near(w[2], -40); near(w[3], 40);
    w = control::mix(0, 0, 1, 40);
    near(w[0], 40); near(w[1], -40); near(w[2], 40); near(w[3], -40);
    w = control::mix(1, 1, 1, 40);
    near(w[0], 40); near(w[1], -40.0f / 3);
    for (int x = -10; x <= 10; ++x)
        for (int y = -10; y <= 10; ++y)
            for (int z = -10; z <= 10; ++z)
                for (float v : control::mix(x / 10.0f, y / 10.0f, z / 10.0f, 40))
                    assert(std::fabs(v) <= 40.00001f);
}

void testStickAndSlew() {
    auto s = control::deadzone(0.08f, 0.08f, 0.12f);
    near(s.x, 0); near(s.y, 0);
    s = control::deadzone(1, 0, 0.12f);
    near(s.x, 1); near(s.y, 0);
    s = control::deadzone(1, 1, 0.12f);
    near(std::sqrt(s.x * s.x + s.y * s.y), 1);
    near(control::slew(0, 40, 0.9f), 0.9f);
    near(control::slew(1, -40, 0.9f), 0.1f);
    near(control::slew(0, 0.1f, 0.9f), 0.1f);
}

void testPid() {
    control::Pid pid(0.01f, 0.02f, 0.001f, 1.0f / 60, 0.65f);
    assert(pid.update(20, 0, 0.02f) > 0);
    for (int n = 0; n < 10000; ++n)
        assert(std::fabs(pid.update(60, 0, 0.02f)) <= 0.65f);
    // Saturation must not wind up the integrator.
    assert(pid.update(-10, 0, 0.02f) < 0);
    pid.reset();
    near(pid.update(0, 0, 0.02f), 0);
    near(pid.update(40, 0, 0), 0);
    near(pid.update(std::numeric_limits<float>::quiet_NaN(), 0, 0.02f), 0);
    near(pid.update(0, std::numeric_limits<float>::infinity(), 0.02f), 0);
    // Derivative-on-measurement must not kick on setpoint changes.
    control::Pid derivative(0, 0, 1, 0, 1);
    near(derivative.update(0, 0, 0.02f), 0);
    near(derivative.update(100, 0, 0.02f), 0);
}

void testSafety() {
    control::Safety s;
    assert(!s.update(false, true, true, true, false, false));
    assert(s.state == control::State::Locked);
    assert(!s.update(true, true, false, true, false, false));
    assert(!s.update(true, true, true, true, false, false));
    assert(!s.update(true, true, true, false, false, false));
    assert(s.state == control::State::Ready);
    assert(!s.update(true, true, false, true, false, false));
    assert(s.state == control::State::WaitNeutral);
    assert(!s.update(true, true, true, false, false, false));
    assert(s.update(true, true, true, true, false, false));
    assert(s.update(true, true, false, true, false, false));
    assert(!s.update(true, false, false, true, false, false));
    assert(s.state == control::State::Fault);
    assert(!s.update(true, true, true, true, false, true));
    assert(s.state == control::State::Fault);
    assert(!s.update(true, true, false, false, false, true));
    assert(s.state == control::State::Fault);
    assert(!s.update(true, true, true, false, false, true));
    assert(s.state == control::State::WaitNeutral);
    assert(!s.update(true, true, true, false, false, false));
    assert(s.update(true, true, true, true, false, false));
    assert(!s.update(true, true, false, false, false, false));
    assert(s.state == control::State::WaitNeutral);
    s.trip("ENCODER");
    assert(!s.update(true, true, true, false, true, true));
    assert(s.state == control::State::Fault);
}

void testReversal() {
    control::ReversalGuard guard(100);
    near(guard.apply(0.5f, 10), 0.5f);
    near(guard.apply(-0.5f, 20), 0);
    near(guard.apply(-0.5f, 119), 0);
    near(guard.apply(-0.5f, 120), -0.5f);
    near(guard.apply(0, 130), 0);
    near(guard.apply(0, 200), 0);
    near(guard.apply(0.5f, 229), 0);
    near(guard.apply(0.5f, 230), 0.5f);
    // Millis rollover must not defeat the coast interval.
    control::ReversalGuard wrap(100);
    near(wrap.apply(1, UINT32_MAX - 50), 1);
    near(wrap.apply(-1, UINT32_MAX - 40), 0);
    near(wrap.apply(-1, 40), 0);
    near(wrap.apply(-1, 60), -1);
}

void testPinMap() {
    const std::set<unsigned> available = {
        0, 4, 5, 13, 14, 15, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33, 34, 35, 36, 39};
    std::set<unsigned> assigned;
    for (const auto& w : config::kWheels) {
        assert(w.in1 < 34 && w.in2 < 34);
        assert(w.motorSign == 1 || w.motorSign == -1);
        assert(w.encoderSign == 1 || w.encoderSign == -1);
        for (unsigned p : {w.in1, w.in2, w.encoderA, w.encoderB}) {
            assert(available.count(p));
            assert(assigned.insert(p).second);
        }
    }
    assert(assigned.size() == 16);
    for (unsigned p : {config::kOledSda, config::kOledScl,
                       verification_config::kDeadmanPin,
                       verification_config::kIndexOrStopPin}) {
        assert(p < 34);
        assert(available.count(p));
        assert(assigned.insert(p).second);
    }
    assert(assigned.size() == 20);
    assert(config::kOledAddress == 0x3C || config::kOledAddress == 0x3D);
    assert(config::kOledClockHz <= 400000);
    assert(config::kOledTimeoutMs > 0 && config::kOledTimeoutMs <= 3);
}
}  // namespace

int main() {
    testMixing();
    testStickAndSlew();
    testPid();
    testSafety();
    testReversal();
    testPinMap();
    std::cout << "PASS: mixing, stick/slew, PID, safety, reversal, pin map (6 groups)\n";
}
