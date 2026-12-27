#include "Protocol.h"
#include "RemoteControl.h"

#include <cassert>
#include <cstring>
#include <iostream>
#include <limits>

int main() {
    static_assert(wire::kMaxSize < 250, "ESP-NOW v1 packet size limit");
    wire::Telemetry source, decoded;
    source.carSession = 1;
    source.counts[0] = INT32_MIN;
    source.counts[1] = -11330;
    source.counts[2] = 11330;
    source.counts[3] = INT32_MAX;
    source.uptimeMs = UINT32_MAX;
    uint8_t bytes[wire::kMaxSize];
    wire::encode(source, bytes);
    assert(wire::decode(bytes, wire::kTelemetrySize, decoded));
    for (unsigned i = 0; i < 4; ++i) assert(decoded.counts[i] == source.counts[i]);
    assert(decoded.uptimeMs == UINT32_MAX);
    assert(!wire::decode(bytes, 56, decoded));  // Old packet cannot be mistaken for v2.
    bytes[4] = 1;
    assert(!wire::decode(bytes, wire::kTelemetrySize, decoded));

    wire::BenchTelemetry bench, result;
    bench.session = 5;
    bench.sequence = UINT32_MAX;
    bench.uptimeMs = 1234;
    bench.state = 5; bench.wheel = 2; bench.flags = 15; bench.resultStatus = 1;
    bench.counts[0] = INT32_MIN; bench.counts[3] = INT32_MAX;
    bench.edges[2] = UINT32_MAX;
    bench.duty = -250; bench.indexEdges = 51;
    std::strcpy(bench.fault, "INCONSISTENT_ENCODER_DIRECTION");
    bench.delta = -11330; bench.turns = 10; bench.direction = -1; bench.resultWheel = 3;
    bench.cprMilli = 1133000; bench.errorMilli = -123; bench.ratioMilli = 103000;
    bench.durationMs = 10000; bench.referenceRpmMilli = 60000;
    bench.expectedCprMilli = 1133000; bench.encoderPulsesMilli = 11000;
    wire::encode(bench, bytes);
    assert(wire::decode(bytes, wire::kBenchTelemetrySize, result));
    assert(result.session == 5 && result.sequence == UINT32_MAX && result.uptimeMs == 1234);
    assert(result.state == 5 && result.wheel == 2 && result.flags == 15 && result.resultStatus == 1);
    assert(result.counts[0] == INT32_MIN && result.counts[3] == INT32_MAX);
    assert(result.edges[2] == UINT32_MAX && result.duty == -250 && result.indexEdges == 51);
    assert(!std::strcmp(result.fault, bench.fault));
    assert(result.delta == -11330 && result.turns == 10 && result.direction == -1);
    assert(result.cprMilli == 1133000 && result.errorMilli == -123 && result.ratioMilli == 103000);
    assert(result.resultWheel == 3 && result.durationMs == 10000 && result.referenceRpmMilli == 60000);
    assert(result.expectedCprMilli == 1133000 && result.encoderPulsesMilli == 11000);
    assert(!wire::decode(bytes, wire::kBenchTelemetrySize, decoded));  // Not a driving frame.
    wire::Command command;
    assert(!wire::decode(bytes, wire::kBenchTelemetrySize, command));
    for (size_t length = 0; length < wire::kBenchTelemetrySize; ++length)
        assert(!wire::decode(bytes, length, result));
    assert(!wire::decode(nullptr, wire::kBenchTelemetrySize, result));
    for (unsigned offset : {4U, 20U, 21U, 22U, 23U, 106U, 107U}) {
        const uint8_t previous = bytes[offset];
        bytes[offset] = 128;
        assert(!wire::decode(bytes, wire::kBenchTelemetrySize, result));
        bytes[offset] = previous;
    }
    std::memset(bytes + 60, 'A', 40);
    assert(!wire::decode(bytes, wire::kBenchTelemetrySize, result));  // Unterminated fault.
    wire::encode(bench, bytes);
    bytes[60] = '\n';
    assert(!wire::decode(bytes, wire::kBenchTelemetrySize, result));

    remote::BenchFeedback feedback;
    assert(feedback.accept(bench, UINT32_MAX - 20, UINT32_MAX - 20));
    assert(feedback.fresh(20));  // Clock rollover.
    assert(!feedback.accept(bench, 400, 400));  // Duplicate cannot extend freshness.
    assert(!feedback.fresh(500));
    bench.sequence = 0;
    assert(feedback.accept(bench, 501, 501));  // Sequence rollover.
    assert(!feedback.accept(bench, 0, 501));  // Delayed callback.
    feedback.invalidate();
    assert(!feedback.fresh(501));
    assert(wire::scaled32(1133) == 1133000);
    assert(wire::scaled32(-1.25f) == -1250);
    assert(wire::scaled32(std::numeric_limits<float>::infinity()) == 0);
    assert(wire::scaled32(std::numeric_limits<float>::max()) == INT32_MAX);
    assert(wire::scaled32(-std::numeric_limits<float>::max()) == INT32_MIN);
    assert(!std::strcmp(wire::benchStateName(6), "fault"));
    std::cout << "PASS: remote counts, bench status/results, packet validation, telemetry freshness\n";
}
