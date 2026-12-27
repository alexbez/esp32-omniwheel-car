#include "Oled.h"

#include <cassert>
#include <iostream>
#include <vector>

TwoWire Wire;

namespace {
void testFrame() {
    Wire = TwoWire{};
    Oled screen;
    assert(screen.beginDisplay());
    assert(Wire.sda == config::kOledSda && Wire.scl == config::kOledScl);
    assert(Wire.address == config::kOledAddress);
    assert(Wire.clock == 400000 && Wire.timeout == 3);
    Wire.packets.clear();
    screen.pump();  // Nothing queued yet.
    assert(Wire.packets.empty());
    assert(screen.startFrame());
    for (size_t n = 0; n < 1024; ++n)
        screen.getBuffer()[n] = static_cast<uint8_t>(n);
    screen.commit();
    assert(!screen.startFrame());  // Never clear an in-flight framebuffer.
    for (size_t n = 0; n < 65; ++n) {
        screen.pump();
        assert(Wire.packets.size() == n + 1);  // One transaction per loop.
        if (n != 64) {
            screen.commit();  // Must not restart a transfer already in flight.
            assert(!screen.startFrame());
        }
    }
    const std::vector<uint8_t> commands = {0x00, 0x21, 0, 127, 0x22, 0, 7};
    assert(Wire.packets[0] == commands);
    for (size_t n = 1; n <= 64; ++n) {
        const auto& packet = Wire.packets[n];
        assert(packet.size() == 17 && packet[0] == 0x40);
        for (size_t byte = 0; byte < 16; ++byte)
            assert(packet[byte + 1] == static_cast<uint8_t>((n - 1) * 16 + byte));
    }
    assert(screen.startFrame());
}

void testCompletion() {
    Wire = TwoWire{};
    Oled screen;
    assert(screen.beginDisplay());
    assert(screen.startFrame());
    screen.commit();
    for (unsigned n = 0; n < 65; ++n) screen.pump();
    const size_t packets = Wire.packets.size();
    screen.pump();
    assert(Wire.packets.size() == packets);
    assert(screen.startFrame());  // Ready for next telemetry snapshot.
    screen.commit();
    screen.pump();
    assert(Wire.packets.size() == packets + 1);
}

void testFailures() {
    for (unsigned failure = 0; failure < 3; ++failure) {
        Wire = TwoWire{};
        Oled screen;
        if (failure == 0) Wire.beginOk = false;
        if (failure == 1) Wire.error = 2;  // Missing device / NACK.
        if (failure == 2) screen.allocationOk = false;
        assert(!screen.beginDisplay());
        assert(!screen.startFrame());
        const size_t before = Wire.packets.size();
        screen.commit();
        screen.pump();
        assert(Wire.packets.size() == before);
    }
    // Both the addressing transaction and a mid-frame data error disable I2C.
    for (unsigned goodChunks : {0U, 5U}) {
        Wire = TwoWire{};
        Oled screen;
        assert(screen.beginDisplay() && screen.startFrame());
        screen.commit();
        for (unsigned n = 0; n < goodChunks; ++n) screen.pump();
        Wire.error = 5;  // Timeout / bus fault.
        screen.pump();
        assert(!screen.startFrame());
        const size_t before = Wire.packets.size();
        Wire.error = 0;
        screen.commit();
        for (unsigned n = 0; n < 100; ++n) screen.pump();
        assert(Wire.packets.size() == before);  // No repeated failing transfers.
    }
}
}  // namespace

int main() {
    testFrame();
    testCompletion();
    testFailures();
    std::cout << "PASS: OLED chunk bounds, framebuffer, completion, failure handling\n";
}
