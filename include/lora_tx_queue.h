#pragma once

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

// Single owner: Arduino loop(). Only the radio interrupt runs outside the loop.
namespace LoRaTx {
using Frame = std::vector<uint8_t>;
struct Packet {
    Frame first, second;
    uint32_t readyAt = 0;
    uint32_t gapMs = 0;  // Silence after this packet, measured from PTT release.
    bool capability = false;
    void (*onFinished)() = nullptr;
};

enum class Result { Busy, Ok, Failed };

class Queue {
    static constexpr size_t capacity = 8;
    Packet slots[capacity];
    size_t head = 0, count = 0;
    enum class Phase { Idle, Pre, Start, Air, Post, Restore, Gap };
    Phase phase = Phase::Idle;
    uint32_t deadline = 0;

    static bool due(uint32_t now, uint32_t at) {
        return static_cast<int32_t>(now - at) >= 0;
    }

public:
    bool pending() const { return count != 0; }
    bool ownsRadio() const { return phase != Phase::Idle && phase != Phase::Gap; }
    size_t available() const { return capacity - count; }

    bool push(Packet&& packet) {
        if (!available() || packet.first.empty()) return false;
        slots[(head + count) % capacity] = std::move(packet);
        ++count;
        return true;
    }

    // Only advance through immediately ready phases. Never spin on a deadline,
    // a busy SPI bus or an IRQ. Keep both formats under a single PTT cycle.
    template<class Driver>
    void service(Driver& io) {
        if (!count) return;
        Packet& packet = slots[head];
        if (phase == Phase::Idle) {
            if (!due(io.now(), packet.readyAt)) return;
            uint32_t pre = 0;
            if (!io.prepare(pre)) return;
            deadline = io.now() + pre;
            phase = Phase::Pre;
        }
        if (phase == Phase::Pre) {
            if (!due(io.now(), deadline)) return;
            io.indicate();
            phase = Phase::Start;
        }
        if (phase == Phase::Air) {
            const Result result = io.finish(due(io.now(), deadline));
            if (result == Result::Busy) return;
            if (result == Result::Ok && !packet.second.empty()) {
                packet.first = std::move(packet.second);
                packet.second.clear();
                phase = Phase::Start;
            } else {
                const uint32_t post = io.end(result, packet.capability);
                deadline = io.now() + post;
                phase = Phase::Post;
            }
        }
        if (phase == Phase::Start) {
            uint32_t timeout = 0;
            const Result result = io.start(packet.first, timeout);
            if (result == Result::Busy) return;
            if (result == Result::Ok) {
                deadline = io.now() + timeout;
                phase = Phase::Air;
                return;
            }
            const uint32_t post = io.end(result, packet.capability);
            deadline = io.now() + post;
            phase = Phase::Post;
        }
        if (phase == Phase::Post) {
            if (!due(io.now(), deadline)) return;
            io.release();
            deadline = io.now() + packet.gapMs;
            phase = Phase::Restore;
        }
        if (phase == Phase::Restore) {
            if (!io.restore()) return;
            phase = Phase::Gap;
            if (packet.onFinished) packet.onFinished();
        }
        if (phase == Phase::Gap && due(io.now(), deadline)) {
            packet = Packet{};
            head = (head + 1) % capacity;
            --count;
            phase = Phase::Idle;
        }
    }
};
}
