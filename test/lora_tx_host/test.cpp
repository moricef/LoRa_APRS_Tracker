#include "lora_tx_queue.h"
#include <cassert>
#include <cstdio>

using namespace LoRaTx;

static unsigned callbacks;

struct Radio {
    uint32_t clock = 0, pre = 0, post = 0;
    bool busy = false, irq = false, failStart = false, failFinish = false;
    bool keyed = false, air = false;
    unsigned beeps = 0, stats = 0, capabilities = 0, errors = 0, restores = 0;
    std::vector<Frame> frames;

    uint32_t now() const { return clock; }
    bool prepare(uint32_t& delay) {
        assert(!keyed && !air);
        if (busy) return false;
        keyed = true;
        delay = pre;
        return true;
    }
    void indicate() { assert(keyed); ++beeps; }
    Result start(const Frame& data, uint32_t& timeout) {
        assert(!air && keyed);
        if (busy) return Result::Busy;
        if (failStart) return Result::Failed;
        air = true;
        frames.push_back(data);
        timeout = 4000;
        return Result::Ok;
    }
    Result finish(bool expired) {
        assert(air && keyed);
        if (busy || (!irq && !expired)) return Result::Busy;
        air = false;
        const bool ok = irq && !failFinish;
        irq = false;
        return ok ? Result::Ok : Result::Failed;
    }
    uint32_t end(Result result, bool capability) {
        assert(!air && keyed);
        if (result == Result::Ok) {
            ++stats;
            if (capability) ++capabilities;
        } else ++errors;
        return post;
    }
    void release() { assert(keyed && !air); keyed = false; }
    bool restore() {
        assert(!keyed && !air);
        if (busy) return false;
        ++restores;
        return true;
    }
};

static Packet packet(uint8_t n) {
    Packet p;
    p.first = {n};
    return p;
}

static void dualFormat() {
    Queue q;
    Radio r;
    r.pre = 40;
    r.post = 60;
    auto p = packet(1);
    p.readyAt = 500;
    p.second = {2, 0, 3};
    p.onFinished = [] { ++callbacks; };
    assert(q.push(std::move(p)));
    r.clock = 499;
    q.service(r);
    assert(!q.ownsRadio() && !r.keyed);
    r.clock = 500;
    q.service(r);
    assert(r.keyed && q.ownsRadio() && !r.air);
    r.clock = 539;
    q.service(r);
    assert(!r.air);
    r.clock = 540;
    r.busy = true;
    q.service(r);
    q.service(r);
    assert(r.beeps == 1 && !r.air);
    r.busy = false;
    q.service(r);
    assert(r.air && r.frames.size() == 1);
    assert(q.push(packet(3)));
    r.clock += 3500;
    r.irq = r.busy = true;
    q.service(r);
    assert(r.frames.size() == 1);
    r.busy = false;
    q.service(r);
    assert(r.air && r.frames.at(1) == Frame({2, 0, 3}));
    assert(r.stats == 0 && !callbacks && r.beeps == 1);
    r.clock += 3000;
    q.service(r);  // The second frame has its own guard.
    assert(r.air && !r.errors);
    r.irq = true;
    q.service(r);
    assert(r.stats == 1 && !r.air && r.keyed);
    r.clock += 59;
    q.service(r);
    assert(r.keyed && !callbacks);
    r.busy = true;
    ++r.clock;
    q.service(r);
    assert(!r.keyed && q.ownsRadio() && !callbacks);
    r.busy = false;
    q.service(r);
    assert(!q.ownsRadio() && callbacks == 1 && r.restores == 1);
    r.pre = 0;
    q.service(r);
    assert(r.frames.at(2) == Frame{3} && r.beeps == 2);
}

static void telemetry() {
    Queue q;
    Radio r;
    for (int i = 0; i < 4; ++i) {
        auto p = packet(i);
        if (i != 3) p.gapMs = 3000;
        assert(q.push(std::move(p)));
    }
    for (int i = 0; i < 4; ++i) {
        q.service(r);
        assert(r.air && r.frames.at(i).front() == i);
        r.clock += 3100;
        r.irq = true;
        q.service(r);
        assert(!q.ownsRadio());  // RX is active during the gap.
        if (i != 3) {
            r.clock += 2999;
            q.service(r);
            assert(!r.keyed && !r.air && q.pending());
            ++r.clock;
            q.service(r);
        }
    }
    assert(!q.pending() && r.stats == 4);
}

static void recovery() {
    for (int fault = 0; fault < 3; ++fault) {
        Queue q;
        Radio r;
        r.clock = UINT32_MAX - 100;
        auto p = packet(1);
        p.readyAt = r.clock + 500;
        p.second = {2};
        p.capability = true;
        assert(q.push(std::move(p)));
        q.service(r);
        assert(!r.keyed);
        r.clock += 500;
        r.failStart = fault == 0;
        q.service(r);
        if (!r.failStart) {
            assert(r.air);
            if (fault == 1) r.failFinish = r.irq = true;
            else r.clock += 4000;
            q.service(r);
        }
        assert(!r.air && !r.keyed && !q.pending() && r.restores == 1);
        assert(r.errors == 1 && !r.stats && !r.capabilities && r.frames.size() <= 1);
        r.failStart = r.failFinish = false;
        p = packet(3);
        p.capability = true;
        assert(q.push(std::move(p)));
        q.service(r);
        r.irq = true;
        q.service(r);
        assert(r.stats == 1 && r.capabilities == 1 && !q.pending());
    }
}

static void capacity() {
    Queue q;
    Radio r;
    const auto size = q.available();
    assert(size == 8 && !q.push(Packet{}));
    for (size_t i = 0; i < size; ++i) assert(q.push(packet(i)));
    assert(!q.push(packet(99)));
    for (size_t i = 0; i < size * 2; ++i) {
        q.service(r);
        assert(r.frames.at(i).front() == i);
        r.irq = true;
        q.service(r);
        if (i < size) assert(q.push(packet(i + size)));
    }
    assert(!q.pending() && q.available() == size);
}

int main() {
    dualFormat();
    telemetry();
    recovery();
    capacity();
    std::puts("LoRa TX queue tests passed");
}
