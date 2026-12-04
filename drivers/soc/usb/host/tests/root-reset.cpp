// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "XhciHost.h"
#include <cassert>
#include <vector>

using namespace pianousbhost;

struct Port {
    struct Change {
        unsigned at;
        uint32_t clear, set;
    };

    Xhci x{};
    uint32_t status = kPortPp | kPortCcs | kPortCsc;
    unsigned now = 0, resets = 0, resetAt = 0;
    unsigned clocksOffAt = ~0u;
    unsigned wakeDelay = 0;
    unsigned slowReadAt = ~0u, slowReturnAt = ~0u, slowClearAt = ~0u;
    bool finishReset = true;
    std::vector<Change> changes;

    Port() {
        x.maxPorts = x.protocolCount = 1;
        x.protocols[0].portOffset = x.protocols[0].portCount = 1;
        x.protocols[0].major = 2;
    }
    bool coreClocked() const { return now < clocksOffAt; }
    uint64_t uptimeMs() const { return now; }
    uint32_t rd(uint64_t reg) {
        assert(coreClocked() && reg == portscAt(x, 1));
        if (now == slowReadAt) sleepMs(30);
        const uint32_t sample = status;
        if (now == slowReturnAt) sleepMs(30);
        return sample;
    }
    void wr(uint64_t reg, uint32_t value) {
        assert(coreClocked() && reg == portscAt(x, 1) && !(value & kPortPed));
        assert(!(value & kPortPp) || (status & kPortPp));
        if ((value & kPortCsc) && now == slowClearAt) sleepMs(30);
        status &= ~(value & kPortChangeBits);
        if (value & kPortPr) {
            ++resets;
            resetAt = now;
            status |= kPortPr;
            if (finishReset)
                status = (status & ~kPortPr) | kPortPed | kPortPrc;
        }
    }
    void sleepMs(unsigned ms) {
        ms += wakeDelay;
        for (const auto &c : changes)
            if (c.at > now && c.at <= now + ms)
                status = (status & ~c.clear) | c.set;
        now += ms;
    }
    PortResetResult reset(unsigned timeout = 500, uint64_t deadline = 0) {
        return portReset(*this, x, 1, timeout, deadline);
    }
};

struct RoundedClock : Port {
    unsigned nowUs = 900, resetUs = 0;
    uint64_t uptimeMs() const { return nowUs / 1000; }
    void sleepMs(unsigned ms) {
        nowUs += ms * 1000 + 8100;
        now = nowUs / 1000;
    }
    void wr(uint64_t reg, uint32_t value) {
        Port::wr(reg, value);
        if (value & kPortPr) resetUs = nowUs;
    }
};

int main()
{
    Port stable;
    stable.status |= kPortPlc | kPortPrc;
    const auto done = stable.reset();
    assert(done.ok && stable.resets == 1 && stable.resetAt == 100);
    assert(stable.now - stable.resetAt >= 10 && done.waitedMs == stable.now);
    assert((stable.status & kPortChangeBits) == kPortPlc);

    Port bounce;
    bounce.changes = {{25, kPortCcs, kPortCsc}, {50, 0, kPortCcs | kPortCsc}};
    assert(bounce.reset().ok && bounce.resets == 1 && bounce.resetAt == 150);

    // A device can reconnect while the caller is waiting to read the port
    // or to clear a previous change. The new connection still needs 100 ms.
    Port slowRead;
    slowRead.slowReadAt = 25;
    slowRead.changes = {{45, kPortCcs, kPortCsc}, {54, 0, kPortCcs | kPortCsc}};
    assert(slowRead.reset().ok && slowRead.resetAt >= 54 + 100);

    Port slowClear;
    slowClear.slowClearAt = 0;
    slowClear.changes = {{20, kPortCcs, kPortCsc}, {29, 0, kPortCcs | kPortCsc}};
    assert(slowClear.reset().ok && slowClear.resetAt >= 29 + 100);

    // Time spent returning a saved sample says nothing about the port.
    Port stale;
    stale.slowReturnAt = 75;
    stale.changes = {{90, kPortCcs, kPortCsc}, {104, 0, kPortCcs | kPortCsc}};
    assert(stale.reset().ok && stale.resetAt >= 104 + 100);

    Port atReset;
    atReset.slowReturnAt = 100;
    atReset.changes = {{115, kPortCcs, kPortCsc}, {129, 0, kPortCcs | kPortCsc}};
    assert(atReset.reset().ok && atReset.resetAt >= 129 + 100);

    // Rounding two timestamps to milliseconds can turn 99.3 ms into 100.
    RoundedClock fractional;
    const unsigned attachedUs = fractional.nowUs;
    assert(portReset(fractional, fractional.x, 1).ok);
    assert(fractional.resetUs - attachedUs >= 100000);

    Port chatter;
    for (unsigned ms = 25; ms <= 2000; ms += 25)
        chatter.changes.push_back({ms, 0, kPortCsc});
    assert(!chatter.reset().ok && !chatter.resets && chatter.now == 2000);

    Port delayed;
    delayed.wakeDelay = 5;
    for (unsigned ms = 30; ms <= 2010; ms += 30)
        delayed.changes.push_back({ms, 0, kPortCsc});
    const auto timedOut = delayed.reset();
    assert(!timedOut.ok && !delayed.resets && timedOut.waitedMs == delayed.now);
    assert(delayed.now >= 2000 && delayed.now <= 2005);

    Port unplug;
    unplug.changes = {{25, kPortCcs, kPortCsc}};
    assert(!unplug.reset().ok && !unplug.resets && unplug.now == 125);

    Port late;
    late.changes = {{25, kPortCcs, kPortCsc}, {50, 0, kPortCcs}};
    assert(late.reset().ok && late.resetAt == 150);

    Port overload;
    overload.changes = {{100, 0, kPortOca | kPortOcc}};
    assert(!overload.reset().ok && !overload.resets && !usb2ResetRequested(overload.status, 0));
    overload.status &= ~kPortOca;
    assert(usb2ResetRequested(overload.status, 0));
    assert(overload.reset().ok && overload.resets == 1 && overload.resetAt == 200);
    assert(!(overload.status & kPortOcc));

    Port previousOverload;
    previousOverload.changes = {{100, 0, kPortOcc}};
    assert(previousOverload.reset().ok && previousOverload.resetAt == 200);

    Port noPower;
    noPower.changes = {{100, kPortPp, 0}};
    assert(!noPower.reset().ok && !noPower.resets);
    noPower.status |= kPortCsc;
    assert(!usb2ResetRequested(noPower.status, 0) && noPower.reset().before == noPower.status);

    // The controller cuts power after this change was sampled. Clearing
    // that change must preserve the port's new power setting.
    Port tripped;
    tripped.slowReturnAt = 25;
    tripped.changes = {{25, 0, kPortCsc}, {26, kPortPp | kPortCcs, kPortOca | kPortOcc},
                       {27, kPortOca, 0}};
    assert(!tripped.reset().ok && !tripped.resets && !(tripped.status & kPortPp));

    // A write clearing the old latch can race a reconnect or a cleared
    // overload. The changed port state is still visible at the next poll.
    const uint32_t connected = kPortPp | kPortCcs;
    assert(usb2ResetRequested(connected, kPortPp));
    assert(usb2ResetRequested(connected, connected | kPortOca));
    assert(usb2ResetRequested(connected, kPortCcs));
    assert(usb2ResetRequested(connected, connected | kPortPed));
    assert(!usb2ResetRequested(connected, connected));

    Port clocksOff;
    clocksOff.clocksOffAt = 50;
    assert(clocksOff.reset().clockLost && !clocksOff.resets);

    Port lease;
    lease.now = 950;
    assert(!lease.reset(500, 1000).ok && !lease.resets && lease.now == 1000);
    assert(lease.reset().ok && lease.resetAt == 1100);
    assert(hostWaitMs(1000, 1000, 150) == 850);
    assert(hostWaitMs(1000, 1000, 1000) == 0);
    assert(hostWaitMs(1000, 0, 1150) == 1000);

    // A root reset occupies the wire for at least 50 ms. The last sample
    // after the 50 ms recovery must still be inside the loan.
    for (unsigned deadline : {101u, 200u, 201u}) {
        Port bounded;
        bounded.finishReset = false;
        bounded.changes = {{150, kPortPr, kPortPed | kPortPrc}};
        const auto result = bounded.reset(500, deadline);
        if (deadline == 201) {
            assert(result.ok && bounded.resets == 1 && bounded.now == 200);
        } else {
            assert(!result.ok && !bounded.resets && bounded.now == 100);
        }
    }

    // A log about one port can run across the deadline before its change
    // is acknowledged or the next port is read.
    for (bool loseClock : {false, true}) {
        Port logging;
        logging.now = 999;
        if (loseClock) logging.clocksOffAt = 1000;
        bool lost = false;
        PortMonitor<Port> io{logging, logging.x, lost, loseClock ? 0u : 1000u};
        uint32_t sample;
        assert(io.read(1, sample));
        logging.sleepMs(2);
        io.ack(1, sample);
        assert(logging.status & kPortCsc);
        assert(!io.read(2, sample) && lost == loseClock);
    }

    Port timeout;
    timeout.status |= kPortPrc;
    timeout.finishReset = false;
    assert(!timeout.reset(17).ok && timeout.resets == 1 && timeout.now == 117);

    Port replaced;
    replaced.changes = {{101, 0, kPortCsc}};
    assert(!replaced.reset().ok && replaced.resets == 1 && (replaced.status & kPortCsc));
    assert(usb2ResetRequested(replaced.status, connected));
    assert(replaced.reset().ok && replaced.resets == 2 && replaced.resetAt >= 101 + 100);

    Port resetOverload;
    resetOverload.finishReset = false;
    resetOverload.changes = {{110, kPortPr, kPortPed | kPortPrc | kPortOcc}};
    assert(!resetOverload.reset().ok && (resetOverload.status & kPortOcc));

    Port usb3;
    usb3.x.protocols[0].major = 3;
    assert(!usb3.reset().ok && !usb3.resets && !usb3.now);
}
