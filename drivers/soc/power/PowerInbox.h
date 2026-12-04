// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "ChargeContract.h"
#include "UsbOtg.h"

namespace erhaipower {
struct Frame {
    uint32_t epoch, pd, size, otgChange;
    uint8_t bytes[PIANO_CONTRACT_REQUEST_MAX];
};

struct PowerInbox {
    static constexpr unsigned slots = 32;
    Frame frames[slots];
    unsigned head = 0, count = 0, dropped = 0;
    VbusAcks vbus;
    PbmSet expected = {};
    Frame setReply = {};

    void expect(const PbmSet &write, uint32_t epoch, uint32_t pd) {
        expected = write;
        setReply.epoch = epoch;
        setReply.pd = pd;
        setReply.size = 0;
    }

    bool empty() const { return !count && !setReply.size; }

    bool receive(const uint8_t *bytes, uint32_t size, uint32_t epoch, uint32_t pd, bool up, bool ready,
                 uint32_t otgChange) {
        if (size > sizeof(Frame::bytes)) return false;
        // The PMIC channel can deliver an old switch reply even while the
        // charger notifier is down or the telemetry queue is full.
        if (vbus.receive(bytes, size)) return true;
        if (!ready) return false;
        // Only one scalar write is in flight. Reserve its reply so a busy
        // gauge or charger notification cannot make an accepted write time out.
        if (up && expected.opcode && epoch == setReply.epoch && pd == setReply.pd &&
            size == PBM_REQUEST_BYTES && pbat_le32(bytes) == PBM_OWNER &&
            pbat_le32(bytes + 4) == PBM_TYPE_REQUEST && pbat_le32(bytes + 8) == expected.opcode &&
            pbat_le32(bytes + 12) == expected.property) {
            if (!setReply.size) {
                pbat_copy(setReply.bytes, bytes, size);
                setReply.size = size;
            }
            return true;
        }
        if (!up || count == slots) {
            ++dropped;
            return true;
        }
        Frame &f = frames[(head + count++) % slots];
        f.epoch = epoch;
        f.pd = pd;
        f.size = size;
        f.otgChange = otgChange;
        pbat_copy(f.bytes, bytes, size);
        return true;
    }

    void pop(Frame &out) {
        if (setReply.size) {
            out = setReply;
            setReply.size = 0;
            expected = {};
            return;
        }
        out = frames[head];
        head = (head + 1) % slots;
        --count;
    }
};
}
