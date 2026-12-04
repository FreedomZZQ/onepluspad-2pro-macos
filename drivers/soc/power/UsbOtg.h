// SPDX-License-Identifier: BSD-2-Clause-Patent
// Erhai USB peripheral power. Hardware reference: drivers/power/supply/qcom_battmgr.c
// (qcom_battmgr_otg_init and qcom_battmgr_otg_worker), yzddmr6/linux-sm8750
// at 923afcd8b90b809a1a2925408b03434fe92df3ce.
#pragma once
#include "BatteryWire.h"
#include "ChargeSupply.h"

namespace erhaipower {

// The firmware asks for power when a peripheral is plugged in. Two edges
// can arrive before the worker runs, for example if one hub replaces another.
struct OtgRequest {
    bool on = false;
    uint32_t change = 0, notifications = 0;

    bool receive(const uint8_t *data, uint32_t size) {
        if (size != 16 || pbat_le32(data) != PBM_OWNER ||
            pbat_le32(data + 4) != PBM_TYPE_NOTIFY || pbat_le32(data + 8) != PBM_OP_NOTIFY)
            return false;
        const uint32_t event = pbat_le32(data + 12);
        if (event != PBM_NOTIFY_OTG_ENABLE && event != PBM_NOTIFY_OTG_DISABLE) return false;
        ++notifications;
        const bool enable = event == PBM_NOTIFY_OTG_ENABLE;
        if (on == enable) return false;
        on = enable;
        ++change;
        return true;
    }
};

// A gauge reply from the previous cable cannot tell who supplies the new one.
struct UsbInputSample {
    // Replies carry a property number but no request ID. If two reads are
    // outstanding, either reply could describe the previous cable. With N
    // older requests left, N + 1 agreeing answers prove that at least one
    // came from this cable, even if some older answers were lost for good.
    struct Reading {
        uint32_t pending = 0, more = 0;
        int previous = -1;
        bool eligible = false, ambiguous = false;

        void restart() { previous = -1; eligible = false; }
        void sent() {
            eligible = true;
            if (pending != UINT32_MAX) ++pending;
        }
        void received(bool current, int state) {
            if (current) {
                if (!eligible || state < 0 || !pending || pending == UINT32_MAX) {
                    previous = -1;
                    ambiguous = true;
                } else if (pending == 1) {
                    previous = -1;
                    ambiguous = false;
                } else {
                    if (state != previous) more = pending - 1;
                    else if (more) --more;
                    previous = state;
                    ambiguous = more != 0;
                }
                eligible = false;
            }
            if (pending && pending != UINT32_MAX) --pending;
        }
    };
    struct { Reading online, voltage; } replies;
    uint32_t after = 0;
    bool sink = false;

    void submitted(const PbmState &b) {
        if (!b.in_flight) return;
        if (b.cursor == PbmUsbOnline) replies.online.sent();
        if (b.cursor == PbmUsbVoltage) replies.voltage.sent();
    }

    int receive(PbmState &b, const uint8_t *data, uint32_t size) {
        const unsigned asked = b.in_flight ? b.cursor : unsigned(PbmFields);
        const int result = erhai_battery_receive(&b, data, size);
        if (data && size == PBM_REQUEST_BYTES && pbat_le32(data) == PBM_OWNER &&
            pbat_le32(data + 4) == PBM_TYPE_REQUEST && pbat_le32(data + 8) == PBM_OP_USB_GET) {
            const uint32_t property = pbat_le32(data + 12);
            const int32_t value = int32_t(pbat_le32(data + 16));
            const bool valid = !pbat_le32(data + 20) && value >= 0;
            if (property == pagani_bm_property(&b, PbmUsbOnline))
                replies.online.received(asked == PbmUsbOnline, valid ? int(value > 0) : -1);
            else if (property == pagani_bm_property(&b, PbmUsbVoltage))
                replies.voltage.received(asked == PbmUsbVoltage, valid ? int(PumpRoute::safeToSource(value)) : -1);
        }
        return result;
    }

    void refresh(PbmState &b) {
        replies.online.restart();
        replies.voltage.restart();
        pagani_bm_refresh(&b, 0);
        // A running cycle must finish before the requested one can start.
        after = b.cycles_done + (b.refresh_wanted ? 2 : 1);
    }

    void connector(PbmState &b, bool known, bool receiving) {
        if (!known || sink == receiving) return;
        sink = receiving;
        // A gauge reading from the previous direction cannot confirm the new supply.
        refresh(b);
    }

    bool online(const PbmState &b, bool wantOnline) const {
        if (replies.online.ambiguous || b.cycles_done < after || !pagani_bm_has(&b, PbmUsbOnline)) return false;
        return wantOnline ? b.value[PbmUsbOnline] > 0 : b.value[PbmUsbOnline] == 0;
    }

    bool voltage(const PbmState &b) const {
        return !replies.voltage.ambiguous && b.cycles_done >= after && pagani_bm_has(&b, PbmUsbVoltage);
    }
};

// Keep switch replies outside the telemetry queue. The battery codec needs
// the first reply for its one pending write. The switch needs every result.
struct VbusAcks {
    unsigned count = 0, successes = 0;
    uint8_t first[PBM_REQUEST_BYTES] = {};

    bool receive(const uint8_t *data, uint32_t size) {
        if (size != sizeof(first) || pbat_le32(data) != PBM_OWNER ||
            pbat_le32(data + 4) != PBM_TYPE_REQUEST || pbat_le32(data + 8) != PBM_OP_USB_SET ||
            pbat_le32(data + 12) != PbmPropOplusOtgVbus) return false;
        if (!count) pbat_copy(first, data, sizeof(first));
        ++count;
        if (!pbat_le32(data + 20)) ++successes;
        return true;
    }
};

struct UsbOtg {
    enum class Setup { Arm, Detect, Ready, Failed } setup = Setup::Arm;
    enum class Command { None, Arm, Detect, Limit, On, Off } pending = Command::None;
    OtgRequest request;
    OtgRequest issued;
    bool powered = false, needOff = false, limitSent = false;
    bool onFailed = false, offAttempted = false;
    uint32_t requestAtUnplug = 0;
    // ON and OFF replies name the same property. Count the replies still
    // owed so a late ON reply cannot stand in for confirmation of OFF.
    unsigned vbusReplies = 0, offConfirmations = 0;
    bool recovering = false;

    bool observe(OtgRequest latest) {
        if (latest.notifications == request.notifications && latest.change == request.change &&
            latest.on == request.on) return false;
        const bool changed = latest.change != request.change || latest.on != request.on;
        if (changed) {
            if (powered || pending == Command::On) needOff = true;
            limitSent = false;
        }
        // The firmware may repeat its request after a refusal. An already
        // applied level needs no write.
        onFailed = offAttempted = false;
        request = latest;
        return changed;
    }

    void recover() {
        if (recovering) return;
        // At most one unanswered write can be ON. Every subsequent write is
        // OFF, in the same transmit queue. Two successes therefore prove OFF
        // even if that ON reply never turns up. With only OFF outstanding,
        // one success suffices.
        offConfirmations = pending == Command::On ? 2 : 1;
        recovering = needOff = true;
        offAttempted = false;
    }

    void reset() {
        // The ADSP keeps queued writes when its channel closes. An ON can
        // still reach the charger after either service has come back.
        if (vbusReplies) recover();
        if (powered || pending == Command::On) needOff = true;
        pending = Command::None;
        request = {};
        setup = Setup::Arm;
        powered = limitSent = onFailed = offAttempted = false;
        requestAtUnplug = 0;
    }

    void disconnected(uint32_t changeAtReceipt) {
        // An enable can be waiting in the worker when the dock is unplugged.
        // Only an enable that arrived after the unplug belongs to the next dock.
        requestAtUnplug = changeAtReceipt;
        limitSent = offAttempted = false;
        if (powered || pending == Command::On) needOff = true;
    }

    bool wantsPower() const { return request.on && request.change != requestAtUnplug; }
    bool inhibitsCharge() const { return wantsPower() || powered || needOff || pending == Command::On; }
    bool portReady(bool sink, bool inputOnline, const OtgRequest &latest) const {
        if (latest.change != request.change || latest.on != request.on) return false;
        if (sink) return inputOnline && !inhibitsCharge();
        return powered && !needOff && wantsPower();
    }

    Command next(bool stopping, bool blockSource, bool inputReleased) {
        if ((stopping || blockSource) && (powered || pending == Command::On)) needOff = true;
        if (pending != Command::None) return Command::None;
        if (recovering && !vbusReplies) {
            // All earlier replies arrived. A new write has an unambiguous result.
            recovering = offAttempted = false;
            offConfirmations = 0;
        }
        if (needOff) return offAttempted ? Command::None : Command::Off;
        if (stopping) return Command::None;
        if (setup == Setup::Arm) return Command::Arm;
        if (setup == Setup::Detect) return Command::Detect;
        if (setup != Setup::Ready || !wantsPower() || powered || recovering || onFailed || blockSource || !inputReleased)
            return Command::None;
        return limitSent ? Command::On : Command::Limit;
    }

    bool queue(PbmState &b, Command cmd, uint32_t limitMa) {
        if (cmd == Command::None || pending != Command::None ||
            b.layout != PbmLayoutOplus || b.layout_assumed || b.queued || pagani_bm_busy(&b)) return false;
        uint32_t property, value = 1;
        switch (cmd) {
        case Command::Arm:    property = PbmPropOplusOtgApEnable; break;
        case Command::Detect: property = PbmPropOplusOtgSwitch; break;
        case Command::Limit:  property = PbmPropOplusOtgCurrent; value = limitMa; break;
        case Command::On:     property = PbmPropOplusOtgVbus; break;
        case Command::Off:    property = PbmPropOplusOtgVbus; value = 0; break;
        default: return false;
        }
        // Charge writes have a nonzero tag. There is only one write in flight.
        if (pagani_bm_set(&b, PBM_OP_USB_SET, property, value, 0)) return false;
        pending = cmd;
        issued = request;
        return true;
    }

    // Called immediately after the transport accepts or refuses this write.
    // A full local queue cannot produce a firmware reply. Recompute the
    // request on the next worker pass in case the cable changed meanwhile.
    bool submitted(PbmState &b, bool accepted) {
        if (pending == Command::None || !b.set_in_flight || b.flight.tag != 0) return false;
        if (!accepted) {
            b.set_in_flight = 0;
            --b.sets_sent;
            pending = Command::None;
        } else if (pending == Command::On || pending == Command::Off) {
            ++vbusReplies;
            // Allow one OFF per request or confirmed unplug. An unplug can
            // arrive before a refusal, so record the attempt when we send it.
            if (pending == Command::Off) offAttempted = true;
        }
        return true;
    }

    bool acknowledge(PbmState &b, const VbusAcks &acks) {
        if (!acks.count || !vbusReplies) return false;
        erhai_battery_receive(&b, acks.first, sizeof(acks.first));
        const unsigned extra = acks.count > vbusReplies ? acks.count - vbusReplies : 0;
        vbusReplies -= acks.count - extra;
        if (!offConfirmations || acks.successes <= extra) return false;
        const unsigned ok = acks.successes - extra;
        offConfirmations = ok < offConfirmations ? offConfirmations - ok : 0;
        offAttempted = false;
        if (offConfirmations) return false;
        powered = needOff = false;
        return true;
    }

    void complete(int result) {
        // A reply describes the physical switch, even if the hub was replaced
        // while we waited. Only the same attachment can use its current limit.
        const bool same = issued.notifications == request.notifications;
        if (pending == Command::On || pending == Command::Off) {
            if (result == -60) recover();
            if (recovering) {
                // acknowledge() accounts for the switch. The battery codec
                // alone cannot tell an old ON reply from the current OFF.
                if (pending == Command::On && same) onFailed = true;
                pending = Command::None;
                return;
            }
        }
        switch (pending) {
        case Command::Arm:    setup = result ? Setup::Failed : Setup::Detect; break;
        case Command::Detect: setup = result ? Setup::Failed : Setup::Ready; break;
        // Linux still enables boost if the firmware declines the current limit.
        case Command::Limit:  limitSent = issued.change == request.change; break;
        case Command::On:
            powered = !result;
            // A definite refusal leaves the switch off, even if the cable
            // was unplugged before the answer reached us.
            if (result) needOff = false;
            onFailed = same && result != 0;
            break;
        case Command::Off:
            if (!result) powered = needOff = offAttempted = false;
            break;
        case Command::None: break;
        }
        pending = Command::None;
    }
};
}
