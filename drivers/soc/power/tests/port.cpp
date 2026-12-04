// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "PowerInbox.h"
#include "UsbRoleObservation.h"
#include <cassert>

using namespace erhaipower;

static void fullInbox()
{
    PowerInbox inbox = {};
    uint8_t message[PBM_REQUEST_BYTES] = {};
    pbat_put32(message, PBM_OWNER);
    pbat_put32(message + 4, PBM_TYPE_REQUEST);
    pbat_put32(message + 8, PBM_OP_USB_GET);
    for (unsigned i = 0; i <= inbox.slots; ++i) {
        pbat_put32(message + 16, i);
        assert(inbox.receive(message, sizeof(message), 1, 2, true, true, i));
    }
    assert(inbox.dropped == 1 && !inbox.vbus.count);
    pbat_put32(message + 8, PBM_OP_USB_SET);
    pbat_put32(message + 12, PbmPropOplusOtgVbus);
    pbat_put32(message + 20, 1);
    assert(inbox.receive(message, sizeof(message), 1, 2, true, true, 0));
    pbat_put32(message + 20, 0);
    assert(inbox.receive(message, sizeof(message), 2, 3, false, false, 0));
    assert(inbox.vbus.count == 2 && inbox.vbus.successes == 1);
    assert(pbat_le32(inbox.vbus.first + 20) == 1 && inbox.dropped == 1);
    pbat_put32(message + 12, PbmPropOplusOtgCurrent);
    assert(!inbox.receive(message, sizeof(message), 2, 3, true, false, 0));
    assert(inbox.vbus.count == 2 && inbox.count == inbox.slots);
    PbmState battery;
    erhai_battery_init(&battery);
    UsbOtg otg;
    for (unsigned i = 0; i < 2; ++i) {
        const auto cmd = otg.next(false, false, true);
        assert(cmd == (i ? UsbOtg::Command::Detect : UsbOtg::Command::Arm));
        assert(otg.queue(battery, cmd, 900));
        assert(pagani_bm_next(&battery, message) == sizeof(message));
        inbox.expect(battery.flight, 1, 2);
        assert(otg.submitted(battery, true));
        pbat_put32(message + 12, pbat_le32(message + 16));
        pbat_put32(message + 20, 0);
        assert(inbox.receive(message, sizeof(message), 1, 2, true, true, 0));
        Frame f;
        inbox.pop(f);
        assert(inbox.count == inbox.slots && f.epoch == 1 && f.pd == 2);
        assert(erhai_battery_receive(&battery, f.bytes, f.size) == PbmSetDone);
        otg.complete(battery.last_set_result);
    }
    assert(otg.setup == UsbOtg::Setup::Ready && inbox.dropped == 1);
    for (unsigned i = 0; i < inbox.slots; ++i) {
        Frame f;
        inbox.pop(f);
        assert(f.epoch == 1 && f.pd == 2 && f.size == sizeof(message));
        assert(pbat_le32(f.bytes + 16) == i && f.otgChange == i);
    }
    assert(inbox.empty());
}

static void replacePoweredPartner()
{
    PbmState battery;
    erhai_battery_init(&battery);
    UsbInputSample input;
    UsbRoleObservation role;
    UsbOtg otg;
    OtgRequest request;
    PianoChargeContract c = {};
    piano_contract_link(&c, true);
    c.initialized = 1;
    c.version = 0x0120;
    constexpr uint32_t connected = 1u << 19, ufp = 2u << 29, connectChange = 1u << 14;
    c.stage_connected = c.stage_sink = 1;
    c.stage_flags = connected; // the wall charger
    c.stage_status_bytes = 9;
    piano_contract_put32(c.stage_status_raw, c.stage_flags);
    piano_contract_publish(&c, 1);
    constexpr uint32_t statusCci = (1u << 31) | (9u << 8);
    auto read = [&](uint32_t flags, uint32_t cci, uint64_t now, int error = 0) {
        const unsigned stage = c.stage;
        c.in_flight = PIANO_CONTRACT_READ;
        uint8_t msg[64] = {};
        piano_contract_put32(msg, PIANO_CONTRACT_OWNER);
        piano_contract_put32(msg + 4, 1);
        piano_contract_put32(msg + 8, PIANO_CONTRACT_READ);
        piano_contract_put32(msg + 12, c.version);
        piano_contract_put32(msg + 16, cci);
        piano_contract_put32(msg + 28, flags);
        const uint32_t unplugs = role.unplugs;
        const int result = piano_contract_receive(&c, now, msg, sizeof(msg));
        if (error) assert(result < 0 && c.last_error == error);
        else assert(result > 0);
        const bool changed = role.received(c, stage);
        if (role.unplugs != unplugs) otg.disconnected(request.change);
        if (changed) input.refresh(battery);
        return changed;
    };
    auto status = [&](uint32_t flags, bool connectorEvent, uint64_t now) {
        c.stage = PianoContractStatus;
        c.connector_event = 0;
        const bool changed = read(flags, statusCci | (connectorEvent ? 2u : 0u), now);
        piano_contract_publish(&c, now);
        input.connector(battery, true, c.sink && c.connected);
        return changed;
    };
    input.connector(battery, true, true);
    battery.valid |= pagani_bm_bit(PbmUsbOnline);
    battery.value[PbmUsbOnline] = 1;
    battery.cycles_done = input.after;
    auto ready = [&] { return otg.portReady(c.sink, input.online(battery, true), {}); };
    assert(ready());
    assert(status(connected | ufp, false, 2) && !ready()); // charger to powered dock, still a sink
    battery.cycles_done = input.after;
    assert(ready());
    assert(status(connected | ufp | connectChange, true, 3) && !ready()); // same kind of dock
    battery.cycles_done = input.after;
    assert(ready());
    assert(!status(connected | ufp | connectChange, false, 4) && ready()); // periodic read

    // A replacement with the same power contract can arrive during the
    // second status read. Its change bit is then in that reply alone.
    const uint32_t pdDock = connected | ufp | (3u << 16);
    piano_contract_allow_firmware_pdos(&c, 1);
    c.stage = PianoContractStatus;
    assert(!read(pdDock, statusCci, 5) && c.next_stage == PianoContractVerify);
    assert(!read(0, 1u << 29, 6) && c.stage == PianoContractVerify);
    assert(read(pdDock | connectChange, statusCci | 2u, 7) && c.next_stage == PianoContractCommit);
    assert(!(c.stage_change & connectChange) && !ready());
    assert(!read(0, 1u << 29, 8) && c.stage == PianoContractIdle && !c.connector_event);
    assert(!ready());
    battery.cycles_done = input.after;
    assert(ready());

    assert(status(0, false, 9)); // the dock was removed
    const uint32_t unplugs = role.unplugs;
    assert(!status(connectChange, false, 10) && role.unplugs == unplugs);
    // A cable came and went between the two reads of this empty port.
    assert(status(connectChange, true, 11) && role.unplugs == unplugs + 1);

    // The dock disappears while its power contract is being checked. The
    // second status no longer confirms that contract, but does confirm the unplug.
    c.stage = PianoContractStatus;
    assert(read(pdDock, statusCci, 12) && c.next_stage == PianoContractVerify);
    assert(!read(0, 1u << 29, 13) && c.stage == PianoContractVerify);
    request = {true, 1, 1};
    otg.observe(request);
    assert(otg.wantsPower());
    const auto verify = c;
    // A short reply and a power-contract change alone say nothing about unplugging.
    assert(!read(connectChange, (1u << 31) | (8u << 8) | 2u, 14, PIANO_CONTRACT_PAYLOAD));
    assert(role.unplugs == unplugs + 1 && otg.wantsPower());
    c = verify;
    c.stage_rdo = 1;
    assert(!read(pdDock, statusCci, 15, PIANO_CONTRACT_CHANGED));
    assert(role.unplugs == unplugs + 1 && otg.wantsPower());
    c = verify;
    assert(read(connectChange, statusCci | 2u, 16, PIANO_CONTRACT_CHANGED));
    assert(role.unplugs == unplugs + 2 && !otg.wantsPower());
}

// The dock starts supplying VBUS before its connector status is acknowledged.
static void dockTakesOverPower(bool alreadyOn, bool wasConnected)
{
    constexpr uint32_t connectedUfp = (1u << 19) | (2u << 29);
    PianoChargeContract c = {};
    piano_contract_link(&c, true);
    c.initialized = 1;
    c.version = 0x0120;
    c.stage_connected = wasConnected;
    c.stage_flags = wasConnected ? connectedUfp | (1u << 20) : 0;
    c.stage_status_bytes = 9;
    piano_contract_put32(c.stage_status_raw, c.stage_flags);
    piano_contract_publish(&c, 100);
    UsbRoleObservation role;
    UsbOtg otg;
    otg.setup = UsbOtg::Setup::Ready;
    otg.observe({true, 1, 1});
    otg.limitSent = true;
    otg.powered = alreadyOn;

    uint8_t msg[64] = {};
    piano_contract_put32(msg, PIANO_CONTRACT_OWNER);
    piano_contract_put32(msg + 4, 1);
    piano_contract_put32(msg + 8, PIANO_CONTRACT_READ);
    piano_contract_put32(msg + 12, c.version);
    piano_contract_put32(msg + 16, (1u << 31) | (9u << 8) | 2u);
    piano_contract_put32(msg + 28, connectedUfp);
    c.stage = PianoContractStatus;
    c.in_flight = PIANO_CONTRACT_READ;
    assert(piano_contract_receive(&c, 101, msg, sizeof(msg)) > 0);
    role.received(c, PianoContractStatus);
    assert(c.stage == PianoContractAck && role.blocksBoost(c));
    // The last battery reading still says the input was free. Even with
    // that reading and an enable request, the switch may only turn off.
    auto cmd = otg.next(false, role.blocksBoost(c), true);
    if (alreadyOn) {
        PbmState b;
        erhai_battery_init(&b);
        uint8_t write[PBM_REQUEST_BYTES];
        assert(cmd == UsbOtg::Command::Off && otg.queue(b, cmd, 900));
        assert(pagani_bm_next(&b, write) == sizeof(write));
        assert(pbat_le32(write + 8) == PBM_OP_USB_SET);
        assert(pbat_le32(write + 16) == PbmPropOplusOtgVbus && !pbat_le32(write + 20));
    } else {
        assert(cmd == UsbOtg::Command::None);
    }

    piano_contract_put32(msg + 16, 1u << 29);
    c.in_flight = PIANO_CONTRACT_READ;
    assert(piano_contract_receive(&c, 102, msg, sizeof(msg)) > 0);
    assert(c.sink && role.powerDirectionKnown(c) && role.blocksBoost(c));
}

int main()
{
    dockTakesOverPower(true, true);
    dockTakesOverPower(false, true);
    dockTakesOverPower(false, false);
    fullInbox();
    replacePoweredPartner();
}
