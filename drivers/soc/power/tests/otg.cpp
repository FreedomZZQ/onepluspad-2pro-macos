// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <cassert>
#include <initializer_list>
#include "ChargeModel.h"
#include "UsbOtg.h"

using namespace erhaipower;
using Command = UsbOtg::Command;

struct Port {
    PbmState battery;
    UsbOtg otg;
    OtgRequest request;
    bool sink = false, released = true, stopping = false;
    uint8_t wire[PBM_REQUEST_BYTES] = {};
    static constexpr unsigned limit = 900;  // passed in by the caller

    Port() {
        erhai_battery_init(&battery);
        uint8_t ack[12] = {};
        pbat_put32(ack, PBM_OWNER);
        pbat_put32(ack + 4, PBM_TYPE_NOTIFY);
        pbat_put32(ack + 8, PBM_OP_SET_NOTIFY);
        assert(erhai_battery_receive(&battery, ack, sizeof(ack)) == PbmEnabled);
    }

    bool notify(unsigned event) {
        uint8_t data[16];
        pbat_put32(data, PBM_OWNER);
        pbat_put32(data + 4, PBM_TYPE_NOTIFY);
        pbat_put32(data + 8, PBM_OP_NOTIFY);
        pbat_put32(data + 12, event);
        return request.receive(data, sizeof(data));
    }

    Command next() { return otg.next(stopping, sink, released); }

    void send(Command cmd, uint32_t property, uint32_t value) {
        assert(next() == cmd && otg.queue(battery, cmd, limit));
        assert(pagani_bm_next(&battery, wire) == PBM_REQUEST_BYTES);
        assert(pbat_le32(wire) == PBM_OWNER && pbat_le32(wire + 4) == PBM_TYPE_REQUEST);
        assert(pbat_le32(wire + 8) == PBM_OP_USB_SET && pbat_le32(wire + 12) == 0);
        assert(pbat_le32(wire + 16) == property && pbat_le32(wire + 20) == value);
        assert(otg.submitted(battery, true));
        assert(next() == Command::None);
    }

    void reply(int result = 0) {
        pbat_put32(wire + 12, pbat_le32(wire + 16));
        pbat_put32(wire + 20, uint32_t(result));
        VbusAcks acks;
        if (acks.receive(wire, sizeof(wire))) {
            const unsigned before = battery.last_set_done;
            otg.acknowledge(battery, acks);
            assert(battery.last_set_done == before + 1);
        } else {
            assert(erhai_battery_receive(&battery, wire, sizeof(wire)) == PbmSetDone);
        }
        otg.complete(battery.last_set_result);
    }

    void resetLink() {
        otg.reset();
        erhai_battery_init(&battery);
        request = {};
    }

    void start() {
        send(Command::Arm, PbmPropOplusOtgApEnable, 1);
        reply();
        send(Command::Detect, PbmPropOplusOtgSwitch, 1);
        reply();
    }

    void attach() {
        assert(notify(PBM_NOTIFY_OTG_ENABLE));
        assert(otg.observe(request));
    }

    void replace() {
        assert(notify(PBM_NOTIFY_OTG_DISABLE) && notify(PBM_NOTIFY_OTG_ENABLE));
        assert(otg.observe(request));
    }

    void limitCurrent() {
        send(Command::Limit, PbmPropOplusOtgCurrent, limit);
        reply();
    }

    bool ready() const { return otg.portReady(sink, true, request); }
};

static void attachment()
{
    Port p;
    p.attach();  // the hub was already plugged in at boot
    p.start();
    p.released = false;
    assert(p.next() == Command::None && p.otg.inhibitsCharge() && !p.ready());
    p.released = true;
    p.limitCurrent();
    p.send(Command::On, PbmPropOplusOtgVbus, 1);
    assert(!p.ready());
    p.reply();
    assert(p.ready() && !p.notify(PBM_NOTIFY_OTG_ENABLE));
    assert(!p.otg.observe(p.request) && p.next() == Command::None);
    assert(p.notify(PBM_NOTIFY_OTG_DISABLE) && !p.ready());
    p.otg.observe(p.request);
    assert(p.otg.inhibitsCharge());
    p.send(Command::Off, PbmPropOplusOtgVbus, 0);
    p.reply();
    assert(!p.otg.inhibitsCharge() && !p.ready());

    // The dock powers the tablet. USB data can run with the boost off.
    p.sink = true;
    assert(p.ready() && !p.otg.portReady(true, false, p.request));
    assert(p.next() == Command::None);
    p.attach();
    assert(!p.ready() && p.next() == Command::None);
}

static void changedWhileWaiting()
{
    Port p;
    p.start();
    p.attach();
    p.send(Command::Limit, PbmPropOplusOtgCurrent, Port::limit);
    p.replace();
    p.reply();  // the first hub's limit
    p.limitCurrent();
    p.send(Command::On, PbmPropOplusOtgVbus, 1);
    p.replace();
    p.reply();
    assert(!p.ready());
    p.send(Command::Off, PbmPropOplusOtgVbus, 0);
    p.replace();
    p.reply(1);  // the new request still needs a confirmed off
    p.send(Command::Off, PbmPropOplusOtgVbus, 0);
    p.reply();
    p.send(Command::Limit, PbmPropOplusOtgCurrent, Port::limit);
    p.reply(1);  // the vendor driver still asks the charger to enable VBUS
    p.send(Command::On, PbmPropOplusOtgVbus, 1);
    p.reply(1);
    assert(!p.ready() && p.next() == Command::None);
}

static void interrupted()
{
    Port p;
    p.start();
    p.attach();
    p.limitCurrent();
    p.send(Command::On, PbmPropOplusOtgVbus, 1);
    pagani_bm_timeout(&p.battery);
    p.otg.complete(p.battery.last_set_result);
    assert(!p.ready());
    p.send(Command::Off, PbmPropOplusOtgVbus, 0);
    p.reply();  // may be the late ON reply
    assert(p.notify(PBM_NOTIFY_OTG_DISABLE));
    p.otg.observe(p.request);
    p.sink = true;
    assert(!p.ready() && p.otg.inhibitsCharge() && p.next() == Command::Off);

    // The real OFF reply arrives after the codec has finished the write.
    pbat_put32(p.wire + 20, 1);
    VbusAcks late;
    assert(late.receive(p.wire, sizeof(p.wire)));
    assert(!p.otg.acknowledge(p.battery, late));
    p.send(Command::Off, PbmPropOplusOtgVbus, 0);
    p.reply();
    assert(p.ready() && !p.otg.inhibitsCharge());

    p.sink = false;
    p.attach();
    p.limitCurrent();
    p.send(Command::On, PbmPropOplusOtgVbus, 1);
    p.reply();
    p.resetLink();   // the notifier was rediscovered on the same PMIC channel
    p.stopping = true;
    assert(p.otg.inhibitsCharge());
    p.send(Command::Off, PbmPropOplusOtgVbus, 0);
    p.reply(1);
    assert(p.otg.inhibitsCharge() && p.next() == Command::None);
    p.resetLink();
    assert(p.otg.inhibitsCharge());
    p.send(Command::Off, PbmPropOplusOtgVbus, 0);
    p.reply();
    assert(!p.otg.inhibitsCharge() && p.next() == Command::None);
}

static void refusedAfterUnplug()
{
    for (bool unplugFirst : {false, true}) {
        Port p;
        p.start();
        p.attach();
        p.limitCurrent();
        p.send(Command::On, PbmPropOplusOtgVbus, 1);
        if (!unplugFirst) p.reply(1);
        assert(p.notify(PBM_NOTIFY_OTG_DISABLE));
        p.otg.observe(p.request);
        p.sink = true;
        if (unplugFirst) p.reply(1);
        assert(!p.otg.inhibitsCharge() && p.next() == Command::None && p.ready());
    }
}

static void unplugBeforeFirmwareNotice()
{
    for (bool pending : {false, true}) {
        Port p;
        p.start();
        p.attach();
        p.limitCurrent();
        p.send(Command::On, PbmPropOplusOtgVbus, 1);
        if (!pending) p.reply();
        p.otg.disconnected(p.request.change);
        if (pending) p.reply();
        assert(!p.ready() && p.otg.inhibitsCharge());
        p.send(Command::Off, PbmPropOplusOtgVbus, 0);
        p.reply();
        assert(!p.otg.inhibitsCharge() && p.next() == Command::None);
        p.notify(PBM_NOTIFY_OTG_ENABLE);
        p.otg.observe(p.request);
        assert(p.next() == Command::None);
        p.replace();
        assert(p.next() == Command::Limit);
    }
}

static void queuedEnableAtDetach()
{
    for (bool enableFirst : {false, true}) {
        Port p;
        p.start();
        if (enableFirst) p.notify(PBM_NOTIFY_OTG_ENABLE);
        // The connector reply arrives here. The worker may read both
        // notifications together after the cable has already changed.
        const uint32_t changeAtReceipt = p.request.change;
        if (!enableFirst) p.notify(PBM_NOTIFY_OTG_ENABLE);
        p.otg.disconnected(changeAtReceipt);
        p.otg.observe(p.request);
        assert(p.next() == (enableFirst ? Command::None : Command::Limit));
    }
}

static void refusedOffAtDetach()
{
    for (bool unplugFirst : {false, true}) {
        Port p;
        p.start();
        p.attach();
        p.limitCurrent();
        p.send(Command::On, PbmPropOplusOtgVbus, 1);
        p.reply();
        assert(p.notify(PBM_NOTIFY_OTG_DISABLE));
        p.otg.observe(p.request);
        p.send(Command::Off, PbmPropOplusOtgVbus, 0);
        if (unplugFirst) p.otg.disconnected(p.request.change);
        p.reply(1);
        if (!unplugFirst) {
            assert(p.next() == Command::None);
            p.otg.disconnected(p.request.change);
        }
        assert(p.otg.inhibitsCharge() && !p.ready());
        p.send(Command::Off, PbmPropOplusOtgVbus, 0);
        p.reply();
        assert(!p.otg.inhibitsCharge() && p.next() == Command::None);
    }
}

static void rediscoveredWithReplyOutstanding()
{
    Port p;
    p.start();
    p.attach();
    p.limitCurrent();
    p.send(Command::On, PbmPropOplusOtgVbus, 1);
    p.resetLink();  // an accepted ON is still in the ADSP transmit queue
    p.sink = true;
    assert(p.otg.vbusReplies == 1 && !p.ready());
    p.send(Command::Off, PbmPropOplusOtgVbus, 0);
    p.reply();  // the reopened channel delivered the old ON
    p.resetLink();
    assert(p.otg.vbusReplies == 1 && p.otg.inhibitsCharge() && !p.ready());
    p.send(Command::Off, PbmPropOplusOtgVbus, 0);
    p.reply();
    assert(p.ready() && !p.otg.inhibitsCharge());
    assert(p.otg.vbusReplies == 1);  // a lost reply cannot strand charging
    p.resetLink();
    assert(!p.otg.inhibitsCharge());
    p.sink = false;
    p.attach();
    p.start();
    assert(p.next() == Command::None);  // an old OFF cannot confirm a new ON
    uint8_t ack[PBM_REQUEST_BYTES] = {};
    pbat_put32(ack, PBM_OWNER);
    pbat_put32(ack + 4, PBM_TYPE_REQUEST);
    pbat_put32(ack + 8, PBM_OP_USB_SET);
    pbat_put32(ack + 12, PbmPropOplusOtgVbus);
    VbusAcks last;
    assert(last.receive(ack, sizeof(ack)));
    assert(!p.otg.acknowledge(p.battery, last) && !p.otg.vbusReplies);
    p.limitCurrent();
    p.send(Command::On, PbmPropOplusOtgVbus, 1);
    p.reply();
    assert(p.ready());
}

static void lostOffReply()
{
    Port p;
    p.start();
    p.attach();
    p.limitCurrent();
    p.send(Command::On, PbmPropOplusOtgVbus, 1);
    p.reply();
    p.notify(PBM_NOTIFY_OTG_DISABLE);
    p.otg.observe(p.request);
    p.sink = true;
    p.send(Command::Off, PbmPropOplusOtgVbus, 0);
    pagani_bm_timeout(&p.battery);
    p.otg.complete(p.battery.last_set_result);
    assert(p.otg.inhibitsCharge() && !p.ready());
    p.send(Command::Off, PbmPropOplusOtgVbus, 0);
    p.reply();  // either reply confirms that the switch is off
    assert(p.ready() && !p.otg.inhibitsCharge() && p.otg.vbusReplies == 1);
}

static void busyTransport()
{
    Port p;
    p.start();
    p.attach();
    p.limitCurrent();
    p.send(Command::On, PbmPropOplusOtgVbus, 1);
    p.reply(1);
    assert(p.next() == Command::None);
    p.notify(PBM_NOTIFY_OTG_ENABLE);
    p.otg.observe(p.request);
    p.send(Command::On, PbmPropOplusOtgVbus, 1);
    p.reply();
    p.notify(PBM_NOTIFY_OTG_DISABLE);
    p.otg.observe(p.request);
    assert(p.otg.queue(p.battery, p.next(), Port::limit));
    assert(pagani_bm_next(&p.battery, p.wire) == PBM_REQUEST_BYTES);
    assert(p.otg.submitted(p.battery, false));
    assert(!p.otg.vbusReplies && p.otg.inhibitsCharge());
    p.send(Command::Off, PbmPropOplusOtgVbus, 0);
    p.reply(1);
    assert(p.next() == Command::None);
    p.notify(PBM_NOTIFY_OTG_DISABLE);
    p.otg.observe(p.request);
    p.send(Command::Off, PbmPropOplusOtgVbus, 0);
    p.reply();
    assert(!p.otg.inhibitsCharge() && p.next() == Command::None);
}

static void protocol()
{
    Port p;
    uint8_t data[16] = {};
    pbat_put32(data, PBM_OWNER);
    pbat_put32(data + 4, PBM_TYPE_REQUEST);
    pbat_put32(data + 8, PBM_OP_NOTIFY);
    pbat_put32(data + 12, PBM_NOTIFY_OTG_ENABLE);
    assert(!p.request.receive(data, sizeof(data)));
    pbat_put32(data + 4, PBM_TYPE_NOTIFY);
    assert(!p.request.receive(data, 12) && !p.notify(0) && !p.request.change);
    for (unsigned prop : {PbmPropOplusOtgApEnable, PbmPropOplusOtgSwitch,
                          PbmPropOplusOtgCurrent, PbmPropOplusOtgVbus}) {
        for (unsigned layout : {PbmLayoutUnknown, PbmLayoutQti, PbmLayoutOplus}) {
            p.battery.layout = layout;
            p.battery.layout_assumed = layout == PbmLayoutOplus;
            assert(pagani_bm_set(&p.battery, PBM_OP_USB_SET, prop, 1, 0) == -2);
            assert(!p.otg.queue(p.battery, Command::Arm, Port::limit));
        }
    }
    p.battery.layout_assumed = false;
    p.battery.enabled = false;
    // Linux arms peripheral detection even if the subscription ACK was lost.
    p.send(Command::Arm, PbmPropOplusOtgApEnable, 1);
    p.reply(1);
    assert(p.next() == Command::None);
}

static void freshPowerDirection()
{
    Port p;
    UsbInputSample sample;
    auto &b = p.battery;
    b.valid |= pagani_bm_bit(PbmUsbOnline);
    b.value[PbmUsbOnline] = 1;   // the previous dock powered the tablet
    sample.connector(b, true, true);
    assert(!sample.online(b, true));
    b.cycles_done = sample.after;
    assert(sample.online(b, true));
    sample.refresh(b);
    assert(!sample.online(b, true) && !sample.online(b, false));
    b.cycles_done = sample.after;
    assert(!sample.online(b, false));  // stale UCSI provider + incoming 5 V
    b.value[PbmUsbOnline] = 0;
    sample.connector(b, true, false);
    assert(!sample.online(b, false)); // the offline reading came from the old power direction
    b.cycles_done = sample.after;
    assert(sample.online(b, false) && !sample.online(b, true));
    b.valid &= ~pagani_bm_bit(PbmUsbOnline);
    assert(!sample.online(b, false));
}

static void releaseChargeInput()
{
    ChargeModel m;
    PumpStatus pump;
    auto released = [&] { return m.usbInputReleased(pump, true, 5000000); };
    assert(released() && !m.usbInputReleased(pump, false, 0));
    assert(!m.usbInputReleased(pump, true, -1) && !m.usbInputReleased(pump, true, 9000000));
    for (auto flag : {&m.supply.pdoTouched, &m.supply.qcTouched, &m.supply.ppsDirty,
                      &m.supply.pump.open, &m.supply.pump.closing, &m.levers.inFlight}) {
        *flag = true;
        assert(!released());
        *flag = false;
    }
    pump.end = PumpStatus::Running;
    assert(!released());
    pump.end = PumpStatus::Idle;
    m.supply.path = Supply::Fixed9;
    assert(!released());
    m.supply.path = Supply::Base;
    assert(released());
}

static void delayedInputRead(unsigned field, int previous, int current, bool reset)
{
    PbmState b;
    erhai_battery_init(&b);
    UsbInputSample sample;
    uint8_t frame[PBM_REQUEST_BYTES];
    auto answer = [&](unsigned which, int value) {
        pbat_put32(frame, PBM_OWNER);
        pbat_put32(frame + 4, PBM_TYPE_REQUEST);
        pbat_put32(frame + 8, PBM_OP_USB_GET);
        pbat_put32(frame + 12, pagani_bm_property(&b, which));
        pbat_put32(frame + 16, uint32_t(value));
        pbat_put32(frame + 20, 0);
        return sample.receive(b, frame, sizeof(frame));
    };
    auto ask = [&](bool send) {
        for (;;) {
            if (!pagani_bm_next(&b, frame)) {
                pagani_bm_refresh(&b, 0);
                continue;
            }
            if (send || b.cursor != field) sample.submitted(b);
            if (b.cursor == field) return;
            pbat_put32(frame + 12, pbat_le32(frame + 16));
            pbat_put32(frame + 16, 0);
            assert(sample.receive(b, frame, sizeof(frame)) != PbmIgnored);
        }
    };
    auto usable = [&](int value) {
        return field == PbmUsbOnline ? sample.online(b, value != 0) : sample.voltage(b);
    };
    ask(false);
    pagani_bm_send_failed(&b, -1);  // no reply will arrive for this one
    ask(true);
    assert(answer(field, current) != PbmIgnored && usable(current));
    ask(true);
    if (reset) erhai_battery_init(&b);
    else pagani_bm_timeout(&b);
    ask(true);
    assert(answer(field, previous) != PbmIgnored && b.value[field] == previous);
    assert(!usable(previous));
    assert(answer(field, current) == PbmIgnored && !usable(previous));
    ask(true);  // both old replies have now arrived
    assert(answer(field, current) != PbmIgnored && usable(current));
    ask(true);
    pagani_bm_timeout(&b);  // this reply never arrives
    ask(true);
    assert(answer(field, previous) != PbmIgnored && !usable(previous));
    ask(true);
    assert(answer(field, current) != PbmIgnored && !usable(current));
    ask(true);
    assert(answer(field, current) != PbmIgnored && usable(current));
}

int main()
{
    attachment();
    changedWhileWaiting();
    interrupted();
    refusedAfterUnplug();
    unplugBeforeFirmwareNotice();
    queuedEnableAtDetach();
    refusedOffAtDetach();
    rediscoveredWithReplyOutstanding();
    lostOffReply();
    busyTransport();
    protocol();
    freshPowerDirection();
    for (bool reset : {false, true}) {
        delayedInputRead(PbmUsbOnline, 1, 0, reset);
        delayedInputRead(PbmUsbOnline, 0, 1, reset);
        delayedInputRead(PbmUsbVoltage, 5000000, 9000000, reset);
    }
    releaseChargeInput();
}
