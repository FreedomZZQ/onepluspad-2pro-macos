// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "BatteryWire.h"
#include "OtgPower.h"
#include <cassert>
#include <cstdio>

using erhaipower::OtgAction;
using erhaipower::OtgPower;

struct Port {
    PbmState battery{};
    OtgPower power{};
    bool sink = false;
    bool stopping = false;

    Port()
    {
        erhai_battery_init(&battery);
        power.boostMa = 1250;
    }

    void subscribe()
    {
        uint8_t reply[12] = {};
        pbat_put32(reply, PBM_OWNER);
        pbat_put32(reply + 4, PBM_TYPE_REQUEST);
        pbat_put32(reply + 8, PBM_OP_SET_NOTIFY);
        assert(erhai_battery_receive(&battery, reply, sizeof(reply)) == PbmEnabled);
    }

    void notify(uint32_t id)
    {
        uint8_t message[16] = {};
        pbat_put32(message, PBM_OWNER);
        pbat_put32(message + 4, PBM_TYPE_NOTIFY);
        pbat_put32(message + 8, PBM_OP_NOTIFY);
        pbat_put32(message + 12, id);
        assert(erhai_battery_receive(&battery, message, sizeof(message)) == PbmNotified);
        assert(power.notify(battery.last_notification) ==
               (id == PBM_NOTIF_OPLUS_OTG_ENABLE || id == PBM_NOTIF_OPLUS_OTG_DISABLE));
    }

    void idle()
    {
        assert(!power.next(battery, sink, stopping));
        assert(!battery.queued);
    }

    void send(OtgAction action, uint32_t expectProp, uint32_t expectVal)
    {
        assert(power.next(battery, sink, stopping) && power.pending == action);
        uint8_t wire[PBM_REQUEST_BYTES];
        assert(pagani_bm_next(&battery, wire) == sizeof(wire));
        assert(pbat_le32(wire) == PBM_OWNER && pbat_le32(wire + 4) == PBM_TYPE_REQUEST);
        assert(pbat_le32(wire + 8) == PBM_OP_USB_SET && pbat_le32(wire + 12) == 0);
        assert(pbat_le32(wire + 16) == expectProp && pbat_le32(wire + 20) == expectVal);
    }

    void reply(int status = 0)
    {
        uint8_t wire[PBM_REQUEST_BYTES] = {};
        pbat_put32(wire, PBM_OWNER);
        pbat_put32(wire + 4, PBM_TYPE_REQUEST);
        pbat_put32(wire + 8, PBM_OP_USB_SET);
        pbat_put32(wire + 12, 0xffffffffu);
        assert(erhai_battery_receive(&battery, wire, sizeof(wire)) == PbmIgnored);
        assert(!power.complete(battery));
        pbat_put32(wire + 12, battery.flight.property);
        pbat_put32(wire + 20, uint32_t(status));
        assert(erhai_battery_receive(&battery, wire, sizeof(wire)) == PbmSetDone);
        assert(power.complete(battery) && !power.complete(battery));
    }

    void step(OtgAction action, uint32_t prop, uint32_t val, int status = 0)
    {
        send(action, prop, val);
        reply(status);
    }

    void arm()
    {
        idle();
        subscribe();
        step(erhaipower::OtgApEnable, PbmPropOplusOtgApEnable, 1);
        step(erhaipower::OtgSwitchEnable, PbmPropOplusOtgSwitch, 1);
        assert(power.switchEnabled && !power.vbusOn);
    }
};

int main()
{
    // Normal attach, token generation change across sessions, and clean detach.
    Port normal;
    normal.arm();
    normal.notify(1234);
    normal.idle();
    normal.notify(PBM_NOTIF_OPLUS_OTG_ENABLE);
    normal.step(erhaipower::OtgBoostLimit, PbmPropOplusOtgBoostCurrent, 1250);
    normal.step(erhaipower::OtgVbusOn, PbmPropOplusOtgVbusEnable, 1);
    assert(normal.power.vbusOn && normal.power.pauseCharging());
    const uint64_t token1 = normal.power.sourceToken(1);
    assert(token1 && normal.power.sourceToken(2) != token1);
    normal.notify(PBM_NOTIF_OPLUS_OTG_ENABLE);
    assert(normal.power.sourceToken(1) == token1);
    normal.idle();
    normal.notify(PBM_NOTIF_OPLUS_OTG_DISABLE);
    assert(!normal.power.sourceToken(1));
    normal.step(erhaipower::OtgVbusOff, PbmPropOplusOtgVbusEnable, 0);
    assert(!normal.power.vbusOn && !normal.power.pauseCharging());
    normal.idle();

    // Boost current limit error is non-fatal (matches qcom_battmgr_otg_worker).
    Port limitWarn;
    limitWarn.arm();
    limitWarn.notify(PBM_NOTIF_OPLUS_OTG_ENABLE);
    limitWarn.step(erhaipower::OtgBoostLimit, PbmPropOplusOtgBoostCurrent, 1250, 7);
    assert(limitWarn.power.lastResult == 7);
    limitWarn.step(erhaipower::OtgVbusOn, PbmPropOplusOtgVbusEnable, 1);
    assert(limitWarn.power.sourceToken(1) != 0);

    // Transient VBUS enable error does not spin and recovers on the next attach.
    Port transient;
    transient.arm();
    transient.notify(PBM_NOTIF_OPLUS_OTG_ENABLE);
    transient.step(erhaipower::OtgBoostLimit, PbmPropOplusOtgBoostCurrent, 1250);
    transient.step(erhaipower::OtgVbusOn, PbmPropOplusOtgVbusEnable, 1, 5);
    assert(!transient.power.sourceToken(1));
    transient.idle();
    transient.notify(PBM_NOTIF_OPLUS_OTG_DISABLE);
    transient.idle();
    transient.notify(PBM_NOTIF_OPLUS_OTG_ENABLE);
    transient.step(erhaipower::OtgBoostLimit, PbmPropOplusOtgBoostCurrent, 1250);
    transient.step(erhaipower::OtgVbusOn, PbmPropOplusOtgVbusEnable, 1);
    assert(transient.power.sourceToken(1) != 0);

    // Timed-out VBUS enable triggers an explicit OFF to leave boost disabled.
    Port timedOut;
    timedOut.arm();
    timedOut.notify(PBM_NOTIF_OPLUS_OTG_ENABLE);
    timedOut.step(erhaipower::OtgBoostLimit, PbmPropOplusOtgBoostCurrent, 1250);
    timedOut.send(erhaipower::OtgVbusOn, PbmPropOplusOtgVbusEnable, 1);
    pagani_bm_timeout(&timedOut.battery);
    assert(timedOut.power.complete(timedOut.battery) && timedOut.power.mustTurnOff);
    timedOut.step(erhaipower::OtgVbusOff, PbmPropOplusOtgVbusEnable, 0);
    assert(!timedOut.power.vbusOn && !timedOut.power.mustTurnOff);

    // Detach arriving while VBUS enable is in flight must turn boost back off.
    Port race;
    race.arm();
    race.notify(PBM_NOTIF_OPLUS_OTG_ENABLE);
    race.step(erhaipower::OtgBoostLimit, PbmPropOplusOtgBoostCurrent, 1250);
    race.send(erhaipower::OtgVbusOn, PbmPropOplusOtgVbusEnable, 1);
    race.notify(PBM_NOTIF_OPLUS_OTG_DISABLE);
    race.notify(PBM_NOTIF_OPLUS_OTG_ENABLE);
    race.reply();
    assert(!race.power.sourceToken(1) && race.power.mustTurnOff);
    race.step(erhaipower::OtgVbusOff, PbmPropOplusOtgVbusEnable, 0);
    race.step(erhaipower::OtgBoostLimit, PbmPropOplusOtgBoostCurrent, 1250);
    race.step(erhaipower::OtgVbusOn, PbmPropOplusOtgVbusEnable, 1);
    assert(race.power.sourceToken(1) != 0);

    // Sink conflict and driver stop withdraw supply and turn off VBUS.
    race.sink = true;
    race.step(erhaipower::OtgVbusOff, PbmPropOplusOtgVbusEnable, 0);
    assert(!race.power.sourceToken(1) && !race.power.vbusOn);
    race.sink = false;
    race.notify(PBM_NOTIF_OPLUS_OTG_ENABLE);
    race.step(erhaipower::OtgBoostLimit, PbmPropOplusOtgBoostCurrent, 1250);
    race.step(erhaipower::OtgVbusOn, PbmPropOplusOtgVbusEnable, 1);
    race.stopping = true;
    race.step(erhaipower::OtgVbusOff, PbmPropOplusOtgVbusEnable, 0);
    assert(!race.power.activeOrPending());
    race.idle();

    // PDR restart clears firmware state (no spurious VBUS OFF); same-PD reconnect turns it off.
    Port resets;
    resets.arm();
    resets.notify(PBM_NOTIF_OPLUS_OTG_ENABLE);
    resets.step(erhaipower::OtgBoostLimit, PbmPropOplusOtgBoostCurrent, 1250);
    resets.step(erhaipower::OtgVbusOn, PbmPropOplusOtgVbusEnable, 1);
    resets.power.reset(true);
    assert(!resets.power.mustTurnOff && !resets.power.vbusOn);
    resets.step(erhaipower::OtgApEnable, PbmPropOplusOtgApEnable, 1);
    resets.step(erhaipower::OtgSwitchEnable, PbmPropOplusOtgSwitch, 1);
    resets.notify(PBM_NOTIF_OPLUS_OTG_ENABLE);
    resets.step(erhaipower::OtgBoostLimit, PbmPropOplusOtgBoostCurrent, 1250);
    resets.step(erhaipower::OtgVbusOn, PbmPropOplusOtgVbusEnable, 1);
    resets.power.reset(false);
    assert(resets.power.mustTurnOff);
    resets.step(erhaipower::OtgVbusOff, PbmPropOplusOtgVbusEnable, 0);
    resets.step(erhaipower::OtgApEnable, PbmPropOplusOtgApEnable, 1);
    resets.step(erhaipower::OtgSwitchEnable, PbmPropOplusOtgSwitch, 1);

    // Non-OPLUS or assumed layouts must refuse OTG property writes.
    Port guarded;
    guarded.battery.layout = PbmLayoutQti;
    assert(pagani_bm_set(&guarded.battery, PBM_OP_USB_SET, PbmPropOplusOtgVbusEnable, 1, 1) == -2);
    guarded.battery.layout = PbmLayoutOplus;
    guarded.battery.layout_assumed = 1;
    assert(pagani_bm_set(&guarded.battery, PBM_OP_USB_SET, PbmPropOplusOtgVbusEnable, 1, 1) == -2);

    // 9 V sink path, pending restore, or in-flight PDO write blocks OTG boost.
    erhaipower::ChargeModel charge{};
    assert(!erhaipower::chargerOwnsVoltage(charge));
    charge.supply.path = erhaipower::Supply::Fixed9;
    assert(erhaipower::chargerOwnsVoltage(charge));
    charge.supply.leave();
    charge.supply.pdoTouched = true;
    assert(erhaipower::chargerOwnsVoltage(charge));
    charge.supply.pdoTouched = false;
    charge.levers.inFlight = true;
    charge.levers.pending.lever = erhaipower::Pdo;
    assert(erhaipower::chargerOwnsVoltage(charge));
    charge.levers.pending.lever = erhaipower::Fcc;
    assert(!erhaipower::chargerOwnsVoltage(charge));

    std::puts("PASS OTG detection, boost limit warning, transient recovery, timeout/race/stop shutoff, PDR vs transport reset and interlocks");
}
