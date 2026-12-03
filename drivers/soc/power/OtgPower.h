// SPDX-License-Identifier: BSD-2-Clause-Patent
// Erhai OTG VBUS boost state machine, matching qcom_battmgr_otg_init() and
// qcom_battmgr_otg_worker() in yzddmr6/linux-sm8750
// drivers/power/supply/qcom_battmgr.c at 658c139dd9f3f51acd019545febb65f7a7956be2.
#pragma once
#include "BatteryBattmgr.h"
#include "ChargeModel.h"

namespace erhaipower {

// Wait until the charger releases any 9 V fixed PDO back to 5 V before
// enabling OTG VBUS boost.
inline bool chargerOwnsVoltage(const ChargeModel &model)
{
    return model.supply.pdoTouched || model.supply.path == Supply::Fixed9 ||
           (model.levers.inFlight && model.levers.pending.lever == Pdo);
}

enum OtgAction : uint8_t {
    OtgIdle = 0,
    OtgApEnable,
    OtgSwitchEnable,
    OtgBoostLimit,
    OtgVbusOn,
    OtgVbusOff,
};

struct OtgPower {
    bool apEnabled = false;
    bool apTried = false;
    bool switchEnabled = false;
    bool switchTried = false;
    bool requested = false;
    bool limitAttempted = false;
    bool vbusOn = false;
    bool mustTurnOff = false;
    bool offFailed = false;
    uint32_t generation = 0;
    uint32_t sentGeneration = 0;
    uint32_t failedGeneration = 0;
    uint32_t notifications = 0;
    uint32_t lastNotification = 0;
    uint32_t completedAtSend = 0;
    uint32_t boostMa = 0;
    OtgAction pending = OtgIdle;
    OtgAction lastAction = OtgIdle;
    int32_t lastResult = 0;

    // A charger PD restart clears firmware state (qcom_battmgr_pdr_notify);
    // a GLINK transport reconnect on the same PD may leave boost on.
    void reset(bool firmwareRestarted)
    {
        const bool turnOff = !firmwareRestarted && (vbusOn || pending == OtgVbusOn || mustTurnOff);
        const uint32_t ma = boostMa;
        *this = {};
        boostMa = ma;
        mustTurnOff = turnOff;
    }

    bool pauseCharging() const { return requested || vbusOn || mustTurnOff; }
    bool activeOrPending() const { return vbusOn || (mustTurnOff && !offFailed) || pending != OtgIdle; }

    uint64_t sourceToken(uint32_t transportGeneration) const
    {
        if (!requested || !vbusOn || mustTurnOff)
            return 0;
        return (uint64_t(transportGeneration) << 32) | generation;
    }

    void withdraw()
    {
        if (requested)
            ++generation;
        requested = false;
        limitAttempted = false;
        if (vbusOn || pending == OtgVbusOn) {
            mustTurnOff = true;
            offFailed = false;
        }
    }

    bool notify(uint32_t event)
    {
        if (event != PBM_NOTIF_OPLUS_OTG_ENABLE && event != PBM_NOTIF_OPLUS_OTG_DISABLE)
            return false;
        lastNotification = event;
        ++notifications;
        if (event == PBM_NOTIF_OPLUS_OTG_ENABLE) {
            if (!requested) {
                ++generation;
                limitAttempted = false;
            }
            requested = true;
            return true;
        }
        withdraw();
        return true;
    }

    bool complete(const PbmState &b)
    {
        if (pending == OtgIdle || completedAtSend == b.last_set_done)
            return false;
        lastAction = pending;
        pending = OtgIdle;
        lastResult = b.last_set_result;
        if (lastResult) {
            // qcom_battmgr_otg_worker(): a current-limit error is non-fatal;
            // proceed to VBUS enable.
            if (lastAction == OtgBoostLimit) {
                limitAttempted = requested && generation == sentGeneration;
                return true;
            }
            if (lastAction == OtgVbusOn) {
                failedGeneration = sentGeneration;
                // A timed-out VBUS enable may have taken effect on the firmware.
                if (lastResult == -60) {
                    mustTurnOff = true;
                    offFailed = false;
                }
            } else if (lastAction == OtgVbusOff) {
                offFailed = true;
            }
            return true;
        }
        switch (lastAction) {
        case OtgApEnable:
            apEnabled = true;
            break;
        case OtgSwitchEnable:
            switchEnabled = true;
            break;
        case OtgBoostLimit:
            limitAttempted = requested && generation == sentGeneration;
            break;
        case OtgVbusOn:
            vbusOn = true;
            if (!requested || generation != sentGeneration) {
                mustTurnOff = true;
                offFailed = false;
            }
            break;
        case OtgVbusOff:
            vbusOn = false;
            mustTurnOff = false;
            offFailed = false;
            break;
        default:
            break;
        }
        return true;
    }

    // Queue at most one OTG write when the battmgr queue is empty so stale
    // enables cannot survive a detach.
    bool next(PbmState &b, bool sinkConflict, bool stopping)
    {
        if (stopping || (sinkConflict && (vbusOn || pending == OtgVbusOn)))
            withdraw();
        if (pending != OtgIdle || pagani_bm_busy(&b) || b.queued || !b.enabled)
            return false;
        OtgAction action = OtgIdle;
        uint32_t property = 0;
        uint32_t value = 0;
        if (mustTurnOff && !offFailed) {
            action = OtgVbusOff;
            property = PbmPropOplusOtgVbusEnable;
            value = 0;
        } else if (stopping || mustTurnOff) {
            return false;
        } else if (!apTried) {
            action = OtgApEnable;
            property = PbmPropOplusOtgApEnable;
            value = 1;
            apTried = true;
        } else if (apEnabled && !switchTried) {
            action = OtgSwitchEnable;
            property = PbmPropOplusOtgSwitch;
            value = 1;
            switchTried = true;
        } else if (!switchEnabled || !requested || vbusOn || sinkConflict || generation == failedGeneration) {
            return false;
        } else if (!limitAttempted) {
            action = OtgBoostLimit;
            property = PbmPropOplusOtgBoostCurrent;
            value = boostMa;
        } else {
            action = OtgVbusOn;
            property = PbmPropOplusOtgVbusEnable;
            value = 1;
        }
        if (pagani_bm_set(&b, PBM_OP_USB_SET, property, value, 0x4f544700u + action)) {
            lastAction = action;
            lastResult = -1;
            if (action == OtgVbusOn)
                failedGeneration = generation;
            else if (action == OtgVbusOff)
                offFailed = true;
            return true;
        }
        pending = action;
        sentGeneration = generation;
        completedAtSend = b.last_set_done;
        return true;
    }
};

} // namespace erhaipower
