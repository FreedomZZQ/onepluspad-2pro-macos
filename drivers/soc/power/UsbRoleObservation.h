// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "UsbcObservation.h"

namespace erhaipower {
// A UCSI notification can mean command completion or a changed connector.
// Keep an existing host session while its owner reads which one happened.
struct UsbRoleObservation {
    PianoUsbcObservation last = {};
    uint32_t failures = 0, changedSeq = 0, unplugs = 0;
    bool partnerChanged = false;
    uint32_t powerChangeSeq = 0;
    bool powerChanging = false;

    bool powerDirectionKnown(const PianoChargeContract &c) const {
        return !powerChanging || c.seq != powerChangeSeq;
    }

    bool blocksBoost(const PianoChargeContract &c) const {
        // A routine status read can make a committed sink temporarily stale.
        // Keep the tablet's output off until the dock changes direction.
        return !powerDirectionKnown(c) || (c.connected && c.sink);
    }

    bool received(const PianoChargeContract &c, unsigned oldStage) {
        if (oldStage != PianoContractStatus && oldStage != PianoContractVerify) return false;
        // A valid second status can disagree with the first because the dock
        // left. The charger drops that contract, but the port still saw the unplug.
        const bool mismatch = oldStage == PianoContractVerify && c.stage == PianoContractIdle &&
            c.last_error == PIANO_CONTRACT_CHANGED;
        const bool accepted = c.stage == PianoContractAck && c.next_stage != PianoContractRejected;
        if (!accepted && !mismatch) return false;
        // GET_CONNECTOR_STATUS bit 19 is connected and bits 31:29 identify
        // the data partner. A detach or role change takes effect before the
        // charger finishes reading the new partner's power capabilities.
        constexpr uint32_t connected = 1u << 19, dataPartner = connected | (7u << 29);
        constexpr uint32_t connectChange = 1u << 14;
        // Two powered partners can present the same roles. A reported
        // disconnect/reconnect still makes the old input reading obsolete.
        // PD reads status twice, before and after the power capabilities.
        // Either reply can report a new plug before its change is acknowledged.
        const uint32_t flags = c.message_in[0];
        const uint32_t before = oldStage == PianoContractStatus ? c.status_flags : c.stage_flags;
        const bool plugChanged = c.connector_event && (flags & connectChange);
        const bool wasConnected = before & connected;
        const bool isConnected = flags & connected;
        // UCSI GET_CONNECTOR_STATUS bit 20 says which side supplies VBUS.
        // The data partner can stay put when the dock loses its charger.
        // Its old input reading cannot power the port in the new direction.
        constexpr uint32_t powerRole = connected | (1u << 20);
        const bool wasSink = (before & powerRole) == connected;
        const bool nowSink = (flags & powerRole) == connected;
        if (isConnected && wasSink != nowSink) {
            powerChanging = true;
            powerChangeSeq = c.seq;
        }
        // An empty port with Connect Change set may have been plugged and
        // unplugged between reads. Its first ordinary empty reading is just a baseline.
        if ((wasConnected && !isConnected) || (plugChanged && (wasConnected || !isConnected)))
            ++unplugs;
        if (!plugChanged && !((before ^ flags) & dataPartner)) return false;
        changedSeq = c.seq;
        partnerChanged = true;
        last = {};
        return true;
    }

    PianoUsbcObservation pending(const PianoChargeContract &c, PianoUsbcObservation &current,
                                 uint32_t portGeneration) {
        current.generation = portGeneration;
        if (c.seq != powerChangeSeq) powerChanging = false;
        if (partnerChanged && c.seq == changedSeq) {
            current.valid = 0;
            current.status_bytes = 0;
            return {};
        }
        partnerChanged = false;
        if (current.valid) {
            last = current;
            failures = c.failures;
            return {};
        }
        const bool reading = c.notify_pending || (c.last_error == PIANO_CONTRACT_CHANGED &&
            c.stage != PianoContractIdle && c.stage != PianoContractRejected);
        if (!current.ready || !reading || c.failures != failures || last.generation != current.generation ||
            c.next_stage == PianoContractRejected) last = {};
        // Keep the original expiry. Only the active host can ask for this
        // result. A new host always waits for a committed connector status.
        return last;
    }
};
}
