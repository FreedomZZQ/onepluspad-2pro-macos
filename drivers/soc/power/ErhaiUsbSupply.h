// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <PianoUsbcContract.h>

// Snapshot the current USB-C observation into *out and return the active OTG
// supply generation token (0 when VBUS boost is not active for host mode).
extern "C" uint64_t erhai_usb_supply_observation(PianoUsbcObservation *out);
