// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <PianoUsbcContract.h>

// Return the connector status and whether power is ready in the reported
// direction. A powered dock can charge the tablet while the tablet hosts USB.
// The generation changes when the partner changes or its reporting service
// restarts. An active host may keep its role during a read of the same port.
// unplugs counts confirmed disconnections, including ones between host polls.
extern "C" bool erhai_usb_port_observation(PianoUsbcObservation *out, bool activeHost, uint32_t *unplugs);
