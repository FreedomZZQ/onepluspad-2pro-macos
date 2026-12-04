// SPDX-License-Identifier: BSD-2-Clause-Patent
// Shared boot-protocol HID report contract between PianoUsbHost and PianoDwc3.
#pragma once
#include <stdint.h>

namespace erhaiphysicalhid {

constexpr char kFunctionName[] = "erhai-physical-boot-report";
constexpr unsigned kMaxSlots = 8;
constexpr unsigned kInputsPerSlot = 4; // interrupt rings reserved in each xHCI slot page
constexpr uint8_t kProtocolKeyboard = 1;
constexpr uint8_t kProtocolMouse = 2;
constexpr unsigned kBootKeyboardBytes = 8; // HID 1.11 Appendix B.1
constexpr unsigned kBootMouseBytes = 3;    // HID 1.11 Appendix B.2

// Composite pointer payload: buttons, signed 16-bit X/Y, signed 8-bit Wheel and AC Pan.
constexpr unsigned kPointerBytes = 7;

enum Operation : uint8_t { Publish = 1, Input, Remove };

struct Request {
  Operation operation = Publish;
  uint8_t slot = 0;
  uint8_t dci = 0;
  uint8_t interfaceNumber = 0;
  uint8_t protocol = 0;
  uint8_t length = 0;
  uint16_t periodMs = 0; // Endpoint service interval in whole milliseconds.
  const uint8_t *bytes = nullptr;
};

inline unsigned reportBytes(uint8_t protocol)
{
  return protocol == kProtocolKeyboard ? kBootKeyboardBytes : kBootMouseBytes;
}

inline bool valid(const Request &r)
{
  if (!r.periodMs || r.slot < 1 || r.slot > kMaxSlots || r.dci < 3 || r.dci > 31 || !(r.dci & 1) ||
      (r.protocol != kProtocolKeyboard && r.protocol != kProtocolMouse))
    return false;
  if (r.operation == Input)
    return r.bytes && (r.length == reportBytes(r.protocol) || (r.protocol == kProtocolMouse && r.length == kPointerBytes));
  return (r.operation == Publish || r.operation == Remove) && !r.bytes && !r.length;
}

inline bool held(uint8_t protocol, const uint8_t *bytes)
{
  if (protocol == kProtocolMouse)
    return (bytes[0] & 0x07u) != 0;
  if (bytes[0])
    return true;
  for (unsigned i = 2; i < kBootKeyboardBytes; ++i)
    if (bytes[i])
      return true;
  return false;
}

} // namespace erhaiphysicalhid
