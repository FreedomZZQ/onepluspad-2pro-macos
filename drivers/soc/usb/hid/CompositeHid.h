// SPDX-License-Identifier: BSD-2-Clause-Patent
// Composite HID descriptor and multi-keyboard/mouse report routing for
// PianoDwc3's matched IOHIDDevice. Combines PianoKeyboard's keyboard/consumer
// descriptor (reports 5 and 6) with its pointer descriptor tagged as report 7.
#pragma once
#include "PhysicalHid.h"
#include "HidDescriptors.h"

namespace erhaicomposite {

constexpr uint8_t kKeyboardReportId = 5;
constexpr uint8_t kMouseReportId = 7;
constexpr uint8_t kHidErrorRollOver = 1;
constexpr unsigned kMaxKeyboards = 2;
constexpr unsigned kMouseRouteIndex = kMaxKeyboards;
constexpr unsigned kRouteCount = kMaxKeyboards + 1;

struct Descriptor {
  uint8_t bytes[sizeof(pianokeyboard::kKeyboardDescriptor) + sizeof(pianokeyboard::kPointerDescriptor) + 2] = {};
};

constexpr Descriptor describe()
{
  static_assert(pianokeyboard::kPointerDescriptor[4] == 0xa1 && pianokeyboard::kPointerDescriptor[5] == 1,
                "mouse application collection");
  Descriptor out{};
  unsigned at = 0;
  for (auto byte : pianokeyboard::kKeyboardDescriptor)
    out.bytes[at++] = byte;
  unsigned i = 0;
  for (auto byte : pianokeyboard::kPointerDescriptor) {
    if (i++ == 6) {
      out.bytes[at++] = 0x85; // Report ID
      out.bytes[at++] = kMouseReportId;
    }
    out.bytes[at++] = byte;
  }
  return out;
}

constexpr Descriptor layout = describe();

// Two physical boot keyboards share report 5, so a release on one must keep
// keys held on the other.
class Reports {
  uint8_t held[kMaxKeyboards][erhaiphysicalhid::kBootKeyboardBytes] = {};

public:
  void forget(unsigned index)
  {
    if (index < kMaxKeyboards)
      for (auto &v : held[index])
        v = 0;
  }

  template <class Send> int32_t send(unsigned index, const uint8_t *raw, unsigned size, Send submit)
  {
    using namespace erhaiphysicalhid;
    if (index == kMouseRouteIndex) {
      if (!raw || size != kBootMouseBytes)
        return -1;
      const uint8_t report[8] = {
          kMouseReportId,
          uint8_t(raw[0] & 0x07u),
          raw[1], uint8_t(raw[1] & 0x80u ? 0xffu : 0x00u),
          raw[2], uint8_t(raw[2] & 0x80u ? 0xffu : 0x00u),
          0, 0,
      };
      return submit(report, sizeof(report));
    }
    if (index >= kMaxKeyboards || !raw || size != kBootKeyboardBytes)
      return -1;
    uint8_t report[9] = {kKeyboardReportId};
    unsigned count = 0;
    bool overflow = false;
    for (unsigned k = 0; k < kMaxKeyboards; ++k) {
      const uint8_t *keys = k == index ? raw : held[k];
      report[1] |= keys[0];
      for (unsigned i = 2; i < kBootKeyboardBytes; ++i) {
        const uint8_t usage = keys[i];
        if (!usage)
          continue;
        if (usage <= 3) {
          overflow = true;
          continue;
        }
        bool seen = false;
        for (unsigned n = 0; n < count; ++n)
          seen |= report[3 + n] == usage;
        if (!seen) {
          if (count < 6)
            report[3 + count++] = usage;
          else
            overflow = true;
        }
      }
    }
    if (overflow)
      for (unsigned i = 3; i < sizeof(report); ++i)
        report[i] = kHidErrorRollOver;
    const int32_t status = submit(report, sizeof(report));
    if (!status)
      for (unsigned i = 0; i < kBootKeyboardBytes; ++i)
        held[index][i] = raw[i];
    return status;
  }
};

// Maps physical USB (slot, dci) interrupt-IN endpoints onto at most two
// keyboard routes and one mouse route on the composite IOHIDDevice.
template <int32_t Invalid, int32_t Full> class Routes {
  struct Route {
    bool active = false, down = false;
    uint8_t slot = 0, dci = 0, iface = 0;
  };
  Route routes[kRouteCount] = {};
  Reports reports;

public:
  template <class Send> int32_t dispatch(const erhaiphysicalhid::Request &r, Send submit)
  {
    using namespace erhaiphysicalhid;
    if (!valid(r))
      return Invalid;
    const uint8_t neutral[kBootKeyboardBytes] = {};
    const unsigned length = reportBytes(r.protocol);
    unsigned index = 0;
    for (; index < kRouteCount; ++index) {
      const auto &route = routes[index];
      if (route.active && route.slot == r.slot && route.dci == r.dci) {
        if (route.iface != r.interfaceNumber ||
            (index == kMouseRouteIndex ? kProtocolMouse : kProtocolKeyboard) != r.protocol)
          return Invalid;
        break;
      }
    }
    if (r.operation == Remove) {
      if (index == kRouteCount)
        return 0;
      const int32_t status = routes[index].down ? reports.send(index, neutral, length, submit) : 0;
      reports.forget(index);
      routes[index] = {};
      return status;
    }
    if (index == kRouteCount) {
      const unsigned begin = r.protocol == kProtocolKeyboard ? 0 : kMouseRouteIndex;
      const unsigned end = r.protocol == kProtocolKeyboard ? kMaxKeyboards : kRouteCount;
      for (index = begin; index < end; ++index)
        if (!routes[index].active)
          break;
      if (index == end)
        return Full;
      routes[index] = {true, false, r.slot, r.dci, r.interfaceNumber};
    }
    if (r.operation == Publish)
      return 0;
    const int32_t status = reports.send(index, r.bytes, r.length, submit);
    if (!status)
      routes[index].down = held(r);
    return status;
  }
};

} // namespace erhaicomposite
