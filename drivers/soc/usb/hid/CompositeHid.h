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
constexpr unsigned kRouteCount = erhaiphysicalhid::kMaxSlots * erhaiphysicalhid::kInputsPerSlot;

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

// Each interrupt endpoint keeps its own held keys or buttons. Receivers may advertise a
// mouse and a keyboard even when only one of them is paired.
template <int32_t Invalid, int32_t Full> class Routes {
  struct Route {
    uint8_t slot = 0, dci = 0, iface = 0, protocol = 0;
    uint8_t state[erhaiphysicalhid::kBootKeyboardBytes] = {};
  };
  Route routes[kRouteCount] = {};
  unsigned releasePeriods[2] = {}; // One pending release per composite keyboard or pointer report.

  void oweRelease(const erhaiphysicalhid::Request &r)
  {
    unsigned &pending = releasePeriods[r.protocol - 1];
    if (!pending || r.periodMs < pending) pending = r.periodMs;
  }

  void rememberReleases(Route &route, const erhaiphysicalhid::Request &r)
  {
    using namespace erhaiphysicalhid;
    // macOS missed this report. Release only keys or buttons it could have
    // seen pressed. Replaying a missed press could type it after the key was released.
    const uint8_t stillHeld = route.state[0] & r.bytes[0];
    bool changed = stillHeld != route.state[0];
    route.state[0] = stillHeld;
    if (r.protocol == kProtocolKeyboard) {
      bool known = true;
      for (unsigned i = 2; i < kBootKeyboardBytes; ++i)
        if (r.bytes[i] && r.bytes[i] <= 3) known = false; // HID error usages carry no key list
      for (unsigned i = 2; known && i < kBootKeyboardBytes; ++i) {
        const uint8_t key = route.state[i];
        if (!key) continue;
        bool present = false;
        for (unsigned j = 2; j < kBootKeyboardBytes; ++j) present |= r.bytes[j] == key;
        if (!present) {
          route.state[i] = 0;
          changed = true;
        }
      }
    }
    if (changed)
      oweRelease(r);
  }

  template <class Send> int32_t pointer(Route &source, const uint8_t *raw, unsigned length, Send submit)
  {
    using namespace erhaiphysicalhid;
    uint8_t report[1 + kPointerBytes] = {kMouseReportId, uint8_t(raw[0] & 7u)};
    for (const auto &route : routes)
      if (&route != &source && route.protocol == kProtocolMouse)
        report[1] |= route.state[0];
    if (length == kBootMouseBytes) {
      report[2] = raw[1];
      report[3] = raw[1] & 0x80u ? 0xffu : 0;
      report[4] = raw[2];
      report[5] = raw[2] & 0x80u ? 0xffu : 0;
    } else {
      for (unsigned i = 1; i < kPointerBytes; ++i)
        report[1 + i] = raw[i];
    }
    const int32_t status = submit(report, sizeof(report));
    if (!status)
      source.state[0] = raw[0] & 7u;
    return status;
  }

  template <class Send> int32_t keyboard(Route &source, const uint8_t *raw, Send submit)
  {
    using namespace erhaiphysicalhid;
    uint8_t report[1 + kBootKeyboardBytes] = {kKeyboardReportId};
    unsigned count = 0;
    bool overflow = false;
    for (const auto &route : routes) {
      if (route.protocol != kProtocolKeyboard)
        continue;
      const uint8_t *keys = &route == &source ? raw : route.state;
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
        source.state[i] = raw[i];
    return status;
  }

  template <class Send> int32_t release(uint8_t protocol, Send submit)
  {
    using namespace erhaiphysicalhid;
    unsigned &pending = releasePeriods[protocol - 1];
    if (!pending)
      return 0;
    // Report the keys and buttons still held on the remaining receivers.
    // A release has no mouse movement of its own.
    Route removed = {};
    const uint8_t neutral[kBootKeyboardBytes] = {};
    const int32_t status = protocol == kProtocolKeyboard ? keyboard(removed, neutral, submit)
                                                          : pointer(removed, neutral, kBootMouseBytes, submit);
    if (!status)
      pending = 0;
    return status;
  }

public:
  // The HID owner can deliver a key-up while the host enumerates a sibling
  // or gives the controller back. Wake at the removed receiver's interval.
  unsigned retryIntervalMs() const
  {
    unsigned soonest = 0;
    for (unsigned ms : releasePeriods)
      if (ms && (!soonest || ms < soonest)) soonest = ms;
    return soonest;
  }

  template <class Send> int32_t retryReleases(Send submit)
  {
    const int32_t keys = release(erhaiphysicalhid::kProtocolKeyboard, submit);
    const int32_t buttons = release(erhaiphysicalhid::kProtocolMouse, submit);
    return keys ? keys : buttons;
  }

  template <class Send> int32_t dispatch(const erhaiphysicalhid::Request &r, Send submit)
  {
    using namespace erhaiphysicalhid;
    if (!valid(r))
      return Invalid;
    Route *found = nullptr, *unused = nullptr;
    for (auto &route : routes) {
      if (route.slot == r.slot && route.dci == r.dci) {
        if (route.iface != r.interfaceNumber || route.protocol != r.protocol)
          return Invalid;
        found = &route;
        break;
      }
      if (!route.slot && !unused)
        unused = &route;
    }
    if (r.operation == Remove) {
      if (found) {
        if (held(found->protocol, found->state))
          oweRelease(r);
        *found = {};
      }
      return release(r.protocol, submit);
    }
    if (!found) {
      if (!unused)
        return Full;
      found = unused;
      *found = {r.slot, r.dci, r.interfaceNumber, r.protocol};
    }
    if (r.operation == Publish)
      return 0;
    int32_t status = release(r.protocol, submit);
    if (!status)
      status = r.protocol == kProtocolKeyboard ? keyboard(*found, r.bytes, submit)
                                                : pointer(*found, r.bytes, r.length, submit);
    if (status)
      rememberReleases(*found, r);
    return status;
  }
};

} // namespace erhaicomposite
