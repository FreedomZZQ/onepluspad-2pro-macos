// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "hid-fixture.h"
#include <cstdio>
#include <map>

int main()
{
  // Parse the composite HID report descriptor and verify report bit sizes
  // (excluding report IDs), relative 16-bit mouse axes and keyboard LED output.
  unsigned depth = 0, size = 0, count = 0, report = 0;
  std::map<unsigned, unsigned> inputs, outputs;
  bool relative16 = false;
  const auto &d = erhaicomposite::layout.bytes;
  for (unsigned offset = 0; offset < sizeof(d);) {
    const unsigned b = d[offset++], n = (b & 3) == 3 ? 4 : b & 3;
    assert(b != 0xfe && offset + n <= sizeof(d));
    unsigned v = 0;
    for (unsigned i = 0; i < n; ++i)
      v |= unsigned(d[offset++]) << (8 * i);
    switch (b & 0xfc) {
    case 0xa0:
      ++depth;
      break;
    case 0xc0:
      assert(depth);
      --depth;
      break;
    case 0x74:
      size = v;
      break;
    case 0x94:
      count = v;
      break;
    case 0x84:
      report = v;
      break;
    case 0x80:
      assert(report);
      inputs[report] += size * count;
      if (report == erhaicomposite::kMouseReportId && size == 16 && count == 2 && v == 6)
        relative16 = true;
      break;
    case 0x90:
      outputs[report] += size * count;
      break;
    }
  }
  assert(!depth && inputs.size() == 3 && inputs[5] == 64 && inputs[6] == 16 && inputs[7] == 56 &&
         outputs[5] == 8 && relative16);

  uint8_t a[8] = {1, 0, 4, 5}, b[8] = {2, 0, 5, 6}, neutral[8] = {}, mouse[3] = {1, 9, uint8_t(-4)};
  auto k1 = [&](unsigned op, const uint8_t *v = nullptr) {
    return sendPhysical(op, 2, 3, 0, erhaiphysicalhid::kProtocolKeyboard, v, v ? 8 : 0);
  };
  auto k2 = [&](unsigned op, const uint8_t *v = nullptr) {
    return sendPhysical(op, 3, 3, 0, erhaiphysicalhid::kProtocolKeyboard, v, v ? 8 : 0);
  };

  assert(k1(erhaiphysicalhid::Publish) == 0 && k2(erhaiphysicalhid::Publish) == 0 &&
         sendPhysical(erhaiphysicalhid::Publish, 3, 5, 1, erhaiphysicalhid::kProtocolMouse, nullptr, 0) == 0);
  // Two keyboards merge modifiers and deduplicate keys; releasing one keeps the other held.
  assert(k1(erhaiphysicalhid::Input, a) == 0 && k2(erhaiphysicalhid::Input, b) == 0 &&
         sink.report == std::vector<uint8_t>({5, 3, 0, 4, 5, 6, 0, 0, 0}));
  assert(k1(erhaiphysicalhid::Input, neutral) == 0 &&
         sink.report == std::vector<uint8_t>({5, 2, 0, 5, 6, 0, 0, 0, 0}));
  // More than 6 combined keys signals HID ErrorRollOver.
  uint8_t full[8] = {0, 0, 7, 8, 9, 10, 11, 12};
  assert(k1(erhaiphysicalhid::Input, full) == 0 &&
         std::all_of(sink.report.begin() + 3, sink.report.end(), [](auto v) { return v == 1; }));
  assert(k1(erhaiphysicalhid::Remove) == 0 &&
         sink.report == std::vector<uint8_t>({5, 2, 0, 5, 6, 0, 0, 0, 0}));
  // Relative 8-bit mouse motion sign-extends into signed 16-bit report 7 fields.
  assert(sendPhysical(erhaiphysicalhid::Input, 3, 5, 1, erhaiphysicalhid::kProtocolMouse, mouse, 3) == 0 &&
         sink.report == std::vector<uint8_t>({7, 1, 9, 0, 252, 255, 0, 0}));
  assert(k2(erhaiphysicalhid::Remove) == 0 &&
         sink.report == std::vector<uint8_t>({5, 0, 0, 0, 0, 0, 0, 0, 0}));
  assert(sendPhysical(erhaiphysicalhid::Remove, 3, 5, 1, erhaiphysicalhid::kProtocolMouse, nullptr, 0) == 0 &&
         sink.report == std::vector<uint8_t>({7, 0, 0, 0, 0, 0, 0, 0}));

  // Parameter validation, duplicate endpoint mismatch, and route capacity (max 2 keyboards, 1 mouse).
  assert(sendPhysical(erhaiphysicalhid::Input, 9, 3, 0, 1, a, 8) == -1);
  assert(sendPhysical(erhaiphysicalhid::Input, 1, 2, 0, 1, a, 8) == -1);
  assert(sendPhysical(erhaiphysicalhid::Input, 1, 3, 0, 1, a, 7) == -1);
  assert(k1(erhaiphysicalhid::Publish) == 0 &&
         sendPhysical(erhaiphysicalhid::Input, 2, 3, 1, 1, a, 8) == -1);
  assert(k2(erhaiphysicalhid::Publish) == 0 &&
         sendPhysical(erhaiphysicalhid::Publish, 4, 3, 0, 1, nullptr, 0) == -2);
  // Propagate release-send error while still freeing the route for reuse.
  assert(k1(erhaiphysicalhid::Input, a) == 0);
  erhaiphysicalhid::Request removeReq;
  removeReq.operation = erhaiphysicalhid::Remove;
  removeReq.slot = 2;
  removeReq.dci = 3;
  removeReq.protocol = erhaiphysicalhid::kProtocolKeyboard;
  auto unavailable = [](const uint8_t *, unsigned) -> int32_t { return -5; };
  assert(routes.dispatch(removeReq, unavailable) == -5);
  assert(k1(erhaiphysicalhid::Publish) == 0);
  assert(k1(erhaiphysicalhid::Remove) == 0 && k2(erhaiphysicalhid::Remove) == 0);
  puts("PASS composite report sizes, signed motion, two-keyboard merge, rollover and release");
}
