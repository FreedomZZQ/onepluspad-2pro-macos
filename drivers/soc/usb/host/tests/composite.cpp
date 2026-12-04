// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "hid-fixture.h"
#include <cstdio>
#include <map>

static int32_t sendPhysical(unsigned op, unsigned slot, unsigned dci, unsigned iface, unsigned kind,
                            const uint8_t *data, unsigned size)
{
  erhaiphysicalhid::Request r;
  r.operation = erhaiphysicalhid::Operation(op);
  r.slot = uint8_t(slot);
  r.dci = uint8_t(dci);
  r.interfaceNumber = uint8_t(iface);
  r.protocol = uint8_t(kind);
  r.length = uint8_t(size);
  r.periodMs = 8;
  r.bytes = data;
  return receivePhysical(r);
}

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

  // Parameter validation and duplicate endpoint mismatch.
  assert(sendPhysical(erhaiphysicalhid::Input, 9, 3, 0, 1, a, 8) == -1);
  assert(sendPhysical(erhaiphysicalhid::Input, 1, 2, 0, 1, a, 8) == -1);
  assert(sendPhysical(erhaiphysicalhid::Input, 1, 3, 0, 1, a, 7) == -1);
  assert(k1(erhaiphysicalhid::Publish) == 0 &&
         sendPhysical(erhaiphysicalhid::Input, 2, 3, 1, 1, a, 8) == -1);
  assert(k2(erhaiphysicalhid::Publish) == 0);
  // The Bolt and LIGHTSPEED receivers both announce a keyboard and a mouse; test both port orders.
  for (unsigned bolt : {2u, 3u}) {
    const unsigned lightspeed = 5 - bolt;
    auto pointer = [](unsigned slot, unsigned op, const uint8_t *p = nullptr, unsigned len = 0) {
      return sendPhysical(op, slot, 5, 1, erhaiphysicalhid::kProtocolMouse, p, len);
    };
    assert(pointer(2, erhaiphysicalhid::Publish) == 0 && pointer(3, erhaiphysicalhid::Publish) == 0);
    assert(sendPhysical(erhaiphysicalhid::Input, bolt, 3, 0, 1, a, 8) == 0 && sink.report[3] == 4);
    assert(sendPhysical(erhaiphysicalhid::Input, bolt, 3, 0, 1, neutral, 8) == 0);
    const uint8_t wheel[] = {2, 0x80, 1, 0xfc, 0xff, 0xff, 1};
    assert(pointer(bolt, erhaiphysicalhid::Input, mouse, 3) == 0);
    assert(pointer(lightspeed, erhaiphysicalhid::Input, wheel, 7) == 0 &&
           sink.report == std::vector<uint8_t>({7, 3, 0x80, 1, 0xfc, 0xff, 0xff, 1}));
    assert(pointer(bolt, erhaiphysicalhid::Remove) == 0 &&
           sink.report == std::vector<uint8_t>({7, 2, 0, 0, 0, 0, 0, 0}));
    assert(pointer(lightspeed, erhaiphysicalhid::Remove) == 0 && !sink.report[1]);
  }
  // A removed keyboard cannot retry its own key-up. Keep the other
  // receiver's keys held when the service accepts the pending release.
  assert(k1(erhaiphysicalhid::Input, a) == 0);
  assert(k2(erhaiphysicalhid::Input, b) == 0);
  erhaiphysicalhid::Request removeReq;
  removeReq.operation = erhaiphysicalhid::Remove;
  removeReq.slot = 2;
  removeReq.dci = 3;
  removeReq.protocol = erhaiphysicalhid::kProtocolKeyboard;
  removeReq.periodMs = 1;
  auto unavailable = [](const uint8_t *, unsigned) -> int32_t { return -5; };
  assert(routes.dispatch(removeReq, unavailable) == -5 && routes.retryIntervalMs());
  // The host may be blocked in hub debounce or already stopped. Drive only
  // the HID consumer through two more refusals.
  unsigned elapsed = 0;
  for (unsigned retry = 0; retry < 2; ++retry) {
    elapsed += routes.retryIntervalMs();
    assert(routes.retryReleases(unavailable) == -5 && routes.retryIntervalMs());
  }
  elapsed += routes.retryIntervalMs();
  assert(!routes.retryReleases(submitComposite));
  assert(elapsed == 3 && routes.retryIntervalMs() == 0);
  assert(!routes.retryIntervalMs() && sink.report == std::vector<uint8_t>({5, 2, 0, 5, 6, 0, 0, 0, 0}));
  assert(k1(erhaiphysicalhid::Publish) == 0);
  assert(k1(erhaiphysicalhid::Remove) == 0 && k2(erhaiphysicalhid::Remove) == 0);
  // The next mouse can use the same endpoint. The button-up from the
  // old mouse must arrive first, with no replay of its relative motion.
  removeReq.dci = 5;
  removeReq.interfaceNumber = 1;
  removeReq.protocol = erhaiphysicalhid::kProtocolMouse;
  assert(sendPhysical(erhaiphysicalhid::Publish, 2, 5, 1, removeReq.protocol, nullptr, 0) == 0);
  assert(sendPhysical(erhaiphysicalhid::Input, 2, 5, 1, removeReq.protocol, mouse, 3) == 0);
  assert(routes.dispatch(removeReq, unavailable) == -5);
  assert(sendPhysical(erhaiphysicalhid::Publish, 2, 5, 1, removeReq.protocol, nullptr, 0) == 0);
  auto input = removeReq;
  input.operation = erhaiphysicalhid::Input;
  input.bytes = mouse;
  input.length = 3;
  std::vector<unsigned> buttons;
  assert(routes.dispatch(input, [&](const uint8_t *v, unsigned n) {
    buttons.push_back(v[1]);
    if (!v[1]) assert(std::all_of(v + 2, v + n, [](auto x) { return x == 0; }));
    return submitComposite(v, n);
  }) == 0);
  assert(buttons == std::vector<unsigned>({0, 1}) && !routes.retryIntervalMs());
  // The attached receiver may never send another report after a key-up.
  // Both receivers hold Shift and B. Only the first one holds Control and A.
  uint8_t chord[8] = {3, 0, 4, 5};
  assert(k1(erhaiphysicalhid::Input, chord) == 0 && k2(erhaiphysicalhid::Input, b) == 0);
  input.dci = 3;
  input.interfaceNumber = 0;
  input.protocol = erhaiphysicalhid::kProtocolKeyboard;
  input.length = 8;
  input.bytes = b;
  assert(routes.dispatch(input, unavailable) == -5 && routes.retryIntervalMs());
  input.bytes = neutral;
  assert(routes.dispatch(input, unavailable) == -5);
  routes.retryReleases(submitComposite);
  assert(!routes.retryIntervalMs() && sink.report == std::vector<uint8_t>({5, 2, 0, 5, 6, 0, 0, 0, 0}));
  assert(k2(erhaiphysicalhid::Remove) == 0 &&
         sink.report == std::vector<uint8_t>({5, 0, 0, 0, 0, 0, 0, 0, 0}));
  assert(k1(erhaiphysicalhid::Remove) == 0);
  // The last mouse report released its button while the wheel was moving.
  // On recovery the button-up is due once, with no motion or wheel movement.
  uint8_t movingUp[7] = {0, 12, 0, 8, 0, 1, 0};
  input = removeReq;
  input.operation = erhaiphysicalhid::Input;
  input.bytes = movingUp;
  input.length = sizeof(movingUp);
  assert(routes.dispatch(input, unavailable) == -5 && routes.retryIntervalMs());
  routes.retryReleases(submitComposite);
  assert(!routes.retryIntervalMs() && sink.report == std::vector<uint8_t>({7, 0, 0, 0, 0, 0, 0, 0}));
  puts("PASS composite report sizes, signed motion, two-keyboard merge, rollover and release");
}
