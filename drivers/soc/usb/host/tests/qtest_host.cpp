// SPDX-License-Identifier: BSD-2-Clause-Patent
// Exercise NativeUsb2<Hal> against a disposable QEMU qemu-xhci controller.
#include "NativeUsb2.h"
#include "hid-fixture.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

using namespace erhaiphysical;
using namespace pianousbhost;

struct QHal {
  static constexpr uint64_t bar = 0xc0000000, dma = 0x01000000;
  static constexpr uint32_t bytes = 0x20000;
  FILE *reader, *writer;
  std::vector<std::pair<uint64_t, uint32_t>> stores;

  explicit QHal(const char *path)
  {
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    assert(fd >= 0 && strlen(path) < sizeof(addr.sun_path));
    strcpy(addr.sun_path, path);
    assert(connect(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) == 0);
    reader = fdopen(fd, "r");
    writer = fdopen(dup(fd), "w");
    assert(reader && writer);
  }
  ~QHal()
  {
    fclose(writer);
    fclose(reader);
  }
  uint32_t request(const char *cmd, uint64_t address, uint32_t value = 0)
  {
    if (!strcmp(cmd, "readl"))
      fprintf(writer, "%s 0x%llx\n", cmd, (unsigned long long)address);
    else
      fprintf(writer, "%s 0x%llx 0x%x\n", cmd, (unsigned long long)address, value);
    fflush(writer);
    char response[160];
    if (!fgets(response, sizeof(response), reader) || strncmp(response, "OK", 2)) {
      fprintf(stderr, "QTest command failed at offset 0x%llx\n", (unsigned long long)address);
      abort();
    }
    return uint32_t(strtoul(response + 2, nullptr, 0));
  }
  uint32_t rd(uint64_t pa)
  {
    assert(pa >= kXhci && pa + 4 <= kXhci + kXhciBytes);
    return request("readl", bar + pa - kXhci);
  }
  void wr(uint64_t pa, uint32_t value)
  {
    assert(pa >= kXhci && pa + 4 <= kXhci + kXhciBytes);
    stores.emplace_back(pa, value);
    request("writel", bar + pa - kXhci, value);
  }
  uint32_t memRd(uint32_t offset)
  {
    assert(offset <= bytes - 4);
    return request("readl", dma + offset);
  }
  void memWr(uint32_t offset, uint32_t value)
  {
    assert(offset <= bytes - 4);
    request("writel", dma + offset, value);
  }
  uint64_t dmaBus() const { return dma; }
  void memBarrier() {}
  void delayUs(uint32_t us) { usleep(us); }
  void sleepMs(uint32_t ms) { usleep(ms * 1000); }
};

// PCI qemu-xhci latches ERSTBA on the high dword store (standard xHCI),
// whereas the SM8750 DWC3 host uses XHCI_WRITE_64_HI_LO on ERSTBA.
namespace pianousbhost {
template <> inline void writeErstBase(QHal &h, uint64_t reg, uint64_t value) { wr64(h, reg, value); }
} // namespace pianousbhost

static void phase(const char *name)
{
  puts(name);
  fflush(stdout);
  char line[40];
  assert(fgets(line, sizeof(line), stdin) && !strcmp(line, "go\n"));
}

static bool hasPower = true;
static bool powered(void *) { return hasPower; }

int main(int argc, char **argv)
{
  assert(argc == 3);
  const bool nested = !strcmp(argv[2], "nested");
  QHal h(argv[1]);
  Xhci x = readCaps(h);
  assert(walkProtocols(x, [&](uint64_t pa) { return h.rd(pa); }));
  assert(x.maxPorts == 2 && portMajor(x, 1) != portMajor(x, 2));
  Rings rings;
  rings.l = ringLayout(x, 8);
  rings.bus = h.dmaBus();
  assert(!rings.l.error && rings.l.bytes <= h.bytes);
  assert(xhciReset(h, x).ok);
  assert(xhciInit(h, x, rings).ok);
  portsUp(h, x);
  assert(xhciRun(h, x).ok);
  auto test = noop(h, x, rings);
  if (!test.ok)
    fprintf(stderr, "No-op %s status=%#x event=%u/%u other=%u\n", test.why, test.usbsts, test.completion.type(),
            test.completion.code(), test.other);
  assert(test.ok);
  for (unsigned p = 1; p <= x.maxPorts; ++p)
    assert(!(h.rd(portscAt(x, p)) & kPortCcs));
  printf("MAP %u %u\n", portMajor(x, 1), portMajor(x, 2));
  phase("READY");

  unsigned selected = 0;
  for (unsigned p = 1; p <= x.maxPorts; ++p) {
    const uint32_t st = h.rd(portscAt(x, p));
    if (portMajor(x, p) == 2 && (st & kPortCcs) && !(st & kPortPed)) {
      assert(!selected);
      selected = p;
    }
  }
  assert(selected);
  h.stores.clear();
  hasPower = strcmp(argv[2], "deny") != 0;
  sink.rejectFirstKey = true;

  NativeUsb2<QHal> controller;
  if (!controller.start(h, x, rings, h.bytes, powered, receivePhysical)) {
    if (!hasPower) {
      assert(controller.progress.fault == UsbProgress::SourceWithdrawn && !sink.created && h.stores.empty());
      controller.closeInputs();
      assert(xhciStop(h, x).ok);
      phase("REFUSED");
      return 0;
    }
    const auto &s = controller.progress;
    fprintf(stderr, "native failed phase=%u fault=%u type=%u cc=%u slot=%u\n", s.phase, s.fault, s.lastType, s.cc,
            s.slot);
    return 1;
  }

  assert(hasPower && sink.created == 2);
  unsigned resets = 0;
  for (const auto &[reg, value] : h.stores) {
    assert(reg != portscAt(x, selected == 1 ? 2 : 1));
    if (reg != portscAt(x, selected))
      continue;
    assert(!(value & (kPortPed | kPortLws | kPortWpr)));
    if (value & kPortPr)
      ++resets;
  }
  assert(resets == 1);
  const auto &native = controller.progress;
  fprintf(stderr, "enumerated devices=%u hubs=%u keyboards=%u mice=%u\n", native.devices, native.hubs,
          native.keyboards, native.mice);
  assert(native.devices == (nested ? 4u : 3u) && native.hubs == (nested ? 2u : 1u) && native.keyboards == 1 &&
         native.mice == 1);
  printf("ENABLED %u %u %u\n", selected, native.rootBefore, native.rootAfter);
  fflush(stdout);
  phase("INPUT");

  const auto until = [&](const auto &value, auto expected) {
    for (unsigned i = 0; i < 1000 && value != expected; ++i) {
      assert(controller.poll());
      // In the kernel the HID service has its own scheduled callback.
      if (routes.retryIntervalMs()) routes.retryReleases(submitComposite);
      h.sleepMs(2);
    }
    assert(value == expected);
  };
  until(sink.rejected, true);
  assert(!sink.down);
  phase("MOUSE");
  until(sink.moved, true);
  assert(!sink.down);
  phase("WHEEL_UP");
  until(sink.scrolled, true);
  phase("WHEEL_DOWN");
  until(sink.reversed, true);
  phase("RECOVER");
  until(sink.neutralAfterRejection, true);
  phase("PRESS");
  until(sink.down, true);
  // This receiver goes quiet after key-up. Refuse the report and its first retry.
  sink.rejectReleases = 2;
  phase("RELEASE");
  until(sink.released, true);
  assert(sink.down && !sink.rejectReleases);
  printf("HID %u %u %u %u\n", sink.down, sink.released, sink.moved, native.completed);
  fflush(stdout);

  sink.down = sink.released = false;
  phase("HOLD_KEY");
  until(sink.down, true);
  sink.rejectReleases = 2;
  phase("REMOVE_KEYBOARD");
  until(sink.released, true);
  until(sink.dx, 12);
  assert(!sink.rejectReleases && sink.removed == 1 && sink.created == 2 && !native.keyboards && native.mice == 1);
  phase("REATTACH_KEYBOARD");
  until(sink.created, 3u);
  assert(native.keyboards == 1 && native.mice == 1);
  sink.down = sink.released = false;
  phase("HOLD_REPLACEMENT");
  until(sink.down, true);
  until(sink.buttons, 1u);
  phase("REMOVE_MOUSE");
  until(sink.buttons, 0u);
  assert(sink.removed == 2 && !sink.released && native.keyboards == 1 && !native.mice);
  if (nested) {
    phase("REMOVE_SECOND_HUB");
    until(sink.released, true);
    assert(native.hubs == 1 && native.devices == 1 && !native.keyboards && !native.mice);
  }
  phase("UNPLUG");
  bool disconnected = false;
  for (unsigned i = 0; i < 600 && !disconnected; ++i) {
    disconnected = !controller.poll();
    if (!disconnected)
      h.sleepMs(2);
  }
  assert(disconnected && native.fault == UsbProgress::RootDisconnected);
  controller.closeInputs();
  assert(sink.removed == 3);
  controller.closeInputs();
  assert(sink.removed == 3);
  assert(xhciStop(h, x).ok);
  phase("STOPPED");
}
