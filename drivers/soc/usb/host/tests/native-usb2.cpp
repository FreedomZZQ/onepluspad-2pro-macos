// SPDX-License-Identifier: BSD-2-Clause-Patent
// Unit tests for walkProtocols(), portReset() debounce/TRSTRCY, and NativeUsb2
// xHCI/USB 2.0/HID 1.11 protocol behavior (Evaluate Context output-copy,
// control TD cycle-bit giveback across Link wrap, Data-stage ISP without IOC,
// short-reply draining, SET_IDLE STALL recovery, hub 100 ms power-on floor,
// per-port child fault isolation with Disable Slot, LS packet bounds, and
// Publish refusal not arming interrupt rings).
#include "NativeUsb2.h"
#include "PortRole.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <map>
#include <vector>

using namespace erhaiphysical;
using namespace pianousbhost;

namespace {

// ----------------------------------------------------------------- walkProtocols & portReset tests
struct ProtoHal {
  uint32_t cap[8] = {
      0x01000020u,  // CAPLENGTH=0x20, HCIVERSION=1.00
      0x02000108u,  // maxPorts=2, maxIntrs=1, maxSlots=8
      0x00000010u,  // ERST max=2
      0,
      0x00200005u,  // xecp=0x20 (offset 0x80), CSZ=1, AC64=1
      0x00000400u,  // DBOFF=0x400
      0x00000600u,  // RTSOFF=0x600
      0,
  };
  std::map<uint32_t, uint32_t> ext;
  uint32_t usbcmd = kUsbCmdRun, usbsts = 0;
  uint32_t portsc[2] = {kPortPp | kPortCcs | kPortCsc, kPortPp};
  unsigned cscBouncesLeft = 0;
  unsigned prClearsIn = 2;
  uint64_t timeMs = 0;

  uint32_t rd(uint64_t pa)
  {
    const uint32_t off = uint32_t(pa - kXhci);
    if (off < sizeof(cap))
      return cap[off / 4];
    if (off == 0x20 + kOpUsbCmd)
      return usbcmd;
    if (off == 0x20 + kOpUsbSts)
      return usbsts;
    if (off == 0x20 + kOpPortBase) {
      if ((portsc[0] & kPortPr) && prClearsIn) {
        if (--prClearsIn == 0) {
          portsc[0] &= ~kPortPr;
          portsc[0] |= kPortPed | kPortPrc | (kSpeedHigh << 10);
        }
      }
      return portsc[0];
    }
    if (off == 0x20 + kOpPortBase + kOpPortStride)
      return portsc[1];
    auto it = ext.find(off);
    return it == ext.end() ? 0u : it->second;
  }
  void wr(uint64_t pa, uint32_t v)
  {
    const uint32_t off = uint32_t(pa - kXhci);
    if (off == 0x20 + kOpPortBase) {
      assert(!(v & (kPortPed | kPortLws | kPortWpr)));
      portsc[0] &= ~(v & kPortChangeBits);
      if (v & kPortPr) {
        portsc[0] |= kPortPr;
        prClearsIn = 2;
      }
    }
  }
  void sleepMs(uint32_t ms)
  {
    timeMs += ms;
    if (cscBouncesLeft && !(portsc[0] & kPortPr) && !(portsc[0] & kPortPed)) {
      --cscBouncesLeft;
      portsc[0] |= kPortCsc;
    }
  }
  void delayUs(uint32_t) {}
};

void testWalkAndDebounce()
{
  ProtoHal h;
  // Valid USB 2 (port 1, slotType 5) + USB 3 (port 2, slotType 0).
  h.ext[0x80] = (2u << 24) | (4u << 8) | kXcapProtocol;
  h.ext[0x84] = 0x20425355u;
  h.ext[0x88] = (1u << 8) | 1u;
  h.ext[0x8c] = 5u;
  h.ext[0x90] = (3u << 24) | kXcapProtocol;
  h.ext[0x94] = 0x20425355u;
  h.ext[0x98] = (1u << 8) | 2u;
  h.ext[0x9c] = 0u;

  Xhci x = readCaps(h);
  assert(walkProtocols(x, [&](uint64_t pa) { return h.rd(pa); }));
  assert(portMajor(x, 1) == 2 && portSlotType(x, 1) == 5);
  assert(portMajor(x, 2) == 3 && portSlotType(x, 2) == 0);

  // Missing port coverage must fail.
  h.ext[0x80] = (2u << 24) | kXcapProtocol;
  Xhci bad = readCaps(h);
  assert(!walkProtocols(bad, [&](uint64_t pa) { return h.rd(pa); }));

  // Overlapping port coverage must fail.
  h.ext[0x80] = (2u << 24) | (4u << 8) | kXcapProtocol;
  h.ext[0x98] = (1u << 8) | 1u;
  bad = readCaps(h);
  assert(!walkProtocols(bad, [&](uint64_t pa) { return h.rd(pa); }));

  // Restore valid map and test CSC bounce recovery during debounce + TRSTRCY.
  h.ext[0x98] = (1u << 8) | 2u;
  x = readCaps(h);
  assert(walkProtocols(x, [&](uint64_t pa) { return h.rd(pa); }));
  h.cscBouncesLeft = 2; // two CSC bounces before 100 ms stable window
  const uint64_t t0 = h.timeMs;
  const PortResetResult r = portReset(h, x, 1);
  assert(r.ok && (r.after & kPortPed));
  // 2 bounces (50 ms) + 100 ms stable + reset poll + 10 ms TRSTRCY >= 160 ms
  assert(h.timeMs - t0 >= 160);

  // Persistent bounce beyond 1500 ms must fail cleanly.
  ProtoHal noisy;
  noisy.ext = h.ext;
  noisy.cscBouncesLeft = 100;
  const PortResetResult failRes = portReset(noisy, x, 1);
  assert(!failRes.ok && noisy.timeMs >= 1500);
}

// ----------------------------------------------------------------- Mock xHCI + USB device tree
struct MockUsbDev {
  enum class ReportFault { None, Data, ShortStatus };
  unsigned speed = kSpeedFull;
  uint8_t ep0MaxPacket = 8;
  bool isHub = false;
  uint8_t hubPorts = 0;
  uint8_t characteristics = 0;
  uint32_t hubStatus = 0;
  bool selfPowered = false, configured = false;
  bool loseLocalPowerOnClear = false;
  unsigned powerCommands = 0;
  bool refuseDisable = false;
  uint8_t hubPwrOn2PwrGood = 10; // 20 ms -> driver must enforce 100 ms floor
  bool stallSetIdle = false;
  bool stallReportProtocol = false;
  bool shortConfigReply = false;
  std::vector<uint8_t> devDesc;
  std::vector<uint8_t> cfgDesc;
  std::vector<uint8_t> reportDesc, protocols;
  ReportFault reportFault = ReportFault::None;
  uint32_t portStatus[kMaxHubPorts + 1] = {};
  unsigned portReads[kMaxHubPorts + 1] = {};
  unsigned reconnectOnClear = 0;
  MockUsbDev *children[kMaxHubPorts + 1] = {};
  std::vector<uint8_t> nextIntrReport;
  bool setIdleSeen = false;
};

static std::vector<uint8_t> makeDeviceDesc(uint8_t devClass, uint8_t ep0Packet)
{
  return {18, kDescDevice, 0x00, 0x02, devClass, 0, 0, ep0Packet,
          0x34, 0x12, 0x78, 0x56, 0x00, 0x01, 0, 0, 0, 1};
}

static std::vector<uint8_t> makeHubCfgDesc(uint8_t packet = 1)
{
  return {
      9, kDescConfig, 25, 0, 1, 1, 0, 0xe0, 0,
      9, kDescInterface, 0, 0, 1, kClassHub, 0, 0, 0,
      7, kDescEndpoint, 0x81, 0x03, packet, 0, 12,
  };
}

static std::vector<uint8_t> makeHidCfgDesc(uint8_t protocol, uint16_t maxPacket, uint8_t epAddr = 0x81,
                                           uint8_t interval = 10)
{
  return {
      9, kDescConfig, 25, 0, 1, 1, 0, 0xa0, 50,
      9, kDescInterface, 0, 0, 1, kClassHid, kSubClassBoot, protocol, 0,
      7, kDescEndpoint, epAddr, 0x03, uint8_t(maxPacket & 0xffu), uint8_t(maxPacket >> 8), interval,
  };
}

struct MockXhciHal {
  static constexpr uint64_t kBusBase = 0x20000000ull;
  static constexpr uint32_t kDmaBytes = 0x20000;

  uint32_t cap[8] = {
      0x01000020u,  // CAPLENGTH=0x20, HCIVERSION=1.00
      0x02000108u,  // maxPorts=2, maxIntrs=1, maxSlots=8
      0x00000010u,  // ERST max=2, 0 scratchpads
      0,
      0x00200005u,  // xecp=0x20 (offset 0x80), CSZ=1 (64-byte contexts), AC64=1
      0x00000400u,  // DBOFF=0x400
      0x00000600u,  // RTSOFF=0x600
      0,
  };
  uint32_t usbcmd = kUsbCmdRun, usbsts = 0;
  uint32_t portsc[2] = {kPortPp | kPortCcs | kPortCsc, kPortPp};
  uint64_t dcbaap = 0, crcr = 0, erstba = 0, erdp = 0;
  uint32_t cmdDeqOff = 0;
  bool cmdCcs = true;
  uint32_t evtBaseOff = 0, evtSize = 0, evtEnq = 0;
  bool evtPcs = true;
  std::vector<uint8_t> mem;
  uint64_t timeMs = 0;

  MockUsbDev *rootDev = nullptr;

  struct SlotState {
    bool enabled = false;
    bool ep0Halted = false;
    uint32_t ep0DeqOff = 0;
    bool ep0Ccs = true;
    uint32_t intrDeqOff[32] = {};
    bool intrCcs[32] = {};
    MockUsbDev *dev = nullptr;
    uint32_t outCtxOff = 0;
  };
  SlotState slots[kNativeSlots + 1] = {};

  // Observability assertions.
  unsigned evaluateCtxChecks = 0;
  unsigned disableSlotCalls = 0;
  unsigned resetEpCalls = 0;
  unsigned setTrDeqCalls = 0;
  unsigned ctrlTdsChecked = 0;
  unsigned ctrlRingWraps = 0;
  unsigned intrDoorbells = 0;
  unsigned interruptOnPortRead = 0, interruptOnDisable = 0;
  bool *supplyAtDebounce = nullptr;
  unsigned rootDebounceSamples = 0, reconnectRootOnSample = 0;
  MockUsbDev *loseLocalPowerAtDebounce = nullptr;
  unsigned doorbellsWithoutSupply = 0;
  uint64_t hubPowerSleepMs = 0;
  bool expectingHubPowerSleep = false;

  // Cycle-bit giveback tracking on control rings.
  struct PendingGiveback {
    bool active = false;
    uint32_t setupOff = 0;
    bool wantCycle = false;
    unsigned laterWrites = 0;
    bool flipped = false;
  };
  PendingGiveback giveback[kNativeSlots + 1] = {};

  MockXhciHal() : mem(kDmaBytes, 0) {}

  uint32_t memRd(uint32_t off)
  {
    assert(off + 4 <= mem.size());
    uint32_t v = 0;
    memcpy(&v, mem.data() + off, 4);
    return v;
  }
  void memWr(uint32_t off, uint32_t v)
  {
    assert(off + 4 <= mem.size());
    memcpy(mem.data() + off, &v, 4);
    // Track control-ring TRB writes to verify cycle-bit giveback ordering.
    for (unsigned s = 1; s <= kNativeSlots; ++s) {
      if (!slots[s].enabled || !slots[s].outCtxOff)
        continue;
      const uint32_t ringStart = slots[s].outCtxOff + kSlotControlRingOff;
      if (off < ringStart || off >= ringStart + kSlotRingBytes || (off & 15) != 12)
        continue;
      const uint32_t trbOff = off - 12;
      const unsigned trbTypeVal = trbType(v);
      const bool c = (v & kTrbCycle) != 0;
      auto &gb = giveback[s];
      if (trbTypeVal == kTrbSetup) {
        if (!gb.active) {
          // If ep0DeqOff sits on the Toggle-Cycle Link TRB, the hardware CCS at slot 0 will be !ep0Ccs.
          const uint32_t linkOff = ringStart + kSlotRingDataTrbs * 16;
          const bool effectiveCcs = slots[s].ep0DeqOff == linkOff ? !slots[s].ep0Ccs : slots[s].ep0Ccs;
          assert(c != effectiveCcs);
          gb = {true, trbOff, effectiveCcs, 0, false};
        } else {
          // Second write flips Setup's cycle bit AFTER Data/Status were written.
          assert(trbOff == gb.setupOff && c == gb.wantCycle && gb.laterWrites >= 1);
          gb.flipped = true;
        }
      } else if (gb.active && !gb.flipped) {
        assert(trbTypeVal == kTrbData || trbTypeVal == kTrbStatus || trbTypeVal == kTrbLink);
        if (trbTypeVal == kTrbData) {
          // Data stage must have ISP set and IOC clear.
          assert((v & kTrbIsp) && !(v & kTrbIoc));
        }
        if (trbTypeVal == kTrbStatus)
          assert(v & kTrbIoc);
        ++gb.laterWrites;
      }
    }
  }
  void memBarrier() {}
  uint64_t dmaBus() const { return kBusBase; }
  void delayUs(uint32_t) {}
  void sleepMs(uint32_t ms)
  {
    timeMs += ms;
    if (reconnectRootOnSample && ms == kDebounceStepMs) {
      ++rootDebounceSamples;
      if (rootDebounceSamples == 1) portsc[0] = kPortPp | kPortCsc;
      if (rootDebounceSamples == reconnectRootOnSample) portsc[0] = kPortPp | kPortCsc | kPortCcs;
    }
    if (supplyAtDebounce && ms == kDebounceStepMs)
      *supplyAtDebounce = false;
    if (loseLocalPowerAtDebounce && ms == kDebounceStepMs) {
      loseLocalPowerAtDebounce->hubStatus |= kHubLocalPowerLost | kHubLocalPowerChange;
      loseLocalPowerAtDebounce->nextIntrReport = {1};
      loseLocalPowerAtDebounce = nullptr;
    }
    if (expectingHubPowerSleep) {
      hubPowerSleepMs += ms;
      expectingHubPowerSleep = false;
    }
  }

  uint32_t rd(uint64_t pa)
  {
    const uint32_t off = uint32_t(pa - kXhci);
    if (off < sizeof(cap))
      return cap[off / 4];
    if (off == 0x80)
      return (2u << 24) | (4u << 8) | kXcapProtocol;
    if (off == 0x84)
      return 0x20425355u;
    if (off == 0x88)
      return (1u << 8) | 1u;
    if (off == 0x8c)
      return 0u;
    if (off == 0x90)
      return (3u << 24) | kXcapProtocol;
    if (off == 0x94)
      return 0x20425355u;
    if (off == 0x98)
      return (1u << 8) | 2u;
    if (off == 0x9c)
      return 0u;
    if (off == 0x20 + kOpUsbCmd)
      return usbcmd;
    if (off == 0x20 + kOpUsbSts)
      return usbsts;
    if (off == 0x20 + kOpPortBase) {
      if (portsc[0] & kPortPr) {
        portsc[0] &= ~kPortPr;
        portsc[0] |= kPortPed | kPortPrc | (rootDev->speed << 10);
      }
      return portsc[0];
    }
    if (off == 0x20 + kOpPortBase + kOpPortStride)
      return portsc[1];
    return 0;
  }

  void pushEvent(uint64_t ptr, uint32_t cc, uint32_t residual, uint32_t type, uint32_t slot, uint32_t ep = 0)
  {
    const uint32_t at = evtBaseOff + evtEnq * 16;
    memWr(at, uint32_t(ptr));
    memWr(at + 4, uint32_t(ptr >> 32));
    memWr(at + 8, (cc << 24) | (residual & 0xffffffu));
    memWr(at + 12, (slot << 24) | (ep << 16) | trbTypeField(type) | unsigned(evtPcs));
    if (++evtEnq == evtSize) {
      evtEnq = 0;
      evtPcs = !evtPcs;
    }
  }

  MockUsbDev *resolveRoute(uint32_t route)
  {
    MockUsbDev *cur = rootDev;
    while (route && cur) {
      const unsigned p = route & 0xfu;
      route >>= 4;
      if (!p || p > cur->hubPorts)
        return nullptr;
      cur = cur->children[p];
    }
    return cur;
  }

  void handleCommandRing()
  {
    for (;;) {
      const uint32_t d0 = memRd(cmdDeqOff);
      const uint32_t d1 = memRd(cmdDeqOff + 4);
      const uint32_t d3 = memRd(cmdDeqOff + 12);
      if (((d3 & kTrbCycle) != 0) != cmdCcs)
        return;
      const uint64_t cmdPtr = kBusBase + cmdDeqOff;
      const unsigned type = trbType(d3);
      if (type == kTrbLink) {
        cmdDeqOff = uint32_t((uint64_t(d0) | uint64_t(d1) << 32) - kBusBase);
        if (d3 & kTrbToggle)
          cmdCcs = !cmdCcs;
        continue;
      }
      cmdDeqOff += 16;
      const uint64_t param = uint64_t(d0) | uint64_t(d1) << 32;
      const unsigned slot = d3 >> 24;
      const unsigned dci = (d3 >> 16) & 31u;

      if (type == kTrbEnableSlot) {
        unsigned freeSlot = 0;
        for (unsigned s = 1; s <= kNativeSlots; ++s)
          if (!slots[s].enabled) {
            freeSlot = s;
            break;
          }
        assert(freeSlot != 0);
        slots[freeSlot] = {};
        slots[freeSlot].enabled = true;
        pushEvent(cmdPtr, kCcSuccess, 0, kTrbCmdCompletion, freeSlot);
      } else if (type == kTrbDisableSlot) {
        if (interruptOnDisable) {
          handleIntrDoorbell(interruptOnDisable, 3);
          interruptOnDisable = 0;
        }
        if (rootDev->refuseDisable) {
          pushEvent(cmdPtr, 19, 0, kTrbCmdCompletion, slot); // Context State Error
          continue;
        }
        assert(slot >= 1 && slot <= kNativeSlots && slots[slot].enabled);
        slots[slot] = {};
        giveback[slot] = {};
        ++disableSlotCalls;
        pushEvent(cmdPtr, kCcSuccess, 0, kTrbCmdCompletion, slot);
      } else if (type == kTrbAddressDevice) {
        const uint32_t inOff = uint32_t(param - kBusBase);
        const uint32_t outOff = uint32_t((uint64_t(memRd(uint32_t(dcbaap - kBusBase) + 8 * slot)) |
                                          uint64_t(memRd(uint32_t(dcbaap - kBusBase) + 8 * slot + 4)) << 32) -
                                         kBusBase);
        const uint32_t route = memRd(inOff + 64) & 0xfffffu;
        MockUsbDev *dev = resolveRoute(route);
        assert(dev != nullptr);
        slots[slot].dev = dev;
        slots[slot].outCtxOff = outOff;
        // Copy Input Slot + EP0 Context to Output Device Context, setting EP State = Running (1).
        for (unsigned off = 0; off < 64; off += 4) {
          memWr(outOff + off, memRd(inOff + 64 + off));
          memWr(outOff + 64 + off, memRd(inOff + 128 + off));
        }
        memWr(outOff + 64, (memRd(outOff + 64) & ~0x7u) | 1u); // EP State = Running
        const uint64_t trDeq = uint64_t(memRd(inOff + 128 + 8)) | uint64_t(memRd(inOff + 128 + 12)) << 32;
        slots[slot].ep0DeqOff = uint32_t((trDeq & ~0xfu) - kBusBase);
        slots[slot].ep0Ccs = (trDeq & 1u) != 0;
        pushEvent(cmdPtr, kCcSuccess, 0, kTrbCmdCompletion, slot);
      } else if (type == kTrbEvaluateContext) {
        // Verify Output EP0 Context was preserved with EP State cleared and only MaxPacket updated.
        const uint32_t inOff = uint32_t(param - kBusBase);
        const uint32_t addFlags = memRd(inOff + 4);
        assert(addFlags == (1u << kDciControl));
        const uint32_t ep0In = inOff + 128;
        const uint32_t dw0 = memRd(ep0In);
        const uint32_t dw1 = memRd(ep0In + 4);
        const uint64_t deq = uint64_t(memRd(ep0In + 8)) | uint64_t(memRd(ep0In + 12)) << 32;
        const uint32_t dw4 = memRd(ep0In + 16);
        assert((dw0 & 0x7u) == 0);                       // EP State cleared
        assert(((dw1 >> 1) & 3u) == 3u);                 // CErr preserved
        assert(((dw1 >> 3) & 7u) == kEpControl);         // EP Type preserved
        assert((dw1 >> 16) == slots[slot].dev->ep0MaxPacket);
        assert((deq & ~0xfu) == kBusBase + slots[slot].outCtxOff + kSlotControlRingOff);
        assert(dw4 == kEpControlAvgTrbLen);              // Avg TRB Len preserved
        ++evaluateCtxChecks;
        pushEvent(cmdPtr, kCcSuccess, 0, kTrbCmdCompletion, slot);
      } else if (type == kTrbConfigureEndpoint) {
        const uint32_t inOff = uint32_t(param - kBusBase);
        const uint32_t addFlags = memRd(inOff + 4);
        for (unsigned d = 3; d < 32; d += 2) {
          if (!(addFlags & (1u << d)))
            continue;
          const uint32_t epIn = inOff + (1 + d) * 64;
          const uint64_t trDeq = uint64_t(memRd(epIn + 8)) | uint64_t(memRd(epIn + 12)) << 32;
          slots[slot].intrDeqOff[d] = uint32_t((trDeq & ~0xfu) - kBusBase);
          slots[slot].intrCcs[d] = (trDeq & 1u) != 0;
        }
        pushEvent(cmdPtr, kCcSuccess, 0, kTrbCmdCompletion, slot);
      } else if (type == kTrbResetEndpoint) {
        assert(dci == kDciControl && slots[slot].ep0Halted);
        slots[slot].ep0Halted = false;
        ++resetEpCalls;
        pushEvent(cmdPtr, kCcSuccess, 0, kTrbCmdCompletion, slot);
      } else if (type == kTrbSetTrDequeue) {
        assert(dci == kDciControl);
        slots[slot].ep0DeqOff = uint32_t((param & ~0xfu) - kBusBase);
        slots[slot].ep0Ccs = (param & 1u) != 0;
        ++setTrDeqCalls;
        pushEvent(cmdPtr, kCcSuccess, 0, kTrbCmdCompletion, slot);
      } else {
        assert(false && "unexpected xHCI command");
      }
    }
  }

  bool fetchTrb(uint32_t &deqOff, bool &ccs, uint32_t &trbOff, uint32_t out[4])
  {
    for (;;) {
      for (unsigned i = 0; i < 4; ++i)
        out[i] = memRd(deqOff + i * 4);
      if (((out[3] & kTrbCycle) != 0) != ccs)
        return false;
      if (trbType(out[3]) == kTrbLink) {
        const uint64_t target = uint64_t(out[0]) | uint64_t(out[1]) << 32;
        deqOff = uint32_t(target - kBusBase);
        if (out[3] & kTrbToggle)
          ccs = !ccs;
        ++ctrlRingWraps;
        continue;
      }
      trbOff = deqOff;
      deqOff += 16;
      return true;
    }
  }

  void handleControlDoorbell(unsigned slot)
  {
    auto &st = slots[slot];
    assert(st.enabled && !st.ep0Halted && st.dev);
    // Setup TRB cycle bit MUST have been flipped after Data/Status before doorbell.
    assert(giveback[slot].active && giveback[slot].flipped);
    giveback[slot] = {};
    ++ctrlTdsChecked;

    uint32_t setupTrb[4], dataTrb[4] = {}, statusTrb[4];
    uint32_t setupOff = 0, dataOff = 0, statusOff = 0;
    assert(fetchTrb(st.ep0DeqOff, st.ep0Ccs, setupOff, setupTrb));
    assert(trbType(setupTrb[3]) == kTrbSetup);
    const uint8_t bmReq = uint8_t(setupTrb[0] & 0xffu);
    const uint8_t bReq = uint8_t((setupTrb[0] >> 8) & 0xffu);
    const uint16_t wVal = uint16_t(setupTrb[0] >> 16);
    const uint16_t wIdx = uint16_t(setupTrb[1] & 0xffffu);
    const uint16_t wLen = uint16_t(setupTrb[1] >> 16);

    if (wLen) {
      assert(fetchTrb(st.ep0DeqOff, st.ep0Ccs, dataOff, dataTrb));
      assert(trbType(dataTrb[3]) == kTrbData);
      assert((dataTrb[3] & kTrbIsp) && !(dataTrb[3] & kTrbIoc));
    }
    assert(fetchTrb(st.ep0DeqOff, st.ep0Ccs, statusOff, statusTrb));
    assert(trbType(statusTrb[3]) == kTrbStatus && (statusTrb[3] & kTrbIoc));

    MockUsbDev &dev = *st.dev;
    if (bmReq == kReqClassIfaceOut && bReq == kReqHidSetProtocol) {
      dev.protocols.push_back(uint8_t(wVal));
      if (wVal == kHidReportProtocol && dev.stallReportProtocol) {
        st.ep0Halted = true;
        pushEvent(kBusBase + statusOff, kCcStall, 0, kTrbTransferEvent, slot, kDciControl);
        return;
      }
    }
    // Handle SET_IDLE STALL test.
    if (bmReq == kReqClassIfaceOut && bReq == kReqHidSetIdle) {
      dev.setIdleSeen = true;
      if (dev.stallSetIdle) {
        st.ep0Halted = true;
        pushEvent(kBusBase + statusOff, kCcStall, 0, kTrbTransferEvent, slot, kDciControl);
        return;
      }
      pushEvent(kBusBase + statusOff, kCcSuccess, 0, kTrbTransferEvent, slot, kDciControl);
      return;
    }

    if (wLen) {
      const uint32_t bufOff = uint32_t((uint64_t(dataTrb[0]) | uint64_t(dataTrb[1]) << 32) - kBusBase);
      std::vector<uint8_t> reply;
      if (bmReq == kReqDirIn && bReq == kReqGetDescriptor && (wVal >> 8) == kDescDevice) {
        reply = dev.devDesc;
      } else if (bmReq == kReqDirIn && bReq == kReqGetDescriptor && (wVal >> 8) == kDescConfig) {
        reply = dev.cfgDesc;
        if (dev.shortConfigReply && reply.size() > 4)
          reply.resize(4);
      } else if (bmReq == kReqIfaceIn && bReq == kReqGetDescriptor && wVal == (kDescHidReport << 8) &&
                 !dev.reportDesc.empty()) {
        assert(wIdx == 1);
        if (dev.reportFault != MockUsbDev::ReportFault::None) {
          const bool shortRead = dev.reportFault == MockUsbDev::ReportFault::ShortStatus;
          if (shortRead)
            pushEvent(kBusBase + dataOff, kCcShortPacket, 1, kTrbTransferEvent, slot, kDciControl);
          st.ep0Halted = true;
          constexpr unsigned transactionError = 4; // xHCI 1.2, Table 6-90
          pushEvent(kBusBase + (shortRead ? statusOff : dataOff), transactionError, 0,
                    kTrbTransferEvent, slot, kDciControl);
          return;
        }
        reply = dev.reportDesc;
      } else if (bmReq == kReqHubIn && bReq == kReqGetDescriptor && (wVal >> 8) == kDescHub) {
        reply = {9, kDescHub, dev.hubPorts, dev.characteristics, 0, dev.hubPwrOn2PwrGood, 0, 0, 0};
      } else if (bmReq == kReqDirIn && bReq == kReqGetStatus) {
        assert(!wIdx && !wVal && wLen == 2);
        reply = {uint8_t(dev.selfPowered), 0};
      } else if (bmReq == kReqHubIn && bReq == kReqGetStatus) {
        uint32_t st = dev.hubStatus;
        reply = {uint8_t(st), uint8_t(st >> 8), uint8_t(st >> 16), uint8_t(st >> 24)};
      } else if (bmReq == kReqHubPortIn && bReq == kReqGetStatus) {
        assert(wIdx >= 1 && wIdx <= dev.hubPorts);
        if (interruptOnPortRead) {
          handleIntrDoorbell(interruptOnPortRead, 3);
          interruptOnPortRead = 0;
        }
        ++dev.portReads[wIdx];
        if (dev.portStatus[wIdx] & kHubPortReset) {
          dev.portStatus[wIdx] &= ~kHubPortReset;
          dev.portStatus[wIdx] |= kHubPortEnable | kHubPortCReset;
          if (dev.children[wIdx]) {
            if (dev.children[wIdx]->speed == kSpeedHigh)
              dev.portStatus[wIdx] |= kHubPortHighSpeed;
            else if (dev.children[wIdx]->speed == kSpeedLow)
              dev.portStatus[wIdx] |= kHubPortLowSpeed;
          }
        }
        const uint32_t ps = dev.portStatus[wIdx];
        reply = {uint8_t(ps), uint8_t(ps >> 8), uint8_t(ps >> 16), uint8_t(ps >> 24)};
      } else {
        st.ep0Halted = true;
        pushEvent(kBusBase + dataOff, kCcStall, wLen, kTrbTransferEvent, slot, kDciControl);
        return;
      }
      const unsigned n = reply.size() < wLen ? unsigned(reply.size()) : wLen;
      memcpy(mem.data() + bufOff, reply.data(), n);
      if (n < wLen) {
        // Short packet on Data Stage with ISP=1, IOC=0 -> Short Packet event for Data, then Success for Status.
        pushEvent(kBusBase + dataOff, kCcShortPacket, wLen - n, kTrbTransferEvent, slot, kDciControl);
      }
      pushEvent(kBusBase + statusOff, kCcSuccess, 0, kTrbTransferEvent, slot, kDciControl);
      return;
    }

    // No-data control requests.
    if (!bmReq && bReq == kReqSetConfiguration) {
      dev.configured = wVal != 0;
    } else if (bmReq == kReqHubOut && bReq == kReqClearFeature && wVal == 0) {
      if (dev.loseLocalPowerOnClear) dev.hubStatus |= kHubLocalPowerLost;
      dev.hubStatus &= ~kHubLocalPowerChange;
    } else if (bmReq == kReqHubPortOut) {
      assert(wIdx >= 1 && wIdx <= dev.hubPorts);
      if (bReq == kReqSetFeature && wVal == kHubFeatPortPower) {
        dev.powerCommands |= 1u << wIdx;
        dev.portStatus[wIdx] |= kHubPortPower;
        if (wIdx == dev.hubPorts)
          expectingHubPowerSleep = true;
      } else if (bReq == kReqSetFeature && wVal == kHubFeatPortReset) {
        dev.portStatus[wIdx] |= kHubPortReset;
      } else if (bReq == kReqClearFeature && wVal >= kHubFeatCConnection && wVal <= kHubFeatCReset) {
        if (wVal == kHubFeatCConnection && wIdx == dev.reconnectOnClear) {
          dev.portStatus[wIdx] |= kHubPortConn; // replacement arrived while the old change was latched
          dev.reconnectOnClear = 0;
        }
        dev.portStatus[wIdx] &= ~(1u << wVal);
      }
    }
    pushEvent(kBusBase + statusOff, kCcSuccess, 0, kTrbTransferEvent, slot, kDciControl);
  }

  void handleIntrDoorbell(unsigned slot, unsigned dci)
  {
    ++intrDoorbells;
    auto &st = slots[slot];
    if (!st.dev || st.dev->nextIntrReport.empty())
      return;
    uint32_t trb[4];
    uint32_t trbOff = 0;
    if (!fetchTrb(st.intrDeqOff[dci], st.intrCcs[dci], trbOff, trb))
      return;
    const uint32_t bufOff = uint32_t((uint64_t(trb[0]) | uint64_t(trb[1]) << 32) - kBusBase);
    const unsigned want = trb[2] & 0x1ffffu;
    const unsigned n = st.dev->nextIntrReport.size() < want ? unsigned(st.dev->nextIntrReport.size()) : want;
    memcpy(mem.data() + bufOff, st.dev->nextIntrReport.data(), n);
    st.dev->nextIntrReport.clear();
    pushEvent(kBusBase + trbOff, n < want ? uint32_t(kCcShortPacket) : uint32_t(kCcSuccess), want - n,
              kTrbTransferEvent, slot, dci);
  }

  void wr(uint64_t pa, uint32_t v)
  {
    const uint32_t off = uint32_t(pa - kXhci);
    if (off == 0x20 + kOpPortBase) {
      portsc[0] &= ~(v & kPortChangeBits);
      if (v & kPortPr)
        portsc[0] |= kPortPr;
      return;
    }
    if (off == 0x600 + kRtIr0 + kIrErdp) {
      erdp = (erdp & ~0xffffffffull) | v;
      return;
    }
    if (off == 0x600 + kRtIr0 + kIrErdp + 4) {
      erdp = (erdp & 0xffffffffull) | uint64_t(v) << 32;
      return;
    }
    if (off >= 0x400 && off < 0x400 + 4 * (kNativeSlots + 1)) {
      if (supplyAtDebounce && !*supplyAtDebounce)
        ++doorbellsWithoutSupply;
      const unsigned slot = (off - 0x400) / 4;
      if (slot == 0)
        handleCommandRing();
      else if (v == kDciControl)
        handleControlDoorbell(slot);
      else
        handleIntrDoorbell(slot, v);
    }
  }
};

static bool alwaysPowered(void *) { return true; }

static unsigned gPublishCalls = 0, gInputCalls = 0, gRemoveCalls = 0;
static int gMaxPublish = 100;
static bool gRefuseRelease = false;
static std::vector<uint8_t> gLastKeyboard, gLastMouse;

static int32_t mockEndpoint(erhaiphysicalhid::Request r)
{
  if (r.operation == erhaiphysicalhid::Publish) {
    if (int(gPublishCalls) >= gMaxPublish)
      return -2;
    ++gPublishCalls;
    return 0;
  }
  if (r.operation == erhaiphysicalhid::Input) {
    ++gInputCalls;
    if (r.protocol == erhaiphysicalhid::kProtocolKeyboard)
      gLastKeyboard.assign(r.bytes, r.bytes + r.length);
    else
      gLastMouse.assign(r.bytes, r.bytes + r.length);
    return 0;
  }
  if (r.operation == erhaiphysicalhid::Remove) {
    ++gRemoveCalls;
    return gRefuseRelease ? -1 : 0;
  }
  return -1;
}

void initRings(MockXhciHal &h, Xhci &x, Rings &rings)
{
  x = readCaps(h);
  rings = {};
  rings.l = ringLayout(x, kNativeSlots);
  rings.bus = h.dmaBus();
  assert(!rings.l.error && nativeDmaBytes(rings.l) <= MockXhciHal::kDmaBytes);
  h.dcbaap = rings.bus + rings.l.dcbaa;
  h.crcr = rings.bus + rings.l.cmd;
  h.cmdDeqOff = rings.l.cmd;
  h.cmdCcs = true;
  h.evtBaseOff = rings.l.evt;
  h.evtSize = rings.l.evtTrbs;
  h.evtEnq = 0;
  h.evtPcs = true;
  // Link TRB at end of command ring (matches xhciInit).
  const uint32_t link = rings.l.cmd + (rings.l.cmdTrbs - 1) * 16;
  h.memWr(link, uint32_t(rings.bus + rings.l.cmd));
  h.memWr(link + 4, uint32_t((rings.bus + rings.l.cmd) >> 32));
  h.memWr(link + 12, trbTypeField(kTrbLink) | kTrbToggle);
}

void testHubIsolationAndProtocolFixes()
{
  MockXhciHal h;
  // Build a 4-port HS root hub with 2 broken sibling devices + 1 FS-64 keyboard + 1 LS mouse.
  MockUsbDev hub;
  hub.speed = kSpeedHigh;
  hub.ep0MaxPacket = 64;
  hub.isHub = true;
  hub.hubPorts = 4;
  hub.hubPwrOn2PwrGood = 10; // 20 ms -> must sleep >= 100 ms
  hub.devDesc = makeDeviceDesc(kClassHub, 64);
  hub.cfgDesc = makeHubCfgDesc();

  // Port 1: Oversized config descriptor (> 1024 bytes) -> isolated via Disable Slot.
  MockUsbDev oversized;
  oversized.speed = kSpeedFull;
  oversized.ep0MaxPacket = 8;
  oversized.devDesc = makeDeviceDesc(0, 8);
  oversized.cfgDesc = {9, kDescConfig, 0x00, 0x08, 1, 1, 0, 0x80, 50}; // wTotalLength = 2048

  // Port 2: Short control reply on GET_DESCRIPTOR(Config, 9) -> drains both Data+Status, isolated.
  MockUsbDev shortDev;
  shortDev.speed = kSpeedFull;
  shortDev.ep0MaxPacket = 8;
  shortDev.shortConfigReply = true;
  shortDev.devDesc = makeDeviceDesc(0, 8);
  shortDev.cfgDesc = makeHidCfgDesc(1, 8);

  // Port 3: FS boot keyboard with bMaxPacketSize0 = 64 (triggers Evaluate Context!) and STALL on SET_IDLE.
  MockUsbDev kbd;
  kbd.speed = kSpeedFull;
  kbd.ep0MaxPacket = 64;
  kbd.stallSetIdle = true;
  kbd.devDesc = makeDeviceDesc(0, 64);
  kbd.cfgDesc = makeHidCfgDesc(erhaiphysicalhid::kProtocolKeyboard, 8, 0x81, 10);
  kbd.nextIntrReport = {0x02, 0x00, 0x04, 0, 0, 0, 0, 0};

  // Port 4: LS device with 2 interfaces: iface 0 has illegal LS wMaxPacketSize=16 (>8),
  // iface 1 has valid LS boot mouse wMaxPacketSize=4.
  MockUsbDev lsMouse;
  lsMouse.speed = kSpeedLow;
  lsMouse.ep0MaxPacket = 8;
  lsMouse.devDesc = makeDeviceDesc(0, 8);
  lsMouse.cfgDesc = {
      9, kDescConfig, 41, 0, 2, 1, 0, 0xa0, 50,
      9, kDescInterface, 0, 0, 1, kClassHid, kSubClassBoot, erhaiphysicalhid::kProtocolKeyboard, 0,
      7, kDescEndpoint, 0x81, 0x03, 16, 0, 10, // illegal for Low-Speed (> 8 bytes)
      9, kDescInterface, 1, 0, 1, kClassHid, kSubClassBoot, erhaiphysicalhid::kProtocolMouse, 0,
      7, kDescEndpoint, 0x82, 0x03, 4, 0, 10,  // valid Low-Speed boot mouse
  };
  lsMouse.nextIntrReport = {0x01, 0x05, 0xfd, 0x00};

  hub.children[1] = &oversized;
  hub.children[2] = &shortDev;
  hub.children[3] = &kbd;
  hub.children[4] = &lsMouse;
  for (unsigned p = 1; p <= 4; ++p)
    hub.portStatus[p] = kHubPortConn | kHubPortCConn;
  h.rootDev = &hub;

  Xhci x;
  Rings rings;
  initRings(h, x, rings);
  gPublishCalls = gInputCalls = gRemoveCalls = 0;
  gMaxPublish = 100;
  gLastKeyboard.clear();
  gLastMouse.clear();

  NativeUsb2<MockXhciHal> ctrl;
  assert(ctrl.start(h, x, rings, MockXhciHal::kDmaBytes, alwaysPowered, mockEndpoint));

  assert(h.hubPowerSleepMs >= 100);       // 100 ms hub power-on floor
  assert(h.evaluateCtxChecks == 1);       // FS bMaxPacketSize0=64 Output-context copy
  assert(h.disableSlotCalls == 2);        // ports 1 & 2 isolated via Disable Slot
  assert(h.resetEpCalls == 1 && h.setTrDeqCalls == 1); // SET_IDLE STALL recovery
  assert(kbd.setIdleSeen);                // SET_IDLE(0, 0) sent
  assert(h.ctrlRingWraps >= 1);           // control ring wrapped with intact cycle-bit giveback
  assert(h.ctrlTdsChecked >= 20);
  // Active devices: hub + kbd + lsMouse = 3; unsupported: port1 + port2 + lsMouse iface0 = 3.
  assert(ctrl.progress.devices == 3 && ctrl.progress.hubs == 1);
  assert(ctrl.progress.keyboards == 1 && ctrl.progress.mice == 1);
  assert(ctrl.progress.unsupported == 3);
  assert(gPublishCalls == 2);

  // Poll delivers both keyboard and mouse reports.
  assert(ctrl.poll());
  assert(gInputCalls == 2);
  assert(gLastKeyboard == std::vector<uint8_t>({0x02, 0x00, 0x04, 0, 0, 0, 0, 0}));
  assert(gLastMouse == std::vector<uint8_t>({0x01, 0x05, 0xfd}));

  ctrl.closeInputs();
  assert(gRemoveCalls == 2);
}

void testPublishRefusalAndExtraTxBits()
{
  MockXhciHal h;
  MockUsbDev hub;
  hub.speed = kSpeedHigh;
  hub.ep0MaxPacket = 64;
  hub.isHub = true;
  hub.hubPorts = 3;
  hub.devDesc = makeDeviceDesc(kClassHub, 64);
  hub.cfgDesc = makeHubCfgDesc();

  // Port 1: HS keyboard with high-bandwidth extra transaction bit set (0x0808) -> rejected.
  MockUsbDev extraTx;
  extraTx.speed = kSpeedHigh;
  extraTx.ep0MaxPacket = 64;
  extraTx.devDesc = makeDeviceDesc(0, 64);
  extraTx.cfgDesc = makeHidCfgDesc(erhaiphysicalhid::kProtocolKeyboard, 0x0808, 0x81, 4);

  // Ports 2 & 3: two valid keyboards, but mockEndpoint allows only 1 Publish.
  MockUsbDev kbd1, kbd2;
  kbd1.speed = kbd2.speed = kSpeedFull;
  kbd1.ep0MaxPacket = kbd2.ep0MaxPacket = 8;
  kbd1.devDesc = kbd2.devDesc = makeDeviceDesc(0, 8);
  kbd1.cfgDesc = kbd2.cfgDesc = makeHidCfgDesc(erhaiphysicalhid::kProtocolKeyboard, 8, 0x81, 10);

  hub.children[1] = &extraTx;
  hub.children[2] = &kbd1;
  hub.children[3] = &kbd2;
  for (unsigned p = 1; p <= 3; ++p)
    hub.portStatus[p] = kHubPortConn | kHubPortCConn;
  h.rootDev = &hub;

  Xhci x;
  Rings rings;
  initRings(h, x, rings);
  gPublishCalls = gInputCalls = gRemoveCalls = 0;
  gMaxPublish = 1; // accept only the first keyboard; refuse the second

  NativeUsb2<MockXhciHal> ctrl;
  assert(ctrl.start(h, x, rings, MockXhciHal::kDmaBytes, alwaysPowered, mockEndpoint));
  assert(gPublishCalls == 1);
  // Arm the hub status endpoint and the accepted keyboard. The refused HID stays idle.
  assert(h.intrDoorbells == 2 && ctrl.progress.submitted == 1);
  // extraTx skipped its bad endpoint (+1), then had 0 inputs (+1), plus kbd2 Publish refused (+1) = 3.
  assert(ctrl.progress.unsupported == 3);
  ctrl.closeInputs();
  assert(gRemoveCalls == 1);
}

void testNoPublishedInput(bool behindHub)
{
  MockXhciHal h;
  MockUsbDev keyboard, hub;
  keyboard.speed = kSpeedFull;
  keyboard.ep0MaxPacket = 8;
  keyboard.devDesc = makeDeviceDesc(0, 8);
  keyboard.cfgDesc = makeHidCfgDesc(erhaiphysicalhid::kProtocolKeyboard, 8, 0x81, 10);
  h.rootDev = &keyboard;
  if (behindHub) {
    hub.speed = kSpeedHigh;
    hub.isHub = true;
    hub.hubPorts = 1;
    hub.devDesc = makeDeviceDesc(kClassHub, 64);
    hub.cfgDesc = makeHubCfgDesc();
    hub.children[1] = &keyboard;
    hub.portStatus[1] = kHubPortConn | kHubPortCConn;
    h.rootDev = &hub;
  }
  Xhci x;
  Rings rings;
  initRings(h, x, rings);
  gPublishCalls = gInputCalls = gRemoveCalls = 0;
  gMaxPublish = 0;
  NativeUsb2<MockXhciHal> ctrl;
  assert(!ctrl.start(h, x, rings, MockXhciHal::kDmaBytes, alwaysPowered, mockEndpoint));
  assert(ctrl.progress.fault == UsbProgress::InputUnavailable);
  assert(ctrl.progress.keyboards == 1 && !gPublishCalls && !ctrl.progress.submitted);
  assert(h.intrDoorbells == (behindHub ? 1u : 0u));
  ctrl.closeInputs();
  assert(!gRemoveCalls);
}

void testHubChanges(bool loseLocalPower)
{
  MockXhciHal h;
  MockUsbDev hub, keyboard, mouse;
  hub.isHub = true;
  hub.speed = kSpeedHigh;
  hub.hubPorts = 8;
  hub.ep0MaxPacket = 64;
  hub.devDesc = makeDeviceDesc(kClassHub, 64);
  hub.cfgDesc = makeHubCfgDesc(2);
  keyboard.devDesc = makeDeviceDesc(0, 8);
  keyboard.cfgDesc = makeHidCfgDesc(erhaiphysicalhid::kProtocolKeyboard, 8);
  mouse.devDesc = makeDeviceDesc(0, 8);
  mouse.cfgDesc = makeHidCfgDesc(erhaiphysicalhid::kProtocolMouse, 8, 0x81, 1);
  h.rootDev = &hub;
  Xhci x;
  Rings rings;
  initRings(h, x, rings);
  rings.l.slots = 2; // the hub and one receiver
  gPublishCalls = gRemoveCalls = gInputCalls = 0;
  gMaxPublish = 10;
  NativeUsb2<MockXhciHal> ctrl;
  assert(ctrl.start(h, x, rings, MockXhciHal::kDmaBytes, alwaysPowered, mockEndpoint));
  assert(ctrl.pollPeriodMs(1000) == 256 && ctrl.pollPeriodMs(100) == 100);
  const auto change = [&](std::initializer_list<uint8_t> bits) {
    hub.nextIntrReport = bits;
    h.handleIntrDoorbell(1, 3);
    assert(ctrl.poll());
  };

  hub.children[8] = &keyboard;
  hub.portStatus[8] = kHubPortPower | kHubPortConn | kHubPortCConn;
  change({0, 1});
  assert(gPublishCalls == 1 && ctrl.progress.keyboards == 1);
  assert(ctrl.pollPeriodMs(1000) == 8);
  const unsigned reads = hub.portReads[8];
  hub.hubStatus = kHubLocalPowerChange;
  change({1}); // a short bitmap must not reuse the previous high byte
  assert(!hub.hubStatus && hub.portReads[8] == reads && !gRemoveCalls);

  // A sibling can finish an interrupt transfer while EP0 is reading port 1.
  keyboard.nextIntrReport = {0, 0, 4, 0, 0, 0, 0, 0};
  h.interruptOnPortRead = 2;
  change({2});
  assert(gInputCalls == 1 && gLastKeyboard[2] == 4 && !h.interruptOnPortRead);

  hub.children[8] = &mouse;
  hub.portStatus[8] = kHubPortPower | kHubPortCConn;
  hub.reconnectOnClear = 8;
  // A completion already on its way from the removed keyboard must end here.
  keyboard.nextIntrReport = {0, 0, 5, 0, 0, 0, 0, 0};
  h.interruptOnDisable = 2;
  change({0, 1});
  assert(gRemoveCalls == 1 && gPublishCalls == 2 && ctrl.progress.mice == 1);
  assert(ctrl.pollPeriodMs(1000) == 1);
  assert(!ctrl.progress.keyboards && !hub.reconnectOnClear && !h.interruptOnDisable && gInputCalls == 1);

  // The lower-numbered port connects in the same report that frees the only slot.
  hub.children[1] = &keyboard;
  hub.portStatus[1] = kHubPortPower | kHubPortConn | kHubPortCConn;
  hub.children[8] = nullptr;
  hub.portStatus[8] = kHubPortPower | kHubPortCConn;
  gRefuseRelease = true;
  change({2, 1});
  assert(gRemoveCalls == 2 && gPublishCalls == 3 && ctrl.progress.keyboards == 1);
  assert(!ctrl.progress.mice && ctrl.progress.devices == 2);
  // Only the keyboard and hub need polling while macOS retries the mouse release.
  assert(ctrl.poll() && ctrl.pollPeriodMs(1000) == 8);
  gRefuseRelease = false;
  assert(ctrl.poll() && ctrl.pollPeriodMs(1000) == 8);
  const unsigned power = hub.powerCommands;
  if (loseLocalPower) {
    hub.hubStatus = kHubLocalPowerChange;
    hub.loseLocalPowerOnClear = true;
    hub.nextIntrReport = {1};
  } else {
    hub.portStatus[1] |= kHubPortCOc; // these ports share an overload detector
    hub.nextIntrReport = {2};
  }
  h.handleIntrDoorbell(1, 3);
  assert(!ctrl.poll() && ctrl.progress.fault == UsbProgress::HubFailed && hub.powerCommands == power);
  ctrl.closeInputs();
  assert(gRemoveCalls == 3);
}

void testSupplyLostDuringHotplug()
{
  MockXhciHal h;
  MockUsbDev hub, keyboard;
  hub.speed = kSpeedHigh;
  hub.isHub = true;
  hub.hubPorts = 1;
  hub.devDesc = makeDeviceDesc(kClassHub, 64);
  hub.cfgDesc = makeHubCfgDesc();
  keyboard.devDesc = makeDeviceDesc(0, 8);
  keyboard.cfgDesc = makeHidCfgDesc(erhaiphysicalhid::kProtocolKeyboard, 8);
  h.rootDev = &hub;
  Xhci x;
  Rings rings;
  initRings(h, x, rings);
  NativeUsb2<MockXhciHal> ctrl;
  static bool supplied;
  static PianoUsbcObservation observed;
  static ControllerLoan loan;
  observed.version = PIANO_USBC_OBSERVATION_VERSION;
  observed.valid = observed.owned = observed.ready = 1;
  observed.generation = 3;
  observed.connector = 1;
  observed.status_bytes = 9;
  observed.ucsi_version = 0x110;
  observed.expires_ms = 15000;
  const uint32_t provider = (1u << 19) | (1u << 20) | (2u << 29);
  for (unsigned i = 0; i < 4; ++i) observed.status[i] = uint8_t(provider >> (8 * i));
  assert(loan.begin(100, 0, false, observed.generation, 4));
  supplied = true;
  const auto attached = [](void *) { return samePoweredHost(loan, observed, 100, supplied, 4); };
  assert(ctrl.start(h, x, rings, MockXhciHal::kDmaBytes, attached, mockEndpoint));
  loan.started();
  gPublishCalls = gInputCalls = 0;
  h.supplyAtDebounce = &supplied;
  hub.children[1] = &keyboard;
  hub.portStatus[1] = kHubPortPower | kHubPortConn | kHubPortCConn;
  hub.nextIntrReport = {2};
  h.handleIntrDoorbell(1, 3);
  assert(!ctrl.poll() && ctrl.progress.fault == UsbProgress::SourceWithdrawn);
  assert(!h.doorbellsWithoutSupply && !gPublishCalls && !gInputCalls);
  assert(h.memRd(rings.l.dcbaa + 8)); // the host still owns the hub's DMA until it stops
  assert(loan.returning());
  loan.returned(true, true, true, LoanEnd::relay);
  assert(!loan.latched && !loan.hostAllowed(true, supplied, observed.generation));
  // A powered dock can take over the supply on the same connection.
  supplied = true;
  observed.status[2] &= ~uint8_t(1u << 4);
  assert(loan.begin(200, 0, false, observed.generation, 4) && attached(nullptr));
}

// Layout reported by the two receivers on Windows: ID 2, sixteen button bits,
// signed relative X/Y, Wheel and AC Pan. Include a separate consumer report
// on the same endpoint, as on the receivers. All input packets here are synthetic.
std::vector<uint8_t> receiverDescriptor(uint8_t axisWidth = 16)
{
  return {
      0x05,1, 0x09,2, 0xa1,1, 0x09,1, 0xa1,0, 0x85,2,                // Mouse/Pointer, ID 2
      0x05,9, 0x19,1, 0x29,16, 0x15,0, 0x25,1, 0x75,1, 0x95,16, 0x81,2,
      0x05,1, 0x09,0x30, 0x09,0x31, 0x16,1,uint8_t(axisWidth == 12 ? 0xf8 : 0x80),
      0x26,0xff,uint8_t(axisWidth == 12 ? 0x07 : 0x7f),
      0x75,axisWidth, 0x95,2, 0x81,6,                                 // relative X and Y
      0x09,0x38, 0x15,0x81, 0x25,0x7f, 0x75,8, 0x95,1, 0x81,6,        // Wheel
      0x05,0x0c, 0x0a,0x38,2, 0x81,6, 0xc0, 0xc0,                   // AC Pan
      0x05,0x0c, 0x09,1, 0xa1,1, 0x85,3, 0x09,0xe9, 0x75,8, 0x95,1, 0x81,2, 0xc0,
  };
}

void testMouseLayout()
{
  auto parse = [](const std::vector<uint8_t> &d, unsigned packet = 32) {
    return MouseReport::parse(d.size(), packet, [&](unsigned i) { return d.at(i); });
  };
  auto d = receiverDescriptor(12);
  const auto packed = parse(d);
  const uint8_t report[] = {2, 2, 0x80, 0x54, 0xd4, 0xff, 0xff, 1};
  uint8_t out[erhaiphysicalhid::kPointerBytes] = {};
  const uint8_t expected[] = {2, 0x54, 4, 0xfd, 0xff, 0xff, 1};
  assert(packed.bytes == sizeof(report) && packed.decode(report, sizeof(report), out) == MouseReport::Input::Complete);
  assert(!memcmp(expected, out, sizeof(out)));
  assert(packed.decode(report, sizeof(report) - 1, out) == MouseReport::Input::Short);
  const uint8_t consumer[] = {3, 1};
  assert(packed.decode(consumer, sizeof(consumer), out) == MouseReport::Input::Other);
  assert(!parse(d, sizeof(report) - 1).bytes);
  d.pop_back(); // unclosed consumer collection
  assert(!parse(d).bytes);
  d = receiverDescriptor();
  d.insert(d.begin(), 0xb4); // global POP without a PUSH
  assert(!parse(d).bytes);
  d = receiverDescriptor();
  d[d.size() - 4] = 31; // consumer data plus its ID fits exactly
  assert(parse(d).bytes);
  d[d.size() - 4] = 32;
  assert(!parse(d).bytes);
  const std::vector<uint8_t> wheel = {0x09,0x38, 0x15,0x81, 0x25,0x7f, 0x75,8, 0x95,1, 0x81,6};
  d = receiverDescriptor();
  auto at = std::search(d.begin(), d.end(), wheel.begin(), wheel.end());
  assert(at != d.end());
  at[11] = 0x46; // a Null State is not a wheel delta
  assert(!parse(d).bytes);
  at[10] = 0x82;
  at[11] = 6;
  d.insert(at + 12, 1); // bit 8: Buffered Bytes
  assert(!parse(d).bytes);
  d = receiverDescriptor();
  at = std::search(d.begin(), d.end(), wheel.begin(), wheel.end());
  d.insert(at + 2, {0x06, 0, 0xff}); // short usage followed by another page
  assert(!parse(d).bytes);
  d = receiverDescriptor();
  d[9] = 0x80; // vendor-defined collection inside Mouse
  assert(!parse(d).bytes);
  d = receiverDescriptor();
  d.insert(d.begin() + 6, {0x06, 0, 0xff}); // Physical child with a vendor-defined usage
  assert(!parse(d).bytes);
  d = receiverDescriptor();
  at = std::search(d.begin(), d.end(), wheel.begin(), wheel.end());
  at[9] = 2; // last usage implicitly repeats across both Wheel fields
  assert(!parse(d).bytes);
  d.insert(at, {0x09, 0x38}); // same repeated usage, this time explicit
  assert(!parse(d).bytes);
  d = receiverDescriptor();
  const std::vector<uint8_t> buttons = {0x05,9, 0x19,1, 0x29,16, 0x15,0, 0x25,1, 0x75,1, 0x95,16, 0x81,2};
  at = std::search(d.begin(), d.end(), buttons.begin(), buttons.end());
  assert(at != d.end());
  at = d.erase(at, at + buttons.size());
  d.insert(at, {0x05,9, 0x09,1, 0x15,0, 0x25,1, 0x75,1, 0x95,1, 0x81,2, // variable left
                0x09,0, 0x09,2, 0x09,3, 0x25,2, 0x75,2, 0x81,0});       // array selects right or middle
  assert(!parse(d).bytes);
}

MockUsbDev receiverMouse()
{
  MockUsbDev mouse;
  mouse.devDesc = makeDeviceDesc(0, mouse.ep0MaxPacket);
  mouse.reportDesc = receiverDescriptor();
  mouse.cfgDesc = {
      9, kDescConfig, 34, 0, 1, 1, 0, 0xa0, 50,
      9, kDescInterface, 1, 0, 1, kClassHid, kSubClassBoot, erhaiphysicalhid::kProtocolMouse, 0,
      9, kDescHid, 0x11, 1, 0, 1, kDescHidReport, uint8_t(mouse.reportDesc.size()), 0,
      7, kDescEndpoint, 0x82, 3, 32, 0, 1,
  };
  return mouse;
}

void testMouseProtocol()
{
  enum class Mode { Report, DescriptorStall, ShortDescriptor, ProtocolStall };
  for (auto mode : {Mode::Report, Mode::DescriptorStall, Mode::ShortDescriptor, Mode::ProtocolStall}) {
    MockXhciHal h;
    auto mouse = receiverMouse();
    if (mode == Mode::DescriptorStall) mouse.reportDesc.clear();
    if (mode == Mode::ShortDescriptor) ++mouse.cfgDesc[25]; // valid whole descriptor, shorter than wDescriptorLength
    mouse.stallReportProtocol = mode == Mode::ProtocolStall;
    mouse.nextIntrReport = mode == Mode::Report ? std::vector<uint8_t>{3, 1} :
                                                  std::vector<uint8_t>{1, 3, 0xfd, 0xff};
    h.rootDev = &mouse;
    Xhci x;
    Rings rings;
    initRings(h, x, rings);
    gPublishCalls = gInputCalls = 0;
    gMaxPublish = 1;
    NativeUsb2<MockXhciHal> ctrl;
    assert(ctrl.start(h, x, rings, MockXhciHal::kDmaBytes, alwaysPowered, mockEndpoint));
    assert(gPublishCalls == 1 && ctrl.poll());
    const unsigned stalls = mode == Mode::DescriptorStall || mode == Mode::ProtocolStall;
    assert(h.resetEpCalls == stalls && h.setTrDeqCalls == stalls);
    if (mode == Mode::Report) {
      assert(mouse.protocols == std::vector<uint8_t>{1} && gInputCalls == 0 && !ctrl.progress.shortReports);
      mouse.nextIntrReport = {2, 1}; // truncated pointer: ignore and rearm
      h.handleIntrDoorbell(1, 5);
      assert(ctrl.poll() && gInputCalls == 0 && ctrl.progress.shortReports == 1);
      mouse.nextIntrReport = {2, 3, 0x80, 0x57, 1, 0xf0, 0xfd, 0xff, 1};
      h.handleIntrDoorbell(1, 5);
      assert(ctrl.poll() && gInputCalls == 1);
      assert(gLastMouse == std::vector<uint8_t>({3, 0x57, 1, 0xf0, 0xfd, 0xff, 1}));
    } else {
      const std::vector<uint8_t> wanted = mode == Mode::ProtocolStall ? std::vector<uint8_t>{1, 0} :
                                                                        std::vector<uint8_t>{0};
      assert(mouse.protocols == wanted && gInputCalls == 1);
      assert(gLastMouse == std::vector<uint8_t>({1, 3, 0xfd})); // Boot defines no scroll byte.
    }
    ctrl.closeInputs();
  }
}

void testReportTransferIsolation()
{
  for (auto fault : {MockUsbDev::ReportFault::Data, MockUsbDev::ReportFault::ShortStatus}) {
    MockXhciHal h;
    MockUsbDev hub, keyboard;
    auto mouse = receiverMouse();
    mouse.reportFault = fault;
    hub.isHub = true;
    hub.speed = kSpeedHigh;
    hub.hubPorts = 2;
    hub.ep0MaxPacket = 64;
    hub.devDesc = makeDeviceDesc(kClassHub, 64);
    hub.cfgDesc = makeHubCfgDesc();
    keyboard.devDesc = makeDeviceDesc(0, 8);
    keyboard.cfgDesc = makeHidCfgDesc(erhaiphysicalhid::kProtocolKeyboard, 8);
    keyboard.nextIntrReport = {0, 0, 4, 0, 0, 0, 0, 0};
    hub.children[1] = &mouse;
    hub.children[2] = &keyboard;
    hub.portStatus[1] = hub.portStatus[2] = kHubPortConn | kHubPortCConn;
    h.rootDev = &hub;
    Xhci x;
    Rings rings;
    initRings(h, x, rings);
    gPublishCalls = gInputCalls = 0;
    gMaxPublish = 1;
    NativeUsb2<MockXhciHal> ctrl;
    assert(ctrl.start(h, x, rings, MockXhciHal::kDmaBytes, alwaysPowered, mockEndpoint));
    assert(mouse.protocols.empty() && h.disableSlotCalls == 1 && ctrl.progress.unsupported == 1);
    assert(ctrl.poll() && gPublishCalls == 1 && gInputCalls == 1 && gLastKeyboard[2] == 4);
    ctrl.closeInputs();
  }
}

void testLateRoot()
{
  enum class Supply { Present, LostBeforeConnect, LostDuringReset, Overcurrent };
  for (Supply supply : {Supply::Present, Supply::LostBeforeConnect, Supply::LostDuringReset, Supply::Overcurrent}) {
    MockXhciHal h;
    MockUsbDev keyboard;
    keyboard.devDesc = makeDeviceDesc(0, 8);
    keyboard.cfgDesc = makeHidCfgDesc(erhaiphysicalhid::kProtocolKeyboard, 8);
    h.rootDev = &keyboard;
    h.portsc[0] = kPortPp;
    Xhci x;
    Rings rings;
    initRings(h, x, rings);
    static bool powered;
    powered = true;
    NativeUsb2<MockXhciHal> ctrl;
    gPublishCalls = 0;
    assert(ctrl.start(h, x, rings, MockXhciHal::kDmaBytes, [](void *) { return powered; }, mockEndpoint));
    assert(!h.timeMs && !ctrl.progress.root && !gPublishCalls);
    h.portsc[0] |= kPortCcs | kPortCsc;
    h.reconnectRootOnSample = kDebounceTimeoutMs / kDebounceStepMs + 1;
    assert(ctrl.poll() && !ctrl.progress.root && !h.ctrlTdsChecked);
    h.reconnectRootOnSample = 0;
    h.timeMs += 1500; // the old one-second wait has already expired
    assert(ctrl.poll() && !gPublishCalls && !h.ctrlTdsChecked);
    if (supply == Supply::Overcurrent) h.portsc[0] |= kPortOca;
    else h.portsc[0] |= kPortCcs | kPortCsc;
    if (supply == Supply::LostBeforeConnect) powered = false;
    if (supply == Supply::LostDuringReset) h.supplyAtDebounce = &powered;
    if (supply == Supply::Present) {
      assert(ctrl.poll() && gPublishCalls == 1 && ctrl.progress.keyboards == 1);
    } else if (supply == Supply::Overcurrent) {
      assert(!ctrl.poll() && ctrl.progress.fault == UsbProgress::RootResetFailed && !h.ctrlTdsChecked);
    } else {
      assert(!ctrl.poll() && ctrl.progress.fault == UsbProgress::SourceWithdrawn && !gPublishCalls);
    }
    ctrl.closeInputs();
  }
}

void testDockPowerAndData()
{
  enum class Power { BusOnly, DualOnBus, DualOnLocal };
  for (Power supply : {Power::BusOnly, Power::DualOnBus, Power::DualOnLocal}) {
    for (bool bounce : {false, true}) {
      MockXhciHal h;
      MockUsbDev hub, keyboard, mouse;
      hub.speed = kSpeedHigh;
      hub.ep0MaxPacket = 64;
      hub.isHub = true;
      hub.hubPorts = 2;
      hub.devDesc = makeDeviceDesc(kClassHub, 64);
      hub.cfgDesc = makeHubCfgDesc();
      hub.cfgDesc[7] = supply == Power::BusOnly ? 0x80 : 0xc0;
      hub.cfgDesc[8] = 50;
      hub.selfPowered = supply == Power::DualOnLocal;
      hub.hubStatus = hub.selfPowered ? 0 : kHubLocalPowerLost;
      keyboard.devDesc = mouse.devDesc = makeDeviceDesc(0, 8);
      keyboard.cfgDesc = makeHidCfgDesc(erhaiphysicalhid::kProtocolKeyboard, 8);
      mouse.cfgDesc = makeHidCfgDesc(erhaiphysicalhid::kProtocolMouse, 8);
      hub.children[1] = &keyboard;
      hub.children[2] = &mouse;
      hub.portStatus[1] = hub.portStatus[2] = kHubPortPower | kHubPortConn;
      h.rootDev = &hub;
      h.reconnectRootOnSample = bounce ? 2 : 0;
      Xhci x;
      Rings rings;
      initRings(h, x, rings);
      NativeUsb2<MockXhciHal> ctrl;
      gMaxPublish = 2;
      gPublishCalls = 0;
      assert(ctrl.start(h, x, rings, MockXhciHal::kDmaBytes, alwaysPowered, mockEndpoint));
      assert(keyboard.configured && mouse.configured && gPublishCalls == 2);
      assert(ctrl.progress.keyboards == 1 && ctrl.progress.mice == 1);
      ctrl.closeInputs();

      // A receiver needing 200 mA can use a locally powered port. A port
      // on a bus-powered hub can offer one USB 2 unit load (100 mA).
      h = MockXhciHal{};
      h.rootDev = &hub;
      initRings(h, x, rings);
      keyboard.configured = mouse.configured = false;
      mouse.cfgDesc[8] = 100;
      gPublishCalls = 0;
      assert(ctrl.start(h, x, rings, MockXhciHal::kDmaBytes, alwaysPowered, mockEndpoint));
      assert(keyboard.configured && mouse.configured == hub.selfPowered);
      assert(gPublishCalls == (hub.selfPowered ? 2u : 1u));
      ctrl.closeInputs();
    }
  }
}

void testHubPowerFaults()
{
  for (uint32_t flag : {kHubPortOc, kHubPortCOc}) {
    for (bool independent : {false, true}) {
      MockXhciHal h;
      MockUsbDev hub;
      hub.speed = kSpeedHigh;
      hub.ep0MaxPacket = 64;
      hub.isHub = true;
      hub.hubPorts = 2;
      hub.characteristics = independent ? kHubIndividualPower | kHubIndividualOvercurrent : 0;
      hub.portStatus[2] = flag;
      hub.devDesc = makeDeviceDesc(kClassHub, 64);
      hub.cfgDesc = makeHubCfgDesc();
      h.rootDev = &hub;
      Xhci x;
      Rings rings;
      initRings(h, x, rings);
      NativeUsb2<MockXhciHal> ctrl;
      assert(ctrl.start(h, x, rings, MockXhciHal::kDmaBytes, alwaysPowered, mockEndpoint) == independent);
      assert(hub.powerCommands == (independent ? 1u << 1 : 0));
    }
  }
  enum class Loss { BeforePortPower, PortAlreadyPowered, DuringChildReset };
  for (Loss loss : {Loss::BeforePortPower, Loss::PortAlreadyPowered, Loss::DuringChildReset}) {
    MockXhciHal h;
    MockUsbDev hub, keyboard;
    hub.speed = kSpeedHigh;
    hub.ep0MaxPacket = 64;
    hub.isHub = true;
    hub.hubPorts = 1;
    hub.devDesc = makeDeviceDesc(kClassHub, 64);
    hub.cfgDesc = makeHubCfgDesc();
    hub.children[1] = &keyboard;
    keyboard.devDesc = makeDeviceDesc(0, 8);
    keyboard.cfgDesc = makeHidCfgDesc(erhaiphysicalhid::kProtocolKeyboard, 8);
    hub.portStatus[1] = kHubPortConn | (loss == Loss::BeforePortPower ? 0 : kHubPortPower);
    if (loss == Loss::DuringChildReset) h.loseLocalPowerAtDebounce = &hub;
    else hub.hubStatus = kHubLocalPowerLost;
    // The controller and root port are already running. Only the child's debounce can drop hub power.
    h.portsc[0] = kPortPp | kPortCcs | kPortPed | (kSpeedHigh << 10);
    h.rootDev = &hub;
    Xhci x;
    Rings rings;
    initRings(h, x, rings);
    NativeUsb2<MockXhciHal> ctrl;
    gPublishCalls = 0;
    assert(!ctrl.start(h, x, rings, MockXhciHal::kDmaBytes, alwaysPowered, mockEndpoint));
    assert(ctrl.progress.fault == UsbProgress::HubFailed && !gPublishCalls && !hub.powerCommands);
    assert(!h.loseLocalPowerAtDebounce);
  }
  for (uint32_t flag : {2u, 2u << 16}) {
    MockXhciHal h;
    MockUsbDev hub;
    hub.speed = kSpeedHigh;
    hub.ep0MaxPacket = 64;
    hub.isHub = true;
    hub.hubPorts = 2;
    hub.hubStatus = flag;
    hub.refuseDisable = true;
    hub.devDesc = makeDeviceDesc(kClassHub, 64);
    hub.cfgDesc = makeHubCfgDesc();
    h.rootDev = &hub;
    Xhci x;
    Rings rings;
    initRings(h, x, rings);
    NativeUsb2<MockXhciHal> ctrl;
    assert(!ctrl.start(h, x, rings, MockXhciHal::kDmaBytes, alwaysPowered, mockEndpoint));
    assert(!hub.powerCommands && ctrl.progress.fault == UsbProgress::CommandFailed);
    assert(h.memRd(rings.l.dcbaa + 8) != 0); // the controller refused to release slot 1
  }
}
} // namespace

int main()
{
  testWalkAndDebounce();
  testHubIsolationAndProtocolFixes();
  testDockPowerAndData();
  testHubPowerFaults();
  testLateRoot();
  testPublishRefusalAndExtraTxBits();
  testNoPublishedInput(false);
  testNoPublishedInput(true);
  testHubChanges(false);
  testHubChanges(true);
  testSupplyLostDuringHotplug();
  testMouseLayout();
  testMouseProtocol();
  testReportTransferIsolation();
  puts("PASS hub changes: receiver replacement, deferred ports, service intervals and power loss during debounce");
  puts("PASS dock startup: data reconnect, USB-powered receivers and per-port power limits");
  puts("PASS numbered receiver reports, packed axes, wheel/pan, unrelated IDs and Boot protocol recovery");
  puts("PASS native-usb2: protocols, debounce/TRSTRCY, Evaluate Context, cycle giveback, ISP/short, SET_IDLE STALL, hub isolation, Publish gate");
  return 0;
}
