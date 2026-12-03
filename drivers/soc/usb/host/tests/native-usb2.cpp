// SPDX-License-Identifier: BSD-2-Clause-Patent
// Unit tests for walkProtocols(), portReset() debounce/TRSTRCY, and NativeUsb2
// xHCI/USB 2.0/HID 1.11 protocol behavior (Evaluate Context output-copy,
// control TD cycle-bit giveback across Link wrap, Data-stage ISP without IOC,
// short-reply draining, SET_IDLE STALL recovery, hub 100 ms power-on floor,
// per-port child fault isolation with Disable Slot, LS packet bounds, and
// Publish refusal not arming interrupt rings).
#include "NativeUsb2.h"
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
  unsigned speed = kSpeedFull;
  uint8_t ep0MaxPacket = 8;
  bool isHub = false;
  uint8_t hubPorts = 0;
  uint8_t hubPwrOn2PwrGood = 10; // 20 ms -> driver must enforce 100 ms floor
  bool stallSetIdle = false;
  bool shortConfigReply = false;
  std::vector<uint8_t> devDesc;
  std::vector<uint8_t> cfgDesc;
  uint32_t portStatus[8] = {};
  MockUsbDev *children[8] = {};
  std::vector<uint8_t> nextIntrReport;
  bool setIdleSeen = false;
};

static std::vector<uint8_t> makeDeviceDesc(uint8_t devClass, uint8_t ep0Packet)
{
  return {18, kDescDevice, 0x00, 0x02, devClass, 0, 0, ep0Packet,
          0x34, 0x12, 0x78, 0x56, 0x00, 0x01, 0, 0, 0, 1};
}

static std::vector<uint8_t> makeHubCfgDesc()
{
  return {
      9, kDescConfig, 25, 0, 1, 1, 0, 0xe0, 0,
      9, kDescInterface, 0, 0, 1, kClassHub, 0, 0, 0,
      7, kDescEndpoint, 0x81, 0x03, 1, 0, 12,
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
          // P1-1: Data stage must have ISP set and IOC clear!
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
      if (!p || p > 7)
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
        // P0-1: Verify Output EP0 Context was preserved with EP State cleared and only MaxPacket updated!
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
    // P0-2: Setup TRB cycle bit MUST have been flipped after Data/Status before doorbell!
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
      } else if (bmReq == kReqHubGetDesc && bReq == kReqGetDescriptor && (wVal >> 8) == kDescHub) {
        reply = {9, kDescHub, dev.hubPorts, 0, 0, dev.hubPwrOn2PwrGood, 0, 0, 0};
      } else if (bmReq == kReqHubPortIn && bReq == kReqGetStatus) {
        assert(wIdx >= 1 && wIdx <= dev.hubPorts);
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
        // Short packet on Data Stage with ISP=1, IOC=0 -> Short Packet event for Data, then Success for Status!
        pushEvent(kBusBase + dataOff, kCcShortPacket, wLen - n, kTrbTransferEvent, slot, kDciControl);
      }
      pushEvent(kBusBase + statusOff, kCcSuccess, 0, kTrbTransferEvent, slot, kDciControl);
      return;
    }

    // No-data control requests.
    if (bmReq == kReqHubPortOut) {
      assert(wIdx >= 1 && wIdx <= dev.hubPorts);
      if (bReq == kReqSetFeature && wVal == kHubFeatPortPower) {
        dev.portStatus[wIdx] |= kHubPortPower;
        if (wIdx == dev.hubPorts)
          expectingHubPowerSleep = true;
      } else if (bReq == kReqSetFeature && wVal == kHubFeatPortReset) {
        dev.portStatus[wIdx] |= kHubPortReset;
      } else if (bReq == kReqClearFeature && wVal == kHubFeatCConnection) {
        dev.portStatus[wIdx] &= ~kHubPortCConn;
      } else if (bReq == kReqClearFeature && wVal == kHubFeatCReset) {
        dev.portStatus[wIdx] &= ~kHubPortCReset;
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
static std::vector<uint8_t> gLastKeyboard, gLastMouse;

static int32_t mockEndpoint(unsigned op, unsigned, unsigned, unsigned, unsigned kind, const uint8_t *bytes,
                            unsigned length)
{
  if (op == erhaiphysicalhid::Publish) {
    if (int(gPublishCalls) >= gMaxPublish)
      return -2;
    ++gPublishCalls;
    return 0;
  }
  if (op == erhaiphysicalhid::Input) {
    ++gInputCalls;
    if (kind == erhaiphysicalhid::kProtocolKeyboard)
      gLastKeyboard.assign(bytes, bytes + length);
    else
      gLastMouse.assign(bytes, bytes + length);
    return 0;
  }
  if (op == erhaiphysicalhid::Remove) {
    ++gRemoveCalls;
    return 0;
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

  // Port 2: Short control reply on GET_DESCRIPTOR(Config, 9) -> drains both Data+Status, isolated!
  MockUsbDev shortDev;
  shortDev.speed = kSpeedFull;
  shortDev.ep0MaxPacket = 8;
  shortDev.shortConfigReply = true;
  shortDev.devDesc = makeDeviceDesc(0, 8);
  shortDev.cfgDesc = makeHidCfgDesc(1, 8);

  // Port 3: FS boot keyboard with bMaxPacketSize0 = 64 (triggers Evaluate Context!) and STALL on SET_IDLE!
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

  // Verify every single fix!
  assert(h.hubPowerSleepMs >= 100);       // P1-3: 100 ms hub power-on floor
  assert(h.evaluateCtxChecks == 1);       // P0-1: FS bMaxPacketSize0=64 Output-context copy
  assert(h.disableSlotCalls == 2);        // P0-6: ports 1 & 2 isolated via Disable Slot
  assert(h.resetEpCalls == 1 && h.setTrDeqCalls == 1); // P1-3: SET_IDLE STALL recovery
  assert(kbd.setIdleSeen);                // P1-3: SET_IDLE(0, 0) sent
  assert(h.ctrlRingWraps >= 1);           // P0-2: control ring wrapped with intact cycle-bit giveback
  assert(h.ctrlTdsChecked >= 20);
  // Active devices: hub + kbd + lsMouse = 3; unsupported: port1 + port2 + lsMouse iface0 = 3.
  assert(ctrl.progress.devices == 3 && ctrl.progress.hubs == 1);
  assert(ctrl.progress.keyboards == 1 && ctrl.progress.mice == 1);
  assert(ctrl.progress.unsupported == 3);
  assert(gPublishCalls == 2);

  // Poll delivers both keyboard and mouse reports!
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

  // Port 1: HS keyboard with high-bandwidth extra transaction bit set (0x0808) -> rejected!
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
  // Only the 1 published keyboard had its interrupt doorbell rung!
  assert(h.intrDoorbells == 1);
  // extraTx skipped its bad endpoint (+1), then had 0 inputs (+1), plus kbd2 Publish refused (+1) = 3.
  assert(ctrl.progress.unsupported == 3);
  ctrl.closeInputs();
  assert(gRemoveCalls == 1);
}

} // namespace

int main()
{
  testWalkAndDebounce();
  testHubIsolationAndProtocolFixes();
  testPublishRefusalAndExtraTxBits();
  puts("PASS native-usb2: protocols, debounce/TRSTRCY, Evaluate Context, cycle giveback, ISP/short, SET_IDLE STALL, hub isolation, Publish gate");
  return 0;
}
