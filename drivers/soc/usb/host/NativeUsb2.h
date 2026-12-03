// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native USB 2.0 boot-protocol HID enumeration and polled interrupt-IN driver
// on an exclusively owned xHCI controller.
//
// References:
// - xHCI 1.2 (§4.6 commands, §4.10 short transfers/stalls, §4.11.7.1 cycle-bit
//   giveback, §6.2 contexts, §6.4 TRBs)
// - USB 2.0 (§5.7.3 interrupt packet limits, §7.1.7.3 debounce/reset, §9.2.6
//   request timing, §11.11 hub power-on, §11.24 hub class requests)
// - HID 1.11 (§7.2.4 SET_IDLE, §7.2.6 SET_PROTOCOL, Appendix B boot reports)
// - linux-sm8750@658c139dd: drivers/usb/host/{xhci.c,xhci-ring.c,xhci-mem.c},
//   drivers/usb/core/hub.c, drivers/hid/usbhid/hid-core.c
#pragma once
#include "XhciHost.h"
#include "PhysicalHid.h"

namespace erhaiphysical {

using pianousbhost::Event;
using pianousbhost::RingLayout;
using pianousbhost::Rings;
using pianousbhost::Xhci;

// Fixed DMA layout: one 4 KiB scratch page (input context at +0, 1 KiB control
// buffer at +0x900) followed by one 4 KiB page per device slot (output context
// [0, 0x800), EP0 ring at +0x800, four interrupt rings at +0x900..0xd00, and
// four 64-byte interrupt buffers at +0xd00).
constexpr unsigned kNativeSlots = erhaiphysicalhid::kMaxSlots;
constexpr unsigned kBootInputs = 4;
constexpr unsigned kControlBytes = 1024;
constexpr uint32_t kNativePage = 0x1000;
constexpr uint32_t kScratchDataOff = 0x900;
constexpr uint32_t kSlotControlRingOff = 0x800;
constexpr uint32_t kSlotIntrRingOff = 0x900;
constexpr uint32_t kSlotRingBytes = 0x100;
constexpr unsigned kSlotRingDataTrbs = 15;
constexpr uint32_t kSlotIntrBufOff = 0xd00;
constexpr uint32_t kSlotIntrBufStride = 0x40;

// Timing and topology bounds (each cited to its specification or Linux source).
constexpr unsigned kAttachWaitMs = 1000;          // Type-C VBUS ramp to root CCS (USB 2.0 §7.1.7.3)
constexpr unsigned kAttachPollStepMs = 10;        // Root CCS poll cadence
constexpr unsigned kCtrlTimeoutMs = 5000;         // USB 2.0 §9.2.6.4; Linux USB_CTRL_SET_TIMEOUT / XHCI_CMD_DEFAULT_TIMEOUT
constexpr unsigned kWaitPollStepMs = 1;           // Synchronous event-ring poll step during enumeration
constexpr unsigned kSupplyCheckIntervalMs = 25;   // Throttle ErhaiPower snapshot lock checks while waiting
constexpr unsigned kSetAddressRecoveryMs = 2;     // USB 2.0 §9.2.6.3 SetAddress recovery
constexpr unsigned kResetRecoveryMs = 10;         // USB 2.0 Table 7-14 TRSTRCY; Linux hub_port_reset
constexpr unsigned kDebounceStableMs = 100;       // USB 2.0 Table 7-14 TATTDB; Linux hub_port_debounce
constexpr unsigned kDebounceTimeoutMs = 1500;     // Linux hub_port_debounce total window
constexpr unsigned kDebounceStepMs = 25;          // Linux hub_port_debounce poll interval
constexpr unsigned kHubResetTimeoutMs = 500;      // Linux hub_port_wait_reset timeout
constexpr unsigned kHubResetStepMs = 10;          // Linux hub_port_wait_reset poll interval
constexpr unsigned kHubPowerGoodMinMs = 100;      // USB 2.0 §11.11; Linux hub_power_on floor
constexpr unsigned kMaxHubPorts = 15;             // xHCI 1.2 §6.2.2 4-bit port number per route tier
constexpr unsigned kMaxHubDepth = 5;              // xHCI 1.2 §6.2.2 5 tiers in Route String
constexpr unsigned kMaxPollEvents = 64;           // Per-tick event ring drain cap

// xHCI 1.2 TRB types, flags, completion codes, endpoint types and port speeds.
enum : uint32_t {
  kTrbSetup = 2,
  kTrbData = 3,
  kTrbStatus = 4,
  kTrbEnableSlot = 9,
  kTrbDisableSlot = 10,
  kTrbAddressDevice = 11,
  kTrbConfigureEndpoint = 12,
  kTrbEvaluateContext = 13,
  kTrbResetEndpoint = 14,
  kTrbSetTrDequeue = 16,
};
constexpr uint32_t kTrbIsp = 1u << 2;
constexpr uint32_t kTrbIdt = 1u << 6;
constexpr uint32_t kTrbDirIn = 1u << 16;
constexpr uint32_t kTrbTrtIn = 3u << 16;
enum : uint32_t { kCcStall = 6, kCcShortPacket = 13 };
enum : unsigned { kEpControl = 4, kEpInterruptIn = 7 };
enum : unsigned { kSpeedFull = 1, kSpeedLow = 2, kSpeedHigh = 3 };
constexpr uint32_t kEpContextCerr = 3u << 1;
constexpr uint32_t kEpControlAvgTrbLen = 8u;
constexpr unsigned kDciControl = 1u;

// USB 2.0, HID 1.11 and Hub class protocol constants.
constexpr uint8_t kReqDirIn = 0x80;
constexpr uint8_t kReqGetDescriptor = 6;
constexpr uint8_t kReqSetConfiguration = 9;
constexpr uint8_t kReqClassIfaceOut = 0x21;
constexpr uint8_t kReqHidSetIdle = 10;
constexpr uint8_t kReqHidSetProtocol = 11;
constexpr uint16_t kHidBootProtocol = 0;
constexpr uint8_t kDescDevice = 1;
constexpr uint8_t kDescConfig = 2;
constexpr uint8_t kDescInterface = 4;
constexpr uint8_t kDescEndpoint = 5;
constexpr uint8_t kDescHub = 0x29;
constexpr uint8_t kClassHid = 3;
constexpr uint8_t kSubClassBoot = 1;
constexpr uint8_t kClassHub = 9;
constexpr uint8_t kEpDirMask = 0xf0;
constexpr uint8_t kEpDirIn = 0x80;
constexpr uint8_t kEpNumMask = 0x0f;
constexpr uint8_t kEpTypeMask = 0x03;
constexpr uint8_t kEpTypeInterrupt = 0x03;
constexpr uint16_t kEpMaxPacketMask = 0x07ff;
constexpr unsigned kLsMaxIntrPacket = 8;     // USB 2.0 §5.7.3
constexpr unsigned kFsHsMaxIntrPacket = 64;  // USB 2.0 §5.7.3

constexpr uint8_t kReqHubGetDesc = 0xa0;
constexpr uint8_t kReqHubPortOut = 0x23;
constexpr uint8_t kReqHubPortIn = 0xa3;
constexpr uint8_t kReqGetStatus = 0;
constexpr uint8_t kReqClearFeature = 1;
constexpr uint8_t kReqSetFeature = 3;
constexpr uint16_t kHubFeatPortReset = 4;
constexpr uint16_t kHubFeatPortPower = 8;
constexpr uint16_t kHubFeatCConnection = 16;
constexpr uint16_t kHubFeatCReset = 20;
constexpr uint32_t kHubPortConn = 1u << 0;
constexpr uint32_t kHubPortEnable = 1u << 1;
constexpr uint32_t kHubPortOc = 1u << 3;
constexpr uint32_t kHubPortReset = 1u << 4;
constexpr uint32_t kHubPortPower = 1u << 8;
constexpr uint32_t kHubPortLowSpeed = 1u << 9;
constexpr uint32_t kHubPortHighSpeed = 1u << 10;
constexpr uint32_t kHubPortCConn = 1u << 16;
constexpr uint32_t kHubPortCOc = 1u << 19;
constexpr uint32_t kHubPortCReset = 1u << 20;

inline uint32_t nativeDmaBytes(const RingLayout &layout)
{
  if (layout.error || !layout.slots || layout.slots > kNativeSlots || layout.bytes < layout.spPages ||
      (layout.bytes & (kNativePage - 1)) || layout.bytes > 0xffffffffu - kNativePage * (1 + layout.slots))
    return 0;
  return layout.bytes + kNativePage * (1 + layout.slots);
}

struct Pipe {
  uint32_t offset = 0;
  unsigned producer = 0;
  bool cycle = true;
};

struct InputEndpoint {
  uint8_t iface = 0, kind = 0, dci = 0, interval = 0;
  uint16_t packet = 0;
  Pipe pipe;
  uint32_t buffer = 0, pending = 0;
  bool armed = false, announced = false;
};

struct UsbNode {
  unsigned slot = 0, root = 0, speed = 0, depth = 0, ttSlot = 0, ttPort = 0;
  uint32_t route = 0, base = 0;
  unsigned maxPacket = 0, inputs = 0, hubPorts = 0;
  bool isHub = false;
  Pipe control;
  InputEndpoint input[kBootInputs];
};

struct UsbRequest {
  uint8_t type, request;
  uint16_t value, index, length;
};

struct UsbProgress {
  enum Phase : unsigned {
    Idle,
    Protocols,
    PortEnabled,
    SlotEnabled,
    Addressed,
    DeviceRead,
    ConfigRead,
    HubConfigured,
    ChildReset,
    InterfaceReady,
    Polling,
    Error
  };
  enum Fault : unsigned {
    NoFault = 0,
    InvalidAllocation,
    InvalidProtocolMap,
    NoUsb2Root,
    AmbiguousRoot,
    RootResetFailed,
    SourceWithdrawn,
    ControllerStopped,
    RootDisconnected,
    CommandFailed,
    TransferFailed,
    Timeout,
    InvalidDescriptor,
    HubFailed,
  };
  Fault fault = NoFault;
  unsigned phase = Idle, root = 0, rootProtocols = 0, rootBefore = 0, rootAfter = 0;
  unsigned slot = 0, cc = 0, lastType = 0, devices = 0, hubs = 0, keyboards = 0, mice = 0;
  unsigned submitted = 0, completed = 0, shortReports = 0, unsupported = 0;
};

template <class Hal> class NativeUsb2 {
  using Powered = bool (*)(void *);
  using EndpointAction = int32_t (*)(unsigned, unsigned, unsigned, unsigned, unsigned, const uint8_t *, unsigned);

  enum class ReqStatus : uint8_t { Ok, DeviceError, Stalled, Fatal };

  Hal *h = nullptr;
  const Xhci *x = nullptr;
  Rings *rings = nullptr;
  unsigned stride = 0;
  uint32_t scratch = 0, data = 0;
  UsbNode nodes[kNativeSlots + 1] = {};
  Xhci proto = {};
  unsigned nativeRoot = 0;
  EndpointAction endpoint = nullptr;
  Powered powered = nullptr;
  bool usable = false;

  void update(unsigned phase) { progress.phase = phase; }

  void clear(uint32_t offset, uint32_t bytes)
  {
    for (uint32_t i = 0; i < bytes; i += 4)
      h->memWr(offset + i, 0);
  }

  void pointer(uint32_t offset, uint64_t value)
  {
    h->memWr(offset, uint32_t(value));
    h->memWr(offset + 4, uint32_t(value >> 32));
  }

  uint64_t bus(uint32_t offset) const { return rings->bus + offset; }

  bool fail(UsbProgress::Fault code)
  {
    if (!progress.fault) {
      progress.fault = code;
      update(UsbProgress::Error);
    }
    usable = false;
    return false;
  }

  bool online(bool checkSupply = true)
  {
    using namespace pianousbhost;
    if (!nativeRoot || !usable)
      return false;
    if (checkSupply && !powered(nullptr))
      return fail(UsbProgress::SourceWithdrawn);
    const uint32_t status = h->rd(xhciAt(*x).op + kOpUsbSts);
    const uint32_t state = h->rd(portscAt(*x, nativeRoot));
    if (status == ~0u || (status & (kUsbStsHalted | kUsbStsCnr | kUsbStsHse | kUsbStsHce)))
      return fail(UsbProgress::ControllerStopped);
    if (state == ~0u || (state & (kPortPp | kPortCcs | kPortPed)) != (kPortPp | kPortCcs | kPortPed) ||
        (state & (kPortOca | kPortOcc | kPortCsc | kPortPr | kPortWpr)))
      return fail(UsbProgress::RootDisconnected);
    return true;
  }

  // Synchronous enumeration wait: runs before any interrupt-IN TRB is armed, so
  // only the expected command or control completion should arrive.
  bool waitEvent(unsigned type, unsigned slot, Event &reply)
  {
    using namespace pianousbhost;
    for (unsigned elapsed = 0; elapsed <= kCtrlTimeoutMs; elapsed += kWaitPollStepMs) {
      if (!online(elapsed % kSupplyCheckIntervalMs == 0))
        return false;
      Event e;
      while (nextEvent(*h, *rings, e)) {
        ackEvents(*h, *x, *rings);
        if (e.type() == kTrbPortStatusChange)
          continue;
        progress.cc = e.code();
        progress.lastType = e.type();
        if (e.type() != type || (slot && e.slot() != slot))
          return fail(type == kTrbCmdCompletion ? UsbProgress::CommandFailed : UsbProgress::TransferFailed);
        reply = e;
        return true;
      }
      if (elapsed < kCtrlTimeoutMs)
        h->sleepMs(kWaitPollStepMs);
    }
    return fail(UsbProgress::Timeout);
  }

  // Issue an xHCI command. Controller/ring failures mark usable=false; a valid
  // completion with an error completion code returns false while keeping usable
  // true so hub child failures remain isolated.
  bool command(unsigned type, unsigned slot, uint64_t param, uint32_t extraFlags, Event &e)
  {
    using namespace pianousbhost;
    const unsigned off = submitCommand(*h, *x, *rings, uint32_t(param), uint32_t(param >> 32), 0,
                                       trbTypeField(type) | (slot << 24) | extraFlags);
    if (!waitEvent(kTrbCmdCompletion, slot, e))
      return false;
    if (e.pointer() != bus(off))
      return fail(UsbProgress::CommandFailed);
    return e.code() == kCcSuccess;
  }

  void initPipe(Pipe &p, uint32_t offset)
  {
    using namespace pianousbhost;
    p.offset = offset;
    p.producer = 0;
    p.cycle = true;
    clear(offset, kSlotRingBytes);
    pointer(offset + kSlotRingDataTrbs * 16, bus(offset));
    h->memWr(offset + kSlotRingDataTrbs * 16 + 12, trbTypeField(kTrbLink) | kTrbToggle);
  }

  void advanceRing(Pipe &p)
  {
    using namespace pianousbhost;
    if (++p.producer == kSlotRingDataTrbs) {
      h->memBarrier();
      h->memWr(p.offset + kSlotRingDataTrbs * 16 + 12, trbTypeField(kTrbLink) | kTrbToggle | unsigned(p.cycle));
      p.producer = 0;
      p.cycle = !p.cycle;
    }
  }

  uint32_t submitTransferTrb(Pipe &p, uint64_t parameter, uint32_t length, uint32_t flags)
  {
    const uint32_t at = p.offset + 16 * p.producer;
    pointer(at, parameter);
    h->memWr(at + 8, length);
    h->memBarrier();
    h->memWr(at + 12, flags | unsigned(p.cycle));
    advanceRing(p);
    return at;
  }

  void ring(unsigned slot, unsigned dci)
  {
    h->memBarrier();
    h->wr(pianousbhost::xhciAt(*x).db + 4 * slot, dci);
  }

  bool resetControlEndpoint(UsbNode &n)
  {
    Event e;
    if (!command(kTrbResetEndpoint, n.slot, 0, kDciControl << 16, e))
      return false;
    const uint64_t deq = bus(n.control.offset + 16 * n.control.producer) | unsigned(n.control.cycle);
    return command(kTrbSetTrDequeue, n.slot, deq, kDciControl << 16, e);
  }

  void disableSlot(unsigned slot)
  {
    if (!slot || slot > rings->l.slots || !nodes[slot].slot)
      return;
    if (usable) {
      Event e;
      (void)command(kTrbDisableSlot, slot, 0, 0, e);
    }
    pointer(rings->l.dcbaa + 8 * slot, 0);
    nodes[slot] = {};
  }

  // Queue Setup -> [Data] -> Status as one atomic TD using cycle-bit giveback
  // (xHCI 1.2 §4.11.7.1; linux-sm8750@658c139dd xhci-ring.c:3830-3915): write
  // Setup with inverted cycle first, populate Data/Status/Link, barrier, then
  // flip Setup's cycle bit before ringing the doorbell.
  ReqStatus request(UsbNode &n, UsbRequest q)
  {
    using namespace pianousbhost;
    if (q.length > kControlBytes || (q.length && !(q.type & kReqDirIn)))
      return ReqStatus::DeviceError;
    if (q.length)
      clear(data, (q.length + 3u) & ~3u);
    const uint64_t setup = q.type | (uint64_t(q.request) << 8) | (uint64_t(q.value) << 16) |
                           (uint64_t(q.index) << 32) | (uint64_t(q.length) << 48);
    const uint32_t setupAt = n.control.offset + 16 * n.control.producer;
    const bool setupCycle = n.control.cycle;
    const uint32_t setupFlags = trbTypeField(kTrbSetup) | kTrbIdt | (q.length ? kTrbTrtIn : 0);
    pointer(setupAt, setup);
    h->memWr(setupAt + 8, 8);
    h->memWr(setupAt + 12, setupFlags | unsigned(!setupCycle));
    advanceRing(n.control);

    uint32_t payload = 0;
    if (q.length)
      payload = submitTransferTrb(n.control, bus(data), q.length, trbTypeField(kTrbData) | kTrbDirIn | kTrbIsp);
    const uint32_t status =
        submitTransferTrb(n.control, 0, 0, trbTypeField(kTrbStatus) | kTrbIoc | (q.length ? 0 : kTrbDirIn));
    h->memBarrier();
    h->memWr(setupAt + 12, setupFlags | unsigned(setupCycle));
    ring(n.slot, kDciControl);

    Event e;
    if (!waitEvent(kTrbTransferEvent, n.slot, e))
      return ReqStatus::Fatal;
    if (((e.d[3] >> 16) & 31u) != kDciControl) {
      fail(UsbProgress::TransferFailed);
      return ReqStatus::Fatal;
    }
    if (e.code() == kCcStall)
      return ReqStatus::Stalled;
    if (q.length && e.pointer() == bus(payload)) {
      // Short packet on Data Stage (ISP without IOC): drain Status Stage so
      // its IOC completion does not desynchronize the event ring.
      const bool shortPkt = e.code() == kCcShortPacket;
      if (shortPkt) {
        Event st;
        if (!waitEvent(kTrbTransferEvent, n.slot, st))
          return ReqStatus::Fatal;
        if (((st.d[3] >> 16) & 31u) != kDciControl || st.pointer() != bus(status)) {
          fail(UsbProgress::TransferFailed);
          return ReqStatus::Fatal;
        }
      }
      return ReqStatus::DeviceError;
    }
    if (e.pointer() != bus(status)) {
      fail(UsbProgress::TransferFailed);
      return ReqStatus::Fatal;
    }
    return e.code() == kCcSuccess ? ReqStatus::Ok : ReqStatus::DeviceError;
  }

  unsigned byte(unsigned at) { return (h->memRd(data + (at & ~3u)) >> (8 * (at & 3))) & 0xffu; }
  unsigned word(unsigned at) { return byte(at) | (byte(at + 1) << 8); }

  void prepareInput(unsigned add)
  {
    clear(scratch, 33 * stride);
    h->memWr(scratch + 4, add);
  }

  void slotContext(const UsbNode &n, unsigned largestDci, unsigned think = 0)
  {
    const uint32_t at = scratch + stride;
    h->memWr(at, n.route | (n.speed << 20) | (unsigned(n.hubPorts != 0) << 26) | (largestDci << 27));
    h->memWr(at + 4, (n.root << 16) | (n.hubPorts << 24));
    h->memWr(at + 8, n.ttSlot | (n.ttPort << 8) | (think << 16));
  }

  void epContext(unsigned dci, unsigned type, unsigned packet, unsigned interval, const Pipe &p)
  {
    const uint32_t at = scratch + (1 + dci) * stride;
    h->memWr(at, interval << 16);
    h->memWr(at + 4, kEpContextCerr | (type << 3) | (packet << 16));
    pointer(at + 8, bus(p.offset) | 1u);
    h->memWr(at + 16, type == kEpControl ? kEpControlAvgTrbLen : packet | (packet << 16));
  }

  unsigned activeSlots() const
  {
    unsigned count = 0;
    for (unsigned s = 1; s <= rings->l.slots && s <= kNativeSlots; ++s)
      if (nodes[s].slot)
        ++count;
    return count;
  }

  // Encode USB 2.0 interrupt bInterval into xHCI Endpoint Context Interval
  // (xHCI 1.2 Table 6-12; linux-sm8750@658c139dd xhci-mem.c:1304-1370).
  static uint8_t encodeInterval(unsigned speed, unsigned period)
  {
    if (speed == kSpeedHigh) {
      if (period < 1)
        period = 1;
      if (period > 16)
        period = 16;
      return uint8_t(period - 1);
    }
    if (period < 1)
      period = 1;
    unsigned exp = 0;
    for (unsigned ticks = period; ticks > 1; ticks >>= 1)
      ++exp;
    return uint8_t(exp + 3);
  }

  UsbNode *address(unsigned root, unsigned speed, unsigned route, unsigned depth, unsigned tt, unsigned ttPort)
  {
    using namespace pianousbhost;
    if (speed < kSpeedFull || speed > kSpeedHigh || !online())
      return nullptr;
    Event e;
    if (!command(kTrbEnableSlot, 0, 0, portSlotType(proto, root) << 16, e))
      return nullptr;
    const unsigned slot = e.slot();
    if (!slot || slot > rings->l.slots || nodes[slot].slot) {
      fail(UsbProgress::CommandFailed);
      return nullptr;
    }
    progress.slot = slot;
    update(UsbProgress::SlotEnabled);
    UsbNode &n = nodes[slot];
    n = {};
    n.slot = slot;
    n.root = root;
    n.route = route;
    n.depth = depth;
    n.ttSlot = tt;
    n.ttPort = ttPort;
    n.speed = speed;
    n.base = scratch + slot * kNativePage;
    clear(n.base, kNativePage);
    initPipe(n.control, n.base + kSlotControlRingOff);
    pointer(rings->l.dcbaa + 8 * slot, bus(n.base));
    n.maxPacket = speed == kSpeedHigh ? 64 : 8;
    prepareInput((1u << 0) | (1u << kDciControl));
    slotContext(n, kDciControl);
    epContext(kDciControl, kEpControl, n.maxPacket, 0, n.control);
    if (!command(kTrbAddressDevice, slot, bus(scratch), 0, e)) {
      disableSlot(slot);
      return nullptr;
    }
    update(UsbProgress::Addressed);
    h->sleepMs(kSetAddressRecoveryMs);
    if (request(n, {kReqDirIn, kReqGetDescriptor, uint16_t(kDescDevice << 8), 0, 8}) != ReqStatus::Ok ||
        byte(0) != 18 || byte(1) != kDescDevice) {
      disableSlot(slot);
      return nullptr;
    }
    const unsigned packet = byte(7);
    if ((packet != 8 && packet != 16 && packet != 32 && packet != 64) ||
        (speed == kSpeedLow && packet != 8) || (speed == kSpeedHigh && packet != 64)) {
      disableSlot(slot);
      return nullptr;
    }
    if (packet != n.maxPacket) {
      // Copy Output EP0 Context into Input EP0 Context, clear EP State (DW0
      // bits 2:0) and update only Max Packet Size (xHCI 1.2 §4.6.7;
      // linux-sm8750@658c139dd xhci.c xhci_update_maxpacket).
      n.maxPacket = packet;
      prepareInput(1u << kDciControl);
      const uint32_t outEp0 = n.base + stride;
      const uint32_t inEp0 = scratch + (1u + kDciControl) * stride;
      h->memBarrier();
      for (unsigned off = 0; off < stride; off += 4)
        h->memWr(inEp0 + off, h->memRd(outEp0 + off));
      h->memWr(inEp0, h->memRd(inEp0) & ~0x7u);
      h->memWr(inEp0 + 4, (h->memRd(inEp0 + 4) & 0x0000ffffu) | (packet << 16));
      if (!command(kTrbEvaluateContext, slot, bus(scratch), 0, e)) {
        disableSlot(slot);
        return nullptr;
      }
    }
    if (request(n, {kReqDirIn, kReqGetDescriptor, uint16_t(kDescDevice << 8), 0, 18}) != ReqStatus::Ok ||
        byte(0) != 18 || byte(1) != kDescDevice || byte(7) != packet || !byte(17)) {
      disableSlot(slot);
      return nullptr;
    }
    n.isHub = byte(4) == kClassHub;
    ++progress.devices;
    update(UsbProgress::DeviceRead);
    return &n;
  }

  // Parse alternate setting 0; collect boot-protocol HID interrupt-IN endpoints.
  bool configuration(UsbNode &n, unsigned &configurationValue, bool &isHub)
  {
    if (request(n, {kReqDirIn, kReqGetDescriptor, uint16_t(kDescConfig << 8), 0, 9}) != ReqStatus::Ok)
      return false;
    const unsigned size = word(2);
    if (byte(0) != 9 || byte(1) != kDescConfig || size < 9 || size > kControlBytes)
      return false;
    if (request(n, {kReqDirIn, kReqGetDescriptor, uint16_t(kDescConfig << 8), 0, uint16_t(size)}) != ReqStatus::Ok ||
        byte(0) != 9 || byte(1) != kDescConfig || word(2) != size || !byte(5))
      return false;
    configurationValue = byte(5);
    unsigned kind = 0, iface = 0;
    for (unsigned pos = 9; pos < size;) {
      if (size - pos < 2)
        return false;
      const unsigned len = byte(pos), type = byte(pos + 1);
      if (len < 2 || len > size - pos)
        return false;
      if (type == kDescInterface) {
        if (len < 9)
          return false;
        iface = byte(pos + 2);
        kind = 0;
        if (!byte(pos + 3)) {
          const unsigned cls = byte(pos + 5), sub = byte(pos + 6), protocol = byte(pos + 7);
          if (cls == kClassHub)
            isHub = true;
          if (cls == kClassHid && sub == kSubClassBoot &&
              (protocol == erhaiphysicalhid::kProtocolKeyboard || protocol == erhaiphysicalhid::kProtocolMouse))
            kind = protocol;
        }
      } else if (type == kDescEndpoint && kind) {
        if (len < 7)
          return false;
        const unsigned ep = byte(pos + 2);
        const unsigned rawPacket = word(pos + 4);
        const unsigned packet = rawPacket & kEpMaxPacketMask;
        const unsigned extraTx = rawPacket & ~kEpMaxPacketMask;
        const unsigned period = byte(pos + 6);
        if ((ep & kEpDirMask) == kEpDirIn && (ep & kEpNumMask) &&
            (byte(pos + 3) & kEpTypeMask) == kEpTypeInterrupt) {
          const unsigned minPacket = erhaiphysicalhid::reportBytes(uint8_t(kind));
          const unsigned maxPacket = n.speed == kSpeedLow ? kLsMaxIntrPacket : kFsHsMaxIntrPacket;
          if (extraTx || packet < minPacket || packet > maxPacket || n.inputs == kBootInputs) {
            ++progress.unsupported;
            kind = 0;
            pos += len;
            continue;
          }
          const unsigned dci = 2u * (ep & kEpNumMask) + 1u;
          for (unsigned i = 0; i < n.inputs; ++i)
            if (n.input[i].dci == dci || n.input[i].iface == iface)
              return false;
          InputEndpoint &in = n.input[n.inputs++];
          in.iface = uint8_t(iface);
          in.kind = uint8_t(kind);
          in.dci = uint8_t(dci);
          in.packet = uint16_t(packet);
          in.interval = encodeInterval(n.speed, period);
          kind = 0;
        }
      }
      pos += len;
    }
    update(UsbProgress::ConfigRead);
    return true;
  }

  bool configure(UsbNode &n, unsigned think)
  {
    unsigned add = 1, last = kDciControl;
    for (unsigned i = 0; i < n.inputs; ++i) {
      InputEndpoint &in = n.input[i];
      add |= 1u << in.dci;
      if (in.dci > last)
        last = in.dci;
      initPipe(in.pipe, n.base + kSlotIntrRingOff + i * kSlotRingBytes);
      in.buffer = n.base + kSlotIntrBufOff + i * kSlotIntrBufStride;
    }
    prepareInput(add);
    slotContext(n, last, think);
    for (unsigned i = 0; i < n.inputs; ++i) {
      InputEndpoint &in = n.input[i];
      epContext(in.dci, kEpInterruptIn, in.packet, in.interval, in.pipe);
    }
    Event e;
    return command(kTrbConfigureEndpoint, n.slot, bus(scratch), 0, e);
  }

  bool hubPort(UsbNode &hub, unsigned port, uint32_t &status)
  {
    if (request(hub, {kReqHubPortIn, kReqGetStatus, 0, uint16_t(port), 4}) != ReqStatus::Ok)
      return false;
    status = h->memRd(data);
    return true;
  }

  bool hubFeature(UsbNode &hub, unsigned port, uint16_t feature, bool set)
  {
    return request(hub, {kReqHubPortOut, set ? kReqSetFeature : kReqClearFeature, feature, uint16_t(port), 0}) ==
           ReqStatus::Ok;
  }

  // Isolate failures on one hub child port so sibling devices keep working.
  bool child(UsbNode &hub, unsigned port)
  {
    uint32_t st = 0;
    if (!hubPort(hub, port, st))
      return false;
    if (!(st & kHubPortConn))
      return true;
    if ((st & (kHubPortOc | kHubPortCOc)) || !(st & kHubPortPower)) {
      ++progress.unsupported;
      return true;
    }
    if ((st & kHubPortCConn) && !hubFeature(hub, port, kHubFeatCConnection, false))
      return false;
    // USB 2.0 §7.1.7.3 debounce (Linux hub_port_debounce: 100 ms stable within 1500 ms).
    unsigned stableMs = 0;
    for (unsigned totalMs = 0; totalMs < kDebounceTimeoutMs && stableMs < kDebounceStableMs;
         totalMs += kDebounceStepMs) {
      h->sleepMs(kDebounceStepMs);
      if (!hubPort(hub, port, st))
        return false;
      if ((st & (kHubPortOc | kHubPortCOc)) || !(st & kHubPortConn) || !(st & kHubPortPower))
        return true;
      if (st & kHubPortCConn) {
        if (!hubFeature(hub, port, kHubFeatCConnection, false))
          return false;
        stableMs = 0;
      } else {
        stableMs += kDebounceStepMs;
      }
    }
    if (stableMs < kDebounceStableMs) {
      ++progress.unsupported;
      return true;
    }
    if ((st & kHubPortCReset) && !hubFeature(hub, port, kHubFeatCReset, false))
      return false;
    if (!hubFeature(hub, port, kHubFeatPortReset, true))
      return false;
    for (unsigned ms = 0; ms < kHubResetTimeoutMs; ms += kHubResetStepMs) {
      h->sleepMs(kHubResetStepMs);
      if (!hubPort(hub, port, st))
        return false;
      if ((st & (kHubPortOc | kHubPortCOc)) || !(st & kHubPortConn) || (st & kHubPortCConn))
        return true;
      if (!(st & kHubPortReset) && (st & kHubPortCReset))
        break;
    }
    const uint32_t resetMask = kHubPortCReset | kHubPortPower | kHubPortReset | kHubPortEnable | kHubPortConn;
    const uint32_t resetWant = kHubPortCReset | kHubPortPower | kHubPortEnable | kHubPortConn;
    if ((st & resetMask) != resetWant) {
      ++progress.unsupported;
      return true;
    }
    if (!hubFeature(hub, port, kHubFeatCReset, false))
      return false;
    h->sleepMs(kResetRecoveryMs);
    update(UsbProgress::ChildReset);
    const unsigned speed = (st & kHubPortHighSpeed) ? kSpeedHigh : (st & kHubPortLowSpeed) ? kSpeedLow : kSpeedFull;
    unsigned tt = hub.ttSlot, ttPort = hub.ttPort;
    if (hub.speed == kSpeedHigh && speed != kSpeedHigh) {
      tt = hub.slot;
      ttPort = port;
    }
    const unsigned route = hub.route | (port << (4 * hub.depth));
    if (activeSlots() >= rings->l.slots) {
      ++progress.unsupported;
      return true;
    }
    uint32_t beforeMask = 0;
    for (unsigned s = 1; s <= rings->l.slots && s <= kNativeSlots; ++s)
      if (nodes[s].slot)
        beforeMask |= 1u << s;
    const unsigned prevDevices = progress.devices;
    const unsigned prevHubs = progress.hubs;
    const unsigned prevKeyboards = progress.keyboards;
    const unsigned prevMice = progress.mice;
    UsbNode *n = address(hub.root, speed, route, hub.depth + 1, tt, ttPort);
    if (!n) {
      if (!usable)
        return false;
      ++progress.unsupported;
      return true;
    }
    if (!enumerate(*n)) {
      if (!usable)
        return false;
      for (unsigned s = 1; s <= rings->l.slots && s <= kNativeSlots; ++s)
        if (nodes[s].slot && !(beforeMask & (1u << s)))
          disableSlot(s);
      progress.devices = prevDevices;
      progress.hubs = prevHubs;
      progress.keyboards = prevKeyboards;
      progress.mice = prevMice;
      ++progress.unsupported;
      return true;
    }
    return true;
  }

  bool enumerate(UsbNode &n)
  {
    bool isHub = n.isHub;
    unsigned value = 0;
    if (!configuration(n, value, isHub))
      return false;
    if (!isHub && !n.inputs) {
      ++progress.unsupported;
      return true;
    }
    // Select configuration value with alt-setting 0 (single-TT on multi-TT hubs).
    if (request(n, {0, kReqSetConfiguration, uint16_t(value), 0, 0}) != ReqStatus::Ok)
      return false;
    unsigned think = 0, powerGood = kHubPowerGoodMinMs;
    if (isHub) {
      if (request(n, {kReqHubGetDesc, kReqGetDescriptor, uint16_t(kDescHub << 8), 0, 7}) != ReqStatus::Ok ||
          byte(1) != kDescHub || byte(0) < 7)
        return false;
      n.hubPorts = byte(2);
      if (!n.hubPorts || n.hubPorts > kMaxHubPorts || n.depth >= kMaxHubDepth)
        return false;
      if (n.speed == kSpeedHigh)
        think = (word(3) >> 5) & 3u;
      const unsigned descPowerMs = 2u * byte(5);
      if (descPowerMs > powerGood)
        powerGood = descPowerMs;
    }
    if (!configure(n, think))
      return false;
    for (unsigned i = 0; i < n.inputs; ++i) {
      const InputEndpoint &in = n.input[i];
      const ReqStatus protoRc = request(n, {kReqClassIfaceOut, kReqHidSetProtocol, kHidBootProtocol, in.iface, 0});
      if (protoRc != ReqStatus::Ok) {
        if (protoRc == ReqStatus::Stalled)
          (void)resetControlEndpoint(n);
        return false;
      }
      // HID 1.11 §7.2.4 / Linux usbhid_start: disable idle repeats; STALL is non-fatal.
      const ReqStatus idleRc = request(n, {kReqClassIfaceOut, kReqHidSetIdle, 0, in.iface, 0});
      if (idleRc == ReqStatus::Stalled) {
        if (!resetControlEndpoint(n))
          return false;
      } else if (idleRc != ReqStatus::Ok) {
        return false;
      }
      if (in.kind == erhaiphysicalhid::kProtocolKeyboard)
        ++progress.keyboards;
      else
        ++progress.mice;
      update(UsbProgress::InterfaceReady);
    }
    if (!isHub)
      return true;
    ++progress.hubs;
    update(UsbProgress::HubConfigured);
    for (unsigned p = 1; p <= n.hubPorts; ++p) {
      uint32_t st = 0;
      if (!hubPort(n, p, st))
        return false;
      if (!(st & kHubPortPower) && !hubFeature(n, p, kHubFeatPortPower, true))
        return false;
    }
    h->sleepMs(powerGood);
    for (unsigned p = 1; p <= n.hubPorts; ++p)
      if (!child(n, p))
        return false;
    return true;
  }

  void submitInput(const UsbNode &n, InputEndpoint &in)
  {
    using namespace pianousbhost;
    const uint32_t at =
        submitTransferTrb(in.pipe, bus(in.buffer), in.packet, trbTypeField(kTrbNormal) | kTrbIoc | kTrbIsp);
    in.pending = at;
    in.armed = true;
    ring(n.slot, in.dci);
    ++progress.submitted;
  }

public:
  UsbProgress progress;

  void reset()
  {
    h = nullptr;
    x = nullptr;
    rings = nullptr;
    stride = 0;
    scratch = 0;
    data = 0;
    for (auto &n : nodes)
      n = {};
    proto = {};
    nativeRoot = 0;
    endpoint = nullptr;
    powered = nullptr;
    usable = false;
    progress = {};
  }

  bool start(Hal &hal, const Xhci &caps, Rings &io, uint32_t allocated, Powered supplyCheck, EndpointAction action)
  {
    using namespace pianousbhost;
    reset();
    h = &hal;
    x = &caps;
    rings = &io;
    stride = caps.csz ? 64 : 32;
    scratch = io.l.bytes;
    data = scratch + kScratchDataOff;
    endpoint = action;
    powered = supplyCheck;
    usable = true;

    if (!powered || !endpoint || !nativeDmaBytes(rings->l) || nativeDmaBytes(rings->l) > allocated)
      return fail(UsbProgress::InvalidAllocation);
    proto = *x;
    if (!walkProtocols(proto, [&](uint64_t pa) { return h->rd(pa); }))
      return fail(UsbProgress::InvalidProtocolMap);
    for (unsigned p = 1; p <= proto.maxPorts && p <= 4; ++p)
      progress.rootProtocols |= unsigned(portMajor(proto, p)) << (8 * (p - 1));
    update(UsbProgress::Protocols);

    // Debounced Type-C supply can precede root CCS. Poll until a USB 2 root
    // port reports CCS while the supply epoch and controller stay valid.
    for (unsigned ms = 0; ms <= kAttachWaitMs && !nativeRoot; ms += kAttachPollStepMs) {
      if (!powered(nullptr))
        return fail(UsbProgress::SourceWithdrawn);
      const uint32_t sts = h->rd(xhciAt(*x).op + kOpUsbSts);
      if (sts == ~0u || (sts & (kUsbStsHalted | kUsbStsHse | kUsbStsHce | kUsbStsCnr)))
        return fail(UsbProgress::ControllerStopped);
      for (unsigned p = 1; p <= proto.maxPorts; ++p) {
        const uint32_t state = h->rd(portscAt(*x, p));
        if (portMajor(proto, p) != 2 || !(state & kPortCcs))
          continue;
        if (nativeRoot || state == ~0u)
          return fail(UsbProgress::AmbiguousRoot);
        nativeRoot = p;
        progress.root = p;
        progress.rootBefore = state;
      }
      if (!nativeRoot && ms < kAttachWaitMs)
        h->sleepMs(kAttachPollStepMs);
    }
    if (!nativeRoot)
      return fail(UsbProgress::NoUsb2Root);

    uint32_t rootState = progress.rootBefore;
    const bool alreadyEnabled =
        (rootState & (kPortPp | kPortCcs | kPortPed)) == (kPortPp | kPortCcs | kPortPed) &&
        !(rootState & (kPortOca | kPortOcc | kPortCsc | kPortPr | kPortWpr));
    if (!alreadyEnabled) {
      const PortResetResult reset = portReset(*h, proto, nativeRoot, kHubResetTimeoutMs, powered, nullptr);
      rootState = reset.after;
      if (!reset.ok) {
        progress.rootAfter = rootState;
        return fail(UsbProgress::RootResetFailed);
      }
    }
    progress.rootAfter = rootState;
    if (!online())
      return false;
    update(UsbProgress::PortEnabled);

    UsbNode *root = address(nativeRoot, portSpeed(rootState), 0, 0, 0, 0);
    if (!root)
      return fail(UsbProgress::CommandFailed);
    const bool rootHub = root->isHub;
    if (!enumerate(*root)) {
      for (unsigned s = 1; s <= rings->l.slots && s <= kNativeSlots; ++s)
        disableSlot(s);
      return fail(rootHub ? UsbProgress::HubFailed : UsbProgress::InvalidDescriptor);
    }
    if (!online())
      return false;

    for (unsigned slot = 1; slot <= rings->l.slots; ++slot) {
      UsbNode &n = nodes[slot];
      for (unsigned i = 0; i < n.inputs; ++i) {
        InputEndpoint &in = n.input[i];
        if (endpoint(erhaiphysicalhid::Publish, slot, in.dci, in.iface, in.kind, nullptr, 0) == 0) {
          in.announced = true;
          submitInput(n, in);
        } else {
          ++progress.unsupported;
        }
      }
    }
    if (!online())
      return false;
    update(UsbProgress::Polling);
    return true;
  }

  void closeInputs()
  {
    if (!rings || !endpoint)
      return;
    for (unsigned slot = 1; slot <= rings->l.slots && slot <= kNativeSlots; ++slot)
      for (unsigned i = 0; i < nodes[slot].inputs; ++i) {
        InputEndpoint &in = nodes[slot].input[i];
        if (in.announced)
          endpoint(erhaiphysicalhid::Remove, slot, in.dci, in.iface, in.kind, nullptr, 0);
        in.announced = false;
      }
    usable = false;
  }

  bool poll()
  {
    using namespace pianousbhost;
    if (!online())
      return false;
    Event e;
    for (unsigned produced = 0; produced < kMaxPollEvents && nextEvent(*h, *rings, e); ++produced) {
      ackEvents(*h, *x, *rings);
      if (e.type() == kTrbPortStatusChange) {
        if (!online())
          return false;
        continue;
      }
      progress.cc = e.code();
      progress.lastType = e.type();
      if (e.type() != kTrbTransferEvent || !e.slot() || e.slot() > rings->l.slots)
        return fail(UsbProgress::TransferFailed);
      UsbNode &n = nodes[e.slot()];
      InputEndpoint *ep = nullptr;
      for (unsigned i = 0; i < n.inputs; ++i)
        if (n.input[i].dci == ((e.d[3] >> 16) & 31u))
          ep = &n.input[i];
      if (!ep || !ep->armed || e.pointer() != bus(ep->pending))
        return fail(UsbProgress::TransferFailed);
      ep->armed = false;
      if (e.code() != kCcSuccess && e.code() != kCcShortPacket) {
        if (ep->announced) {
          endpoint(erhaiphysicalhid::Remove, n.slot, ep->dci, ep->iface, ep->kind, nullptr, 0);
          ep->announced = false;
        }
        continue;
      }
      const unsigned remaining = e.d[2] & 0xffffffu;
      if (remaining > ep->packet)
        return fail(UsbProgress::TransferFailed);
      const unsigned actual = ep->packet - remaining;
      const unsigned needed = erhaiphysicalhid::reportBytes(ep->kind);
      if (actual >= needed) {
        uint8_t raw[erhaiphysicalhid::kBootKeyboardBytes] = {};
        h->memBarrier();
        for (unsigned i = 0; i < needed; i += 4) {
          const uint32_t v = h->memRd(ep->buffer + i);
          for (unsigned j = 0; j < 4 && i + j < needed; ++j)
            raw[i + j] = uint8_t(v >> (j * 8));
        }
        if (!endpoint(erhaiphysicalhid::Input, n.slot, ep->dci, ep->iface, ep->kind, raw, needed))
          ++progress.completed;
      } else {
        ++progress.shortReports;
      }
      submitInput(n, *ep);
    }
    return usable;
  }
};

} // namespace erhaiphysical
