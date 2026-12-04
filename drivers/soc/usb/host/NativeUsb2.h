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
#include "HidMouse.h"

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
constexpr unsigned kBootInputs = erhaiphysicalhid::kInputsPerSlot;
constexpr unsigned kControlBytes = 1024;
constexpr uint32_t kNativePage = 0x1000;
constexpr uint32_t kScratchDataOff = 0x900;
constexpr uint32_t kSlotControlRingOff = 0x800;
constexpr uint32_t kSlotIntrRingOff = 0x900;
constexpr uint32_t kSlotRingBytes = 0x100;
constexpr unsigned kSlotRingDataTrbs = 15;
constexpr uint32_t kSlotIntrBufOff = 0xd00;
constexpr uint32_t kSlotIntrBufStride = 64;  // One full-speed interrupt packet (USB 2.0 §5.7.3).

// Timing and topology bounds.
constexpr unsigned kCtrlTimeoutMs = 5000;         // USB 2.0 §9.2.6.4; Linux USB_CTRL_SET_TIMEOUT / XHCI_CMD_DEFAULT_TIMEOUT
constexpr unsigned kWaitPollStepMs = 1;           // Smallest nonzero sleep supported by KernelHal::sleepMs.
constexpr unsigned kSetAddressRecoveryMs = 2;     // USB 2.0 §9.2.6.3 SetAddress recovery
using pianousbhost::kResetRecoveryMs;
using pianousbhost::kDebounceStableMs;
using pianousbhost::kDebounceTimeoutMs;
using pianousbhost::kDebounceStepMs;
using pianousbhost::kHubResetTimeoutMs;
using pianousbhost::kHubResetStepMs;
constexpr unsigned kHubPowerGoodMinMs = 100;      // USB 2.0 §11.11; Linux hub_power_on floor
constexpr unsigned kMaxHubPorts = 15;             // xHCI 1.2 §6.2.2 4-bit port number per route tier
constexpr unsigned kMaxHubDepth = 5;              // xHCI 1.2 §6.2.2 5 tiers in Route String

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
constexpr uint8_t kReqIfaceIn = 0x81;
constexpr uint8_t kReqGetDescriptor = 6;
constexpr uint8_t kReqSetConfiguration = 9;
constexpr uint8_t kReqClassIfaceOut = 0x21;
constexpr uint8_t kReqHidSetIdle = 10;
constexpr uint8_t kReqHidSetProtocol = 11;
constexpr uint16_t kHidBootProtocol = 0;
constexpr uint16_t kHidReportProtocol = 1;
constexpr uint8_t kDescDevice = 1;
constexpr uint8_t kDescConfig = 2;
constexpr uint8_t kDescInterface = 4;
constexpr uint8_t kDescEndpoint = 5;
constexpr uint8_t kDescHid = 0x21;
constexpr uint8_t kDescHidReport = 0x22;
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

constexpr uint8_t kReqHubIn = 0xa0;
constexpr uint8_t kReqHubOut = 0x20;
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
// USB 2.0 Table 11-13, wHubCharacteristics.
constexpr unsigned kHubPowerModeMask = 3, kHubIndividualPower = 1, kHubNoPowerSwitch = 2;
constexpr unsigned kHubOvercurrentModeMask = 0x18, kHubIndividualOvercurrent = 8;
constexpr uint32_t kHubOvercurrent = (1u << 1) | (1u << 17);  // hub status and change
constexpr uint32_t kHubLocalPowerLost = 1u;
constexpr uint32_t kHubLocalPowerChange = 1u << 16;
// USB 2.0 §7.2.1. A configured device can draw up to five unit loads.
constexpr unsigned kUnitLoadMa = 100;
constexpr unsigned kFullLoadMa = 5 * kUnitLoadMa;
constexpr unsigned kConfigSelfPowered = 1u << 6; // bmAttributes, Table 9-10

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
  uint16_t descriptorBytes = 0;
  MouseReport mouse;
  Pipe pipe;
  uint32_t buffer = 0, pending = 0;
  bool armed = false, announced = false;
};

struct UsbNode {
  unsigned slot = 0, root = 0, speed = 0, depth = 0, ttSlot = 0, ttPort = 0;
  unsigned parent = 0, port = 0;
  uint32_t route = 0, base = 0;
  unsigned maxPacket = 0, inputs = 0, hubPorts = 0;
  unsigned statusInput = kBootInputs; // index of the hub's status-change endpoint
  uint16_t changedPorts = 0, waitingPorts = 0;
  uint16_t configMa = kUnitLoadMa;
  uint8_t controllerMa = 0;
  bool selfPowerCapable = false, busPoweredHub = false;
  bool isHub = false, active = false, statusFailed = false, independentPower = false;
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
    AmbiguousRoot = 4, // keep the fault numbers used in existing logs
    RootResetFailed,
    SourceWithdrawn,
    ControllerStopped,
    RootDisconnected,
    CommandFailed,
    TransferFailed,
    Timeout,
    InvalidDescriptor,
    HubFailed,
    InputUnavailable,
  };
  Fault fault = NoFault;
  unsigned phase = Idle, root = 0, rootBefore = 0, rootAfter = 0;
  unsigned slot = 0, cc = 0, lastType = 0, devices = 0, hubs = 0, keyboards = 0, mice = 0;
  unsigned submitted = 0, completed = 0, shortReports = 0, unsupported = 0;
};

template <class Hal> class NativeUsb2 {
  using Powered = bool (*)(void *);
  using EndpointAction = int32_t (*)(erhaiphysicalhid::Request);

  enum class ReqStatus : uint8_t { Ok, Short, DeviceError, Stalled, Fatal };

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
  bool hubWork = false;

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

  bool supplyReady()
  {
    return powered(nullptr) || fail(UsbProgress::SourceWithdrawn);
  }

  bool controllerReady()
  {
    using namespace pianousbhost;
    if (!usable || !supplyReady()) return false;
    const uint32_t status = h->rd(xhciAt(*x).op + kOpUsbSts);
    if (status == ~0u || (status & (kUsbStsHalted | kUsbStsCnr | kUsbStsHse | kUsbStsHce)))
      return fail(UsbProgress::ControllerStopped);
    return true;
  }

  bool online()
  {
    using namespace pianousbhost;
    if (!nativeRoot || !controllerReady()) return false;
    const uint32_t state = h->rd(portscAt(*x, nativeRoot));
    if (state == ~0u || (state & (kPortPp | kPortCcs | kPortPed)) != (kPortPp | kPortCcs | kPortPed) ||
        (state & (kPortOca | kPortOcc | kPortCsc | kPortPr | kPortWpr)))
      return fail(UsbProgress::RootDisconnected);
    return true;
  }

  // A sibling can send input while we ask the hub about a changed port.
  // Hub replies only record work here so EP0 and its scratch buffer have one owner.
  bool waitEvent(unsigned type, unsigned slot, Event &reply)
  {
    using namespace pianousbhost;
    for (unsigned elapsed = 0; elapsed <= kCtrlTimeoutMs; elapsed += kWaitPollStepMs) {
      if (!online())
        return false;
      Event e;
      for (unsigned i = 0; i < rings->l.evtTrbs && nextEvent(*h, *rings, e); ++i) {
        ackEvents(*h, *x, *rings);
        if (e.type() == kTrbPortStatusChange)
          continue;
        progress.cc = e.code();
        progress.lastType = e.type();
        if (e.type() == kTrbTransferEvent && ((e.d[3] >> 16) & 31u) != kDciControl) {
          if (!completeInterrupt(e))
            return false;
          continue;
        }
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
    if (!online())
      return false;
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
    if (!usable)
      return;
    Event e;
    if (!command(kTrbDisableSlot, slot, 0, 0, e)) {
      // The controller may still use this context. Leave it in place until
      // the host stops and resets the controller.
      fail(UsbProgress::CommandFailed);
      return;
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
    // A hub reset or debounce sleeps. Power may have gone away since the last request.
    if (!online())
      return ReqStatus::Fatal;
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
    if (((e.d[3] >> 16) & 31u) != kDciControl ||
        (e.pointer() != bus(setupAt) && e.pointer() != bus(status) &&
         !(q.length && e.pointer() == bus(payload)))) {
      fail(UsbProgress::TransferFailed);
      return ReqStatus::Fatal;
    }
    if (q.length && e.pointer() == bus(payload) && e.code() == kCcShortPacket) {
      // Short packet on Data Stage (ISP without IOC): drain Status Stage so
      // its IOC completion does not desynchronize the event ring.
      if (!waitEvent(kTrbTransferEvent, n.slot, e))
        return ReqStatus::Fatal;
      if (((e.d[3] >> 16) & 31u) != kDciControl || e.pointer() != bus(status)) {
        fail(UsbProgress::TransferFailed);
        return ReqStatus::Fatal;
      }
      if (e.code() == kCcSuccess)
        return ReqStatus::Short;
    }
    if (e.code() == kCcStall)
      return ReqStatus::Stalled;
    if (e.code() != kCcSuccess)
      return ReqStatus::DeviceError;
    if (e.pointer() != bus(status)) {
      fail(UsbProgress::TransferFailed);
      return ReqStatus::Fatal;
    }
    return ReqStatus::Ok;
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

  UsbNode *address(unsigned speed, const UsbNode *parent = nullptr, unsigned port = 0)
  {
    using namespace pianousbhost;
    if (speed < kSpeedFull || speed > kSpeedHigh)
      return nullptr;
    Event e;
    if (!command(kTrbEnableSlot, 0, 0, portSlotType(proto, nativeRoot) << 16, e))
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
    n.root = nativeRoot;
    if (parent) {
      n.parent = parent->slot;
      n.port = port;
      n.route = parent->route | (port << (4 * parent->depth));
      n.depth = parent->depth + 1;
      const bool translates = parent->speed == kSpeedHigh && speed != kSpeedHigh;
      n.ttSlot = translates ? parent->slot : parent->ttSlot;
      n.ttPort = translates ? port : parent->ttPort;
    }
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
    update(UsbProgress::DeviceRead);
    return &n;
  }

  // Both boot HID devices and hubs report changes on interrupt-IN endpoints.
  bool configuration(UsbNode &n, unsigned &configurationValue)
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
    n.configMa = 2u * byte(8); // bMaxPower counts 2 mA units on USB 2.
    n.selfPowerCapable = (byte(7) & kConfigSelfPowered) != 0;
    unsigned kind = 0, iface = 0, descriptorBytes = 0;
    bool hubInterface = false;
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
        hubInterface = false;
        descriptorBytes = 0;
        if (!byte(pos + 3)) {
          const unsigned cls = byte(pos + 5), sub = byte(pos + 6), protocol = byte(pos + 7);
          if (cls == kClassHub)
            hubInterface = n.isHub = true;
          if (cls == kClassHid && sub == kSubClassBoot &&
              (protocol == erhaiphysicalhid::kProtocolKeyboard || protocol == erhaiphysicalhid::kProtocolMouse))
            kind = protocol;
        }
      } else if (type == kDescHid && kind == erhaiphysicalhid::kProtocolMouse && len >= 6 &&
                 byte(pos + 5) <= (len - 6) / 3) {
        for (unsigned i = 0; i < byte(pos + 5); ++i)
          if (byte(pos + 6 + i * 3) == kDescHidReport)
            descriptorBytes = word(pos + 7 + i * 3);
      } else if (type == kDescEndpoint && (kind || hubInterface)) {
        if (len < 7)
          return false;
        const unsigned ep = byte(pos + 2);
        const unsigned rawPacket = word(pos + 4);
        const unsigned packet = rawPacket & kEpMaxPacketMask;
        const unsigned extraTx = rawPacket & ~kEpMaxPacketMask;
        const unsigned period = byte(pos + 6);
        if ((ep & kEpDirMask) == kEpDirIn && (ep & kEpNumMask) &&
            (byte(pos + 3) & kEpTypeMask) == kEpTypeInterrupt) {
          const unsigned minPacket = hubInterface ? 1 : erhaiphysicalhid::reportBytes(uint8_t(kind));
          // High-speed endpoints may advertise larger packets than fit in this buffer.
          const unsigned maxPacket = n.speed == kSpeedLow ? kLsMaxIntrPacket : kSlotIntrBufStride;
          if (extraTx || packet < minPacket || packet > maxPacket || n.inputs == kBootInputs) {
            ++progress.unsupported;
            kind = 0;
            hubInterface = false;
            pos += len;
            continue;
          }
          const unsigned dci = 2u * (ep & kEpNumMask) + 1u;
          for (unsigned i = 0; i < n.inputs; ++i)
            if (n.input[i].dci == dci || n.input[i].iface == iface)
              return false;
          if (hubInterface) {
            if (n.statusInput != kBootInputs) return false;
            n.statusInput = n.inputs;
          }
          InputEndpoint &in = n.input[n.inputs++];
          in.iface = uint8_t(iface);
          in.kind = uint8_t(kind);
          in.dci = uint8_t(dci);
          in.packet = uint16_t(packet);
          in.descriptorBytes = uint16_t(descriptorBytes);
          in.interval = encodeInterval(n.speed, period);
          kind = 0;
          hubInterface = false;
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

  bool withinBusBudget(const UsbNode &hub) const
  {
    if (!hub.busPoweredHub) return true;
    if (hub.parent && nodes[hub.parent].busPoweredHub) return false;
    unsigned used = hub.controllerMa > hub.configMa ? hub.controllerMa : hub.configMa;
    for (const auto &child : nodes) {
      if (!child.slot || child.parent != hub.slot) continue;
      if (child.busPoweredHub || child.configMa > kUnitLoadMa) return false;
      used += child.configMa;
    }
    return used <= kFullLoadMa;
  }

  bool hubHasPower(UsbNode &hub)
  {
    const auto read = [&]() {
      return request(hub, {kReqHubIn, kReqGetStatus, 0, 0, 4}) == ReqStatus::Ok &&
             !(h->memRd(data) & kHubOvercurrent);
    };
    if (!read()) return false;
    if (h->memRd(data) & kHubLocalPowerChange) {
      // Clearing the latch can acknowledge a second change as well.
      if (request(hub, {kReqHubOut, kReqClearFeature, 0, 0, 0}) != ReqStatus::Ok || !read())
        return false;
    }
    const bool localPowerLost = h->memRd(data) & kHubLocalPowerLost;
    if (!hub.configMa) return hub.selfPowerCapable && !localPowerLost;
    hub.busPoweredHub = !hub.selfPowerCapable;
    if (hub.selfPowerCapable) {
      // A dock with an optional charger can still power small receivers
      // from USB. Device status says which supply it is using (Table 11-12).
      if (request(hub, {kReqDirIn, kReqGetStatus, 0, 0, 2}) != ReqStatus::Ok) return false;
      hub.busPoweredHub = !(word(0) & 1u);
      if (!hub.busPoweredHub && localPowerLost) return false;
    }
    return withinBusBudget(hub);
  }

  // USB 2.0 chapter 11. Some hubs use one power switch or one overload
  // detector for all ports. Check every port before turning that switch on.
  bool powerHubPorts(UsbNode &hub, uint16_t characteristics)
  {
    const unsigned powerMode = characteristics & kHubPowerModeMask;
    hub.independentPower = powerMode == kHubIndividualPower &&
                           (characteristics & kHubOvercurrentModeMask) == kHubIndividualOvercurrent;
    unsigned enable = 0;
    for (unsigned p = 1; p <= hub.hubPorts; ++p) {
      uint32_t st;
      if (!hubPort(hub, p, st)) return false;
      if (st & (kHubPortOc | kHubPortCOc)) {
        if (!hub.independentPower) return false;
      } else if (!(st & kHubPortPower)) {
        enable |= 1u << p;
      }
    }
    // A port can still report power while the hub's local supply is down.
    if (!hubHasPower(hub)) return false;
    if (!enable || powerMode >= kHubNoPowerSwitch) return true;
    for (unsigned p = 1; p <= hub.hubPorts; ++p)
      if ((enable & (1u << p)) && !hubFeature(hub, p, kHubFeatPortPower, true)) return false;
    return true;
  }

  // The xHCI interval counts 125 microsecond ticks (xHCI 1.2 §6.2.3).
  // The host worker can only sleep for whole milliseconds.
  static unsigned intervalMs(const InputEndpoint &in)
  {
    const unsigned ms = (1u << in.interval) / 8;
    return ms ? ms : 1;
  }

  int32_t send(erhaiphysicalhid::Operation op, const UsbNode &n, const InputEndpoint &in,
               const uint8_t *bytes = nullptr, unsigned length = 0)
  {
    erhaiphysicalhid::Request r;
    r.operation = op;
    r.slot = uint8_t(n.slot);
    r.dci = in.dci;
    r.interfaceNumber = in.iface;
    r.protocol = in.kind;
    r.length = uint8_t(length);
    r.periodMs = uint16_t(intervalMs(in));
    r.bytes = bytes;
    return endpoint(r);
  }

  void removeInput(UsbNode &n, InputEndpoint &in)
  {
    if (!in.announced) return;
    // The HID service keeps any key-up still owed after the endpoint is gone.
    send(erhaiphysicalhid::Remove, n, in);
    in.announced = false;
  }

  void closeInputs(UsbNode &n)
  {
    n.active = false;
    for (unsigned i = 0; i < n.inputs; ++i)
      removeInput(n, n.input[i]);
  }

  // Stop delivering input from this entire branch before waiting on hardware.
  // Disable children before their hub. Only a completed Disable Slot releases its DMA.
  void disconnect(UsbNode &n)
  {
    UsbNode *branch[kNativeSlots] = {&n};
    unsigned count = 1;
    for (unsigned i = 0; i < count; ++i) {
      closeInputs(*branch[i]);
      for (auto &child : nodes)
        if (child.slot && child.parent == branch[i]->slot)
          branch[count++] = &child;
    }
    while (count && usable)
      disableSlot(branch[--count]->slot);
  }

  // Isolate failures on one hub child port so sibling devices keep working.
  bool child(UsbNode &hub, unsigned port)
  {
    hub.waitingPorts &= ~(1u << port);
    uint32_t st = 0;
    if (!hubPort(hub, port, st))
      return false;
    // USB 2.0 §11.24.2.7: each set change bit has a matching C_PORT_* feature.
    const uint32_t before = st;
    for (unsigned f = kHubFeatCConnection; f <= kHubFeatCReset; ++f)
      if ((st & (1u << f)) && !hubFeature(hub, port, f, false))
        return false;
    // A new plug can arrive while the old change bit is still set. Clearing
    // that bit acknowledges both edges, so read the current connection back.
    if ((before >> 16) && !hubPort(hub, port, st))
      return false;
    const bool fault = (before | st) & (kHubPortOc | kHubPortCOc);
    const bool present = (st & kHubPortConn) && (st & kHubPortPower) && !fault;
    for (auto &old : nodes) {
      if (!old.slot || old.parent != hub.slot || old.port != port) continue;
      if (present && (st & kHubPortEnable) && !(st & kHubPortReset) &&
          !((before | st) & (kHubPortCConn | kHubPortCReset)))
        return true; // a status notification for the same enabled device
      disconnect(old);
      if (!usable) return false;
      break;
    }
    if (!present) return !fault || hub.independentPower;
    if (st & kHubPortReset) return true; // the hub will report reset completion
    if (activeSlots() >= rings->l.slots) {
      hub.waitingPorts |= 1u << port;
      return true;
    }
    // USB 2.0 §7.1.7.3 debounce (Linux hub_port_debounce: 100 ms stable within 1500 ms).
    unsigned stableMs = 0;
    for (unsigned totalMs = 0; totalMs < kDebounceTimeoutMs && stableMs < kDebounceStableMs;
         totalMs += kDebounceStepMs) {
      h->sleepMs(kDebounceStepMs);
      if (!hubPort(hub, port, st))
        return false;
      if (st & (kHubPortOc | kHubPortCOc)) return hub.independentPower;
      if (!(st & kHubPortConn) || !(st & kHubPortPower))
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
      if (st & (kHubPortOc | kHubPortCOc)) return hub.independentPower;
      if (!(st & kHubPortConn) || !(st & kHubPortPower) || (st & kHubPortCConn))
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
    UsbNode *n = address(speed, &hub, port);
    if (!n) {
      if (!usable)
        return false;
      ++progress.unsupported;
      return true;
    }
    if (!enumerate(*n)) {
      if (!usable)
        return false;
      disconnect(*n);
      if (!usable) return false;
      ++progress.unsupported;
      return true;
    }
    return true;
  }

  bool enumerate(UsbNode &n)
  {
    unsigned value = 0;
    if (!configuration(n, value))
      return false;
    if (!n.isHub && !n.inputs) {
      n.configMa = kUnitLoadMa; // An unconfigured USB 2 device gets one unit load.
      ++progress.unsupported;
      return true;
    }
    // Check before SET_CONFIGURATION allows the device to draw more current.
    if (n.configMa > kFullLoadMa || (n.parent && !hubHasPower(nodes[n.parent]))) return false;
    // Select configuration value with alt-setting 0 (single-TT on multi-TT hubs).
    if (request(n, {0, kReqSetConfiguration, uint16_t(value), 0, 0}) != ReqStatus::Ok)
      return false;
    unsigned think = 0, powerGood = kHubPowerGoodMinMs;
    uint16_t characteristics = 0;
    if (n.isHub) {
      if (request(n, {kReqHubIn, kReqGetDescriptor, uint16_t(kDescHub << 8), 0, 7}) != ReqStatus::Ok ||
          byte(1) != kDescHub || byte(0) < 7)
        return false;
      n.hubPorts = byte(2);
      if (!n.hubPorts || n.hubPorts > kMaxHubPorts || n.depth >= kMaxHubDepth ||
          n.statusInput == kBootInputs || n.input[n.statusInput].packet < (n.hubPorts + 8) / 8)
        return false;
      characteristics = word(3);
      n.controllerMa = byte(6); // bHubContrCurrent, USB 2.0 Table 11-13.
      if (n.speed == kSpeedHigh)
        think = (characteristics >> 5) & 3u;
      // The hub reports its power-on delay in 2 ms units (USB 2.0 §11.23.2.1).
      const unsigned descPowerMs = 2u * byte(5);
      if (descPowerMs > powerGood)
        powerGood = descPowerMs;
    }
    if (!configure(n, think))
      return false;
    for (unsigned i = 0; i < n.inputs; ++i) {
      if (i == n.statusInput) continue;
      InputEndpoint &in = n.input[i];
      if (in.descriptorBytes && in.descriptorBytes <= kControlBytes) {
        const ReqStatus desc = request(n, {kReqIfaceIn, kReqGetDescriptor, uint16_t(kDescHidReport << 8),
                                           in.iface, in.descriptorBytes});
        if (desc == ReqStatus::Fatal || desc == ReqStatus::DeviceError ||
            (desc == ReqStatus::Stalled && !resetControlEndpoint(n)))
          return false;
        if (desc == ReqStatus::Ok)
          in.mouse = MouseReport::parse(in.descriptorBytes, in.packet, [this](unsigned i) { return byte(i); });
      }
      ReqStatus protoRc = request(n, {kReqClassIfaceOut, kReqHidSetProtocol,
                                      in.mouse.bytes ? kHidReportProtocol : kHidBootProtocol, in.iface, 0});
      if (protoRc == ReqStatus::Stalled && in.mouse.bytes) {
        if (!resetControlEndpoint(n)) return false;
        in.mouse = {};
        protoRc = request(n, {kReqClassIfaceOut, kReqHidSetProtocol, kHidBootProtocol, in.iface, 0});
      }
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
      update(UsbProgress::InterfaceReady);
    }
    if (!n.isHub)
      return true;
    update(UsbProgress::HubConfigured);
    if (!powerHubPorts(n, characteristics))
      return false;
    h->sleepMs(powerGood);
    if (!hubHasPower(n)) return false;
    for (unsigned p = 1; p <= n.hubPorts; ++p)
      if (!child(n, p))
        return false;
    return true;
  }

  bool submitInput(const UsbNode &n, InputEndpoint &in)
  {
    using namespace pianousbhost;
    if (!online()) return false;
    const uint32_t at =
        submitTransferTrb(in.pipe, bus(in.buffer), in.packet, trbTypeField(kTrbNormal) | kTrbIoc | kTrbIsp);
    in.pending = at;
    in.armed = true;
    ring(n.slot, in.dci);
    if (in.kind) ++progress.submitted;
    return true;
  }

  void deliverInput(const UsbNode &n, const InputEndpoint &in, unsigned actual)
  {
    unsigned length = in.mouse.bytes ? in.mouse.bytes : erhaiphysicalhid::reportBytes(in.kind);
    const unsigned copied = actual < length ? actual : length;
    uint8_t raw[kSlotIntrBufStride], pointer[erhaiphysicalhid::kPointerBytes];
    h->memBarrier();
    for (unsigned i = 0; i < copied; i += 4) {
      const uint32_t v = h->memRd(in.buffer + i);
      for (unsigned j = 0; j < 4 && i + j < copied; ++j)
        raw[i + j] = uint8_t(v >> (j * 8));
    }
    using Input = MouseReport::Input;
    Input state = copied < length ? Input::Short : Input::Complete;
    const uint8_t *report = raw;
    if (in.mouse.bytes) {
      state = in.mouse.decode(raw, copied, pointer);
      report = pointer;
      length = sizeof(pointer);
    }
    if (state == Input::Short)
      ++progress.shortReports;
    else if (state == Input::Complete && !send(erhaiphysicalhid::Input, n, in, report, length))
      ++progress.completed;
  }

  bool completeInterrupt(const Event &e)
  {
    using namespace pianousbhost;
    if (e.type() != kTrbTransferEvent || !e.slot() || e.slot() > rings->l.slots)
      return fail(UsbProgress::TransferFailed);
    UsbNode &n = nodes[e.slot()];
    const unsigned dci = (e.d[3] >> 16) & 31u;
    for (unsigned i = 0; i < n.inputs; ++i) {
      InputEndpoint &in = n.input[i];
      if (in.dci != dci) continue;
      if (!in.armed || e.pointer() != bus(in.pending))
        break;
      in.armed = false;
      if (!n.active) return true; // a completion already queued when the device left
      const bool ok = e.code() == kCcSuccess || e.code() == kCcShortPacket;
      const unsigned remaining = e.d[2] & 0xffffffu;
      if (ok && remaining > in.packet) break;
      if (i == n.statusInput) {
        // USB 2.0 §11.12.4: bit zero is the hub and bit p is port p.
        // Keep this buffer off the ring until its change bits are acknowledged.
        n.statusFailed = !ok;
        n.changedPorts = 0;
        if (ok && in.packet > remaining) {
          h->memBarrier();
          const unsigned mask = in.packet - remaining == 1 ? 0xffu : 0xffffu;
          n.changedPorts = uint16_t(h->memRd(in.buffer) & mask);
        }
        hubWork = true;
      } else if (ok) {
        deliverInput(n, in, in.packet - remaining);
        return submitInput(n, in);
      } else {
        removeInput(n, in);
      }
      return true;
    }
    return fail(UsbProgress::TransferFailed);
  }

  bool activateInputs()
  {
    if (!online()) return false;
    // A hub can lose its local supply while its children are being reset.
    // Check the supply path before making any newly found input visible.
    unsigned checkHubs = 0;
    for (const auto &n : nodes) {
      if (!n.slot || n.active || !n.inputs) continue;
      for (unsigned hub = n.hubPorts ? n.slot : n.parent; hub; hub = nodes[hub].parent)
        checkHubs |= 1u << hub;
    }
    for (unsigned depth = 0; checkHubs && depth < kMaxHubDepth; ++depth) {
      for (auto &hub : nodes) {
        if (!hub.slot || hub.depth != depth || !(checkHubs & (1u << hub.slot))) continue;
        checkHubs &= ~(1u << hub.slot);
        if (!hubHasPower(hub) && !retireHub(hub)) return false;
      }
    }
    progress.devices = progress.hubs = progress.keyboards = progress.mice = 0;
    bool listening = false;
    for (auto &n : nodes) {
      if (!n.slot) continue;
      ++progress.devices;
      if (n.hubPorts) ++progress.hubs;
      for (unsigned i = 0; i < n.inputs; ++i) {
        InputEndpoint &in = n.input[i];
        if (i == n.statusInput) {
          if (!n.active && !submitInput(n, in)) return false;
          continue;
        }
        if (in.kind == erhaiphysicalhid::kProtocolKeyboard) ++progress.keyboards;
        else ++progress.mice;
        if (!n.active) {
          if (send(erhaiphysicalhid::Publish, n, in) == 0) {
            in.announced = true;
            if (!submitInput(n, in)) return false;
          } else {
            ++progress.unsupported;
          }
        }
        listening |= in.announced;
      }
      n.active = true;
    }
    if (!online()) return false;
    if ((progress.keyboards || progress.mice) && !listening)
      return fail(UsbProgress::InputUnavailable);
    update(UsbProgress::Polling);
    return true;
  }

  bool hubChanges(UsbNode &hub)
  {
    if (hub.statusFailed) return false;
    if ((hub.changedPorts & 1u) && !hubHasPower(hub)) return false;
    for (unsigned port = 1; port <= hub.hubPorts; ++port)
      if ((hub.changedPorts & (1u << port)) && !child(hub, port))
        return false;
    return true;
  }

  bool retireHub(UsbNode &n)
  {
    if (!usable) return false;
    if (!n.parent) return fail(UsbProgress::HubFailed);
    disconnect(n);
    return usable;
  }

  bool serviceHubChanges()
  {
    hubWork = false;
    // A parent may report that a whole hub left. Handle that before asking
    // the missing hub about a change it reported just before unplug.
    for (unsigned depth = 0; depth < kMaxHubDepth; ++depth) {
      for (auto &n : nodes) {
        if (!n.active || !n.hubPorts || n.depth != depth) continue;
        InputEndpoint &status = n.input[n.statusInput];
        if (status.armed) continue;
        if (hubChanges(n)) {
          if (!submitInput(n, status)) return false;
        } else if (!retireHub(n)) return false;
      }
    }
    // A single bitmap may announce a new receiver before the port that frees
    // its slot. Revisit the waiting ports after processing the removals.
    for (auto &n : nodes) {
      for (unsigned p = 1; n.waitingPorts && p <= n.hubPorts; ++p) {
        if (!(n.waitingPorts & (1u << p))) continue;
        if (activeSlots() >= rings->l.slots) return activateInputs();
        if (!child(n, p) && !retireHub(n)) return false;
      }
    }
    return activateInputs();
  }

  bool checkRoot()
  {
    using namespace pianousbhost;
    if (!controllerReady()) return false;
    for (unsigned p = 1; p <= proto.maxPorts; ++p) {
      if (portMajor(proto, p) != 2) continue;
      const uint32_t state = h->rd(portscAt(*x, p));
      if (state == ~0u || (state & (kPortOca | kPortOcc))) return fail(UsbProgress::RootResetFailed);
      if (!(state & kPortCcs)) continue;
      if (nativeRoot) return fail(UsbProgress::AmbiguousRoot);
      nativeRoot = p;
      progress.root = p;
      progress.rootBefore = state;
    }
    // Type-C can be ready before the hub connects its USB data lines.
    // Leave the host running. Its normal service loop will see the connection.
    if (!nativeRoot) {
      Event e;
      for (unsigned i = 0; i < rings->l.evtTrbs && nextEvent(*h, *rings, e); ++i) {
        ackEvents(*h, *x, *rings);
        if (e.type() != kTrbPortStatusChange) return fail(UsbProgress::TransferFailed);
      }
      return true;
    }
    uint32_t rootState = progress.rootBefore;
    const bool alreadyEnabled =
        (rootState & (kPortPp | kPortCcs | kPortPed)) == (kPortPp | kPortCcs | kPortPed) &&
        !(rootState & (kPortOca | kPortOcc | kPortCsc | kPortPr | kPortWpr));
    if (!alreadyEnabled) {
      const auto supply = [](void *self) { return static_cast<NativeUsb2 *>(self)->supplyReady(); };
      const PortResetResult reset = portReset(*h, proto, nativeRoot, kHubResetTimeoutMs, supply, this);
      rootState = reset.after;
      if (!reset.ok) {
        progress.rootAfter = rootState;
        if (reset.disconnected) {
          // No device owns a slot yet. The same powered port can see a new plug.
          nativeRoot = progress.root = 0;
          return true;
        }
        return fail(UsbProgress::RootResetFailed);
      }
    }
    progress.rootAfter = rootState;
    if (!online())
      return false;
    update(UsbProgress::PortEnabled);

    UsbNode *root = address(portSpeed(rootState));
    if (!root)
      return fail(UsbProgress::CommandFailed);
    if (!enumerate(*root)) {
      const bool rootHub = root->isHub;
      disconnect(*root);
      return fail(rootHub ? UsbProgress::HubFailed : UsbProgress::InvalidDescriptor);
    }
    return activateInputs();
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
    hubWork = false;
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
    update(UsbProgress::Protocols);

    return checkRoot();
  }

  void closeInputs()
  {
    if (!rings || !endpoint)
      return;
    for (auto &n : nodes)
      closeInputs(n);
    usable = false;
  }

  unsigned pollPeriodMs(unsigned healthPeriodMs) const
  {
    unsigned ms = healthPeriodMs;
    for (const auto &n : nodes) {
      if (!n.active) continue;
      for (unsigned i = 0; i < n.inputs; ++i) {
        if (i != n.statusInput && !n.input[i].announced) continue;
        const unsigned period = intervalMs(n.input[i]);
        if (period < ms) ms = period;
      }
    }
    return ms;
  }

  bool poll()
  {
    using namespace pianousbhost;
    if (!nativeRoot) return checkRoot();
    if (!online())
      return false;
    Event e;
    // A busy receiver can refill the ring as we drain it. Give pending hub
    // changes a turn after at most one event ring of completions.
    for (unsigned i = 0; i < rings->l.evtTrbs && nextEvent(*h, *rings, e); ++i) {
      ackEvents(*h, *x, *rings);
      if (e.type() == kTrbPortStatusChange) {
        if (!online())
          return false;
        continue;
      }
      progress.cc = e.code();
      progress.lastType = e.type();
      if (!completeInterrupt(e)) return false;
    }
    return !hubWork || serviceHubChanges();
  }
};

} // namespace erhaiphysical
