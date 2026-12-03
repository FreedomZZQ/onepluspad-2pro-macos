// SPDX-License-Identifier: BSD-2-Clause-Patent
// PMIC GLINK client for the Qualcomm OPLUS battery manager, UCSI PPM, and USBC_PAN port notifications.
// The ADSP service owns the DSP, transport, and charger-domain discovery.
#include "PowerSource.h"
#include "ErhaiPowerBoard.h"
#include "PianoAdspContract.h"
#include "UsbcObservation.h"
#include "PortEvents.h"
#include "UsbcPan.h"
#include "ChargeModel.h"
#include "OtgPower.h"
#include "ErhaiUsbSupply.h"
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSDictionary.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <pexpert/pexpert.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <kern/thread.h>

namespace erhaipower {
constexpr uint32_t pdUp = 0x1fffffff;
constexpr unsigned slots = 32;
struct Frame {
    uint32_t epoch, pd, size;
    uint8_t bytes[PIANO_CONTRACT_REQUEST_MAX];
};
struct Runtime {
    IOService *service;
    PianoAdspChannel *channel;
    IOLock *lock;
    bool registered, up, wake;
    uint32_t epoch, head, count, dropped;
    Frame inbox[slots];
};
static Runtime runtime;
static bool portEvents;
static bool otgEnabled;
static bool otgStopping;
static bool otgActive;
static unsigned chargeLimit;
static bool pdStop;
static uint64_t asleep;            // s2idle time; the charge model runs on awake time
static IOPMDriverAssertionID awake; // held while the AP supervises a charge
static uint64_t relinkAt, relinkMs; // UCSI quarantine recovery
static uint32_t relinks;
static IOLock *snapshotLock;
static PianoUsbcObservation observation;
static uint32_t observationGeneration;
static uint32_t observationPD;
static uint32_t observationEpoch;
static uint64_t observedSupply;

extern "C" uint64_t erhai_usb_supply_observation(PianoUsbcObservation *out) {
    IOLock *lock = __atomic_load_n(&snapshotLock, __ATOMIC_ACQUIRE);
    *out = {};
    if (!lock) return 0;
    uint32_t pd;
    if (piano_qrtr_charger_pd(&pd) != pdUp) return 0;
    IOLockLock(lock);
    uint64_t supply = 0;
    if (runtime.up && runtime.epoch == observationEpoch && pd == observationPD) {
        *out = observation;
        if (!__atomic_load_n(&otgStopping, __ATOMIC_ACQUIRE)) supply = observedSupply;
    }
    IOLockUnlock(lock);
    return supply;
}

extern "C" void piano_usbc_observation(PianoUsbcObservation *out) {
    (void)erhai_usb_supply_observation(out);
}

static uint64_t uptimeMs() {
    uint64_t ns;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000;
}
static void signal() {
    runtime.wake = true;
    IOLockWakeup(runtime.lock, &runtime.wake, true);
}
static void link(void *, int up) {
    IOLockLock(runtime.lock);
    if (runtime.up != bool(up)) { runtime.up = up; ++runtime.epoch; observedSupply = 0; }
    signal();
    IOLockUnlock(runtime.lock);
}
static uint32_t otgNotification(const uint8_t *data, uint32_t size) {
    if (size != 16 || pbat_le32(data) != PBM_OWNER || pbat_le32(data + 4) != PBM_TYPE_NOTIFY ||
        pbat_le32(data + 8) != PBM_OP_NOTIFY) return 0;
    return pbat_le32(data + 12);
}
static void receive(void *, const uint8_t *bytes, uint32_t size) {
    if (!bytes || size < 12 || size > sizeof(Frame::bytes)) return;
    uint32_t owner = pbat_le32(bytes), generation;
    if ((owner != PBM_OWNER && owner != PIANO_CONTRACT_OWNER && !(portEvents && owner == USBC_PAN_OWNER)) ||
        piano_qrtr_charger_pd(&generation) != pdUp) return;
    IOLockLock(runtime.lock);
    if (runtime.up && runtime.count < slots) {
        // Withdraw host supply token immediately on OTG disable before the worker drains replies.
        if (otgNotification(bytes, size) == PBM_NOTIF_OPLUS_OTG_DISABLE) observedSupply = 0;
        Frame &f = runtime.inbox[(runtime.head + runtime.count++) % slots];
        f.epoch = runtime.epoch; f.pd = generation; f.size = size;
        memcpy(f.bytes, bytes, size);
    } else {
        ++runtime.dropped;
        observedSupply = 0;
    }
    signal();
    IOLockUnlock(runtime.lock);
}

struct Session {
    uint32_t epoch, pd, completed, decided, decideAfter, setDone;
    // The slow fields are read once a minute; the last good value stands.
    bool cyclesKnown, authKnown;
    int32_t cycles, auth, hmac;
    bool ready, subscribe, awaitingSubscription, readingPdos, attemptedPdos, firstQuery;
    uint64_t deadline, refresh, slowRefresh, contractRefresh;
    PbmState battery;
    PianoChargeContract contract;
    UsbcPanState port;
    ChargeModel model;
    OtgPower otg;
};
static Session session;

static void flag(const char *key, bool value) {
    runtime.service->setProperty(key, value ? kOSBooleanTrue : kOSBooleanFalse);
}
static void number(const char *key, uint64_t value, unsigned bits = 32) {
    runtime.service->setProperty(key, value, bits);
}
static void publishOtg() {
    const OtgPower &o = session.otg;
    flag("OTGDetectionArmed", o.switchEnabled);
    flag("OTGRequested", o.requested);
    flag("OTGSupplyOnAccepted", o.vbusOn);
    flag("OTGOffRequired", o.mustTurnOff);
    number("OTGNotifications", o.notifications);
    number("OTGLastNotification", o.lastNotification);
    number("OTGPendingAction", o.pending);
    number("OTGLastAction", o.lastAction);
    number("OTGLastResult", uint64_t(int64_t(o.lastResult)), 64);
}
static void clearMeasurements();
static void connector(uint64_t now);
static Facts facts(uint64_t now);
static void reset(uint32_t epoch, uint32_t pd, bool ready) {
    ChargeModel model = session.model;
    OtgPower otg = session.otg;
    // A new charger service generation cleared the firmware's own state; a
    // rebuilt channel only lost the replies in flight.
    const bool firmwareRestarted = pd != session.pd;
    if (firmwareRestarted) model.firmwareReset();
    else model.transportReset();
    otg.reset(firmwareRestarted);
    bzero(&session, sizeof(session));
    session.model = model;
    session.otg = otg;
    session.otg.boostMa = ERHAI_OTG_BOOST_MA;
    relinkAt = 0;
    IOLockLock(runtime.lock);
    observedSupply = 0;
    observation = {};
    IOLockUnlock(runtime.lock);
    if (otgEnabled) publishOtg();
    session.epoch = epoch; session.pd = pd; session.ready = ready;
    erhai_battery_init(&session.battery);
    piano_contract_init(&session.contract);
    piano_contract_allow_firmware_pdos(&session.contract, 1);
    piano_contract_link(&session.contract, ready);
    session.contract.connector = ERHAI_UCSI_CONNECTOR;
    session.port.enable = ready && portEvents;
    ++observationGeneration;
    session.subscribe = ready; session.firstQuery = true;
    flag("ChargerServiceReady", ready);
    flag("TelemetryValid", false);
    flag("ConnectorStatusKnown", false); flag("AdapterContractKnown", false);
    number("ChannelGeneration", epoch); number("ChargerGeneration", pd);
    number("BatteryFieldsValid", 0);
    clearMeasurements(); connector(uptimeMs());
    flag("FirstQueryQueued", false); flag("FirstScalarReply", false);
    runtime.service->removeProperty("LastValidSampleUptimeMS");
    invalidate();
}
static void field(const char *name, int f, bool isSigned = false) {
    const PbmState &b = session.battery;
    if (!pagani_bm_has(&b, f)) { runtime.service->removeProperty(name); return; }
    if (isSigned) number(name, (uint64_t)(int64_t)b.value[f], 64);
    else number(name, (uint32_t)b.value[f]);
}
static const struct { const char *name; int id; bool signedValue; } measurements[] = {
    {"PackCapacityHundredthPercent", PbmCapacity, false},
    {"PackVoltageUV", PbmVoltage, false},
    {"PackDischargeCurrentUA", PbmCurrent, true},
    {"PackChargeCounterUAH", PbmChargeCounter, false},
    {"PackTemperatureCentiC", PbmTemperature, true},
    {"BatteryStatus", PbmStatus, false},
    {"BatteryHealth", PbmHealth, false},
    {"ChargeType", PbmChargeType, false},
    {"ChargingEnabled", PbmChargeEnable, false},
    {"ExternalOnline", PbmUsbOnline, false},
    {"VBUSMicrovolts", PbmUsbVoltage, false},
    {"IBUSMicroamps", PbmUsbCurrent, true},
    {"USBCurrentMaxUA", PbmUsbCurrentMax, false},
    {"USBInputLimitRaw", PbmUsbInputLimit, false},
    {"USBType", PbmUsbType, false},
    {"USBAdapterType", PbmUsbAdapter, false},
    {"USBRealType", PbmUsbRealType, false},
    {"FirmwareChargeLimitUA", PbmChargeLimit, false},
};
static void clearMeasurements() {
    for (const auto &f : measurements) runtime.service->removeProperty(f.name);
    runtime.service->removeProperty("NetChargeCurrentUA");
}
static void connector(uint64_t now) {
    PianoChargeContract &c = session.contract;
    bool status = piano_contract_status_fresh(&c, now);
    bool known = piano_contract_fresh(&c, now);
    flag("ConnectorStatusKnown", status); flag("AdapterContractKnown", known);
    number("SourcePDOOrigin", c.pdo_origin); number("UCSIStage", c.stage); number("UCSIError", (uint32_t)c.last_error);
    number("UCSITimeouts", c.timeouts); number("UCSIReadReplies", c.read_replies);
    number("UCSIStatusUptimeMS", c.updated_ms, 64);
    if (status) {
        flag("USBConnected", c.connected); flag("USBSink", c.connected && c.sink);
        number("USBPowerOperationMode", (c.status_flags >> 16) & 7);
        number("ActiveRDO", c.rdo);
    } else {
        const char *keys[] = {"USBConnected", "USBSink", "USBPowerOperationMode", "ActiveRDO"};
        for (const char *key : keys)
            runtime.service->removeProperty(key);
    }
    if (known) {
        number("ContractMillivolts", c.mv); number("ContractMilliamps", c.ma);
        number("ContractPDOPosition", c.object);
    } else {
        runtime.service->removeProperty("ContractMillivolts"); runtime.service->removeProperty("ContractMilliamps");
        runtime.service->removeProperty("ContractPDOPosition");
    }
    if (status && c.pdos)
        runtime.service->setProperty("SourcePDOs", c.source_pdo, c.pdos*sizeof(c.source_pdo[0]));
    else runtime.service->removeProperty("SourcePDOs");
}
static void sample(uint64_t now) {
    PbmState &b = session.battery;
    number("BatteryFieldsValid", b.valid); number("RefreshCycles", b.cycles_done);
    number("BatteryReplies", b.responses); number("BatteryErrors", b.errors);
    number("BatteryTimeouts", b.timeouts); number("IgnoredBatteryMessages", b.ignored);
    flag("NotificationAcknowledged", b.enabled); number("Notifications", b.notifications);
    for (const auto &f : measurements) field(f.name, f.id, f.signedValue);
    if (pagani_bm_has(&b, PbmCurrent)) number("NetChargeCurrentUA", -(int64_t)b.value[PbmCurrent], 64);
    else runtime.service->removeProperty("NetChargeCurrentUA");
    connector(now);
    const ChargeModel &m = session.model;
    const Levers::Applied &enable = m.levers.applied[ChgEn];
    ChargeView view;
    view.supervised = m.online && m.cell.phase != Cell::Off;
    view.full = m.full();
    view.enabled = enable.known ? enable.value == 1 : !pagani_bm_has(&b, PbmChargeEnable) || b.value[PbmChargeEnable];
    view.raised = m.raised(facts(now));
    view.mv = m.fixedMv; view.ma = m.supply.lockedUA / 1000;
    bool valid = publish(runtime.service, b, session.contract, view, now);
    flag("TelemetryValid", valid);
    number("LastRefreshUptimeMS", now, 64);
    if (valid) {
        number("LastValidSampleUptimeMS", now, 64);
    }
}

static void dispatch(const Frame &f, uint64_t now) {
    if (f.epoch != session.epoch || f.pd != session.pd || !session.ready) return;
    PianoChargeContract &c = session.contract;
    if (pbat_le32(f.bytes) == USBC_PAN_OWNER) {
        if (usbc_pan_receive(&session.port, f.bytes, f.size) == UsbcPanNotified) {
            piano_contract_refresh(&c);
            piano_port_publish(f.bytes, f.size);
        }
        return;
    }
    if (pbat_le32(f.bytes) == PIANO_CONTRACT_OWNER) {
        int change = piano_contract_receive(&c, now, f.bytes, f.size);
        if (change == 2 && c.valid && !(c.features & 16u) && c.pdos)
            c.pdo_origin = PIANO_CONTRACT_PDO_FIRMWARE;
        if (change == 2 || change < 0) connector(now);
    } else if (pbat_le32(f.bytes+8) == ERHAI_READ_PDOS) {
        if (session.readingPdos) {
            session.readingPdos = false;
            if (c.stage == PianoContractVerify && !c.wire)
                c.stage_pdos = erhai_source_pdos(f.bytes, f.size, c.stage_pdo);
        }
    } else {
        PbmState &b = session.battery;
        uint32_t responses = b.responses;
        int result = erhai_battery_receive(&b, f.bytes, f.size);
        if (otgEnabled && result == PbmNotified && session.otg.notify(b.last_notification)) {
            piano_contract_refresh(&c);
            publishOtg();
        }
        if (result == PbmEnabled) session.awaitingSubscription = false;
        if (!responses && b.responses) {
            flag("FirstScalarReply", true); number("FirstReplyUptimeMS", now, 64);
            number("FirstReplyProperty", pbat_le32(f.bytes+12)); number("FirstReplyResult", pbat_le32(f.bytes+20));
        }
    }
}

static Facts facts(uint64_t now) {
    const PbmState &b = session.battery;
    const PianoChargeContract &c = session.contract;
    const int32_t *v = b.value;
    auto has = [&](int field) { return pagani_bm_has(&b, field) != 0; };
    Facts f;
    Session &s = session;
    if (has(PbmCycles)) { s.cycles = v[PbmCycles]; s.cyclesKnown = true; }
    if (has(PbmAuth) && has(PbmHmac)) { s.auth = v[PbmAuth]; s.hmac = v[PbmHmac]; s.authKnown = true; }
    // qcom_battmgr_buck_read: no voltage, an impossible capacity or the
    // firmware's invalid current is no sample.
    f.battery.known = has(PbmVoltage) && has(PbmCurrent) && has(PbmTemperature) && has(PbmCapacity) &&
        s.cyclesKnown && s.authKnown &&
        v[PbmVoltage] > 0 && v[PbmCapacity] >= 0 && v[PbmCapacity] <= 10000 && v[PbmCurrent] != INT32_MIN;
    f.battery.mv = v[PbmVoltage] / 1000;
    f.battery.ma = -v[PbmCurrent] / 1000;            // the firmware reports discharge positive
    f.battery.temp = v[PbmTemperature] / 10;         // 0.01 C
    f.battery.capacity = uint32_t(v[PbmCapacity]);
    f.battery.cycles = s.cycles;
    f.battery.qualified = s.auth == 1 && s.hmac == 1;
    f.battery.enableKnown = has(PbmChargeEnable); f.battery.enable = uint32_t(v[PbmChargeEnable]);
    f.battery.fccKnown = has(PbmChargeLimit); f.battery.fccUA = uint32_t(v[PbmChargeLimit]);
    f.battery.fccMaxKnown = has(PbmChargeLimitMax) && v[PbmChargeLimitMax] > 0;
    f.battery.fccMaxUA = uint32_t(v[PbmChargeLimitMax]);
    f.usb.known = has(PbmUsbOnline) && has(PbmUsbVoltage) && has(PbmUsbAdapter) && has(PbmUsbInputLimit);
    f.usb.online = v[PbmUsbOnline] != 0;
    f.usb.vbusUV = uint32_t(v[PbmUsbVoltage]);
    f.usb.adapterType = uint32_t(v[PbmUsbAdapter]);
    f.usb.iclUA = uint32_t(v[PbmUsbInputLimit]);
    f.port.known = piano_contract_status_fresh(&c, now);
    if (f.port.known) {
        f.port.connected = c.connected; f.port.sink = c.sink; f.port.pd = c.pd;
        f.port.pdos = c.pdos < 7 ? c.pdos : 7;
        for (unsigned i = 0; i < f.port.pdos; ++i) f.port.pdo[i] = c.source_pdo[i];
    }
    f.limit = __atomic_load_n(&chargeLimit, __ATOMIC_RELAXED);
    f.stop = __atomic_load_n(&pdStop, __ATOMIC_RELAXED) || (otgEnabled && session.otg.pauseCharging());
    return f;
}

static void applied(OSDictionary *d, const char *key, Lever lever) {
    const Levers::Applied &a = session.model.levers.applied[lever];
    if (!a.known) return;
    if (OSNumber *n = OSNumber::withNumber(a.value, 32)) { d->setObject(key, n); n->release(); }
}
static void telemetry(uint64_t clock) {
    const ChargeModel &m = session.model;
    OSDictionary *d = OSDictionary::withCapacity(14);
    if (!d) return;
    auto put = [&](const char *key, uint64_t value) {
        if (OSNumber *n = OSNumber::withNumber(value, 64)) { d->setObject(key, n); n->release(); }
    };
    put("Path", m.supply.path);
    put("PathReason", m.supply.reason);
    put("CellPhase", m.cell.phase);
    d->setObject("Held", m.held ? kOSBooleanTrue : kOSBooleanFalse);
    applied(d, "ChargeEnable", ChgEn); applied(d, "FloatMV", Fv); applied(d, "ChargeUA", Fcc);
    applied(d, "FullPara", FullPara); applied(d, "SetFull", SetFull);
    applied(d, "InputLimitUA", Icl); applied(d, "PDOMV", Pdo);
    put("BackoffMS", m.supply.backoffUntil > clock ? m.supply.backoffUntil - clock : 0);
    put("Rearms", m.cell.rearms);
    put("LastWriteProperty", leverAddress[m.last.lever].property);
    put("LastWriteValue", m.last.value);
    put("LastWriteResult", uint32_t(m.lastResult));
    put("UCSITimeouts", session.contract.timeouts);
    put("UCSIRelinks", relinks);
    d->setObject("UCSIQuarantined", session.contract.quarantined ? kOSBooleanTrue : kOSBooleanFalse);
    runtime.service->setProperty("ChargeModel", d);
    d->release();
}

/* Hold the system awake while the AP supervises a charge: asleep, nothing
 * ends it at full or follows the temperature regions. A CPU assertion makes
 * IOPMrootDomain cancel any sleep transition (checkSystemCanSleep:
 * kPMCPUAssertion), lid sleep included, and stay in dark wake instead. A
 * computer port, a full or held battery do not need it. */
static void keepAwake(bool want) {
    IOPMrootDomain *root = IOService::getPMRootDomain();
    if (!root || want == (awake != 0)) return;
    if (want) awake = root->createPMAssertion(kIOPMDriverAssertionCPUBit, kIOPMDriverAssertionLevelOn,
                                              runtime.service, "org.erhai.driver.ErhaiPower.charging");
    else { root->releasePMAssertion(awake); awake = 0; }
}

/* One decision per finished battery manager cycle, never with a write in
 * flight, and only on a cycle that started after the last write ended. */
static void charge(uint64_t now) {
    Session &s = session;
    PbmState &b = s.battery;
    ChargeModel &m = s.model;
    const uint64_t clock = now - asleep;
    if (b.last_set_done != s.setDone) {
        s.setDone = b.last_set_done;
        const PbmSet &w = b.last_set;
        const LeverAddress &a = leverAddress[m.levers.pending.lever];
        const bool ours = m.levers.inFlight && w.tag == m.levers.pending.lever + 1 &&
            w.opcode == a.opcode && w.property == a.property && w.value == m.levers.pending.value;
        if (ours) m.ack(b.last_set_result, clock);
        s.decideAfter = b.cycles_done + (b.refresh_wanted ? 2 : 1);
    }
    if (otgEnabled && (s.otg.mustTurnOff || s.otg.pending != OtgIdle)) return;
    if (m.levers.inFlight || b.queued || b.set_in_flight || s.readingPdos ||
        b.cycles_done == s.decided || b.cycles_done < s.decideAfter) return;
    s.decided = b.cycles_done;
    const Facts f = facts(now);
    const Write w = m.decide(f, clock);
    if (w.valid) {
        const LeverAddress &a = leverAddress[w.lever];
        if (pagani_bm_set(&b, a.opcode, a.property, w.value, w.lever + 1u)) m.ack(-1, clock);
    }
    keepAwake(!f.stop && m.online && !classify(f, m.fixedMv).computerPort && !m.full() && !m.held);
    telemetry(clock);
}

static void pump(uint64_t now) {
    Session &s = session;
    PbmState &b = s.battery;
    PianoChargeContract &c = s.contract;
    uint8_t bytes[PIANO_CONTRACT_REQUEST_MAX];
    if (portEvents) {
        uint8_t pending = s.port.pending;
        uint8_t enable = s.port.enable;
        unsigned n = usbc_pan_next(&s.port, bytes);
        if (n && piano_adsp_send(runtime.channel, bytes, n)) {
            s.port.in_flight = 0;
            s.port.pending = pending;
            s.port.enable = enable;
        }
    }
    if (s.subscribe) {
        unsigned size = pagani_bm_enable_request(bytes);
        if (piano_adsp_send(runtime.channel, bytes, size)) return;
        s.subscribe = false; s.awaitingSubscription = true; s.deadline = now + 1000;
    }
    if (s.awaitingSubscription) {
        if (now < s.deadline) return;
        s.awaitingSubscription = false;
    }
    if (now >= s.refresh || !pagani_bm_has(&b, PbmDesign) || !pagani_bm_has(&b, PbmFull)) {
        bool slow = now >= s.slowRefresh || !pagani_bm_has(&b, PbmDesign) || !pagani_bm_has(&b, PbmFull);
        pagani_bm_refresh(&b, slow);
        // Online, the cell supervisor counts in the vendor's COUNT_TIMELIMIT.
        const bool online = pagani_bm_has(&b, PbmUsbOnline) && b.value[PbmUsbOnline];
        // Waiting for VBUS after the 9 V request, look every second.
        s.refresh = now + (s.model.rising(facts(now)) ? 1000 : online ? cellPeriodMs : 5000);
        if (slow) s.slowRefresh = now + 60000;
    }
    if (now >= s.contractRefresh) {
        piano_contract_refresh(&c); s.contractRefresh = now + 5000;
    }
    /* One UCSI transport timeout quarantines the contract until the link is
     * rebuilt. Rebuild it 30 s later, then at doubling intervals up to 8 min
     * while it keeps failing. */
    if (c.quarantined) {
        if (!relinkAt) {
            relinkMs = relinkMs ? (relinkMs * 2 < 480000 ? relinkMs * 2 : 480000) : 30000;
            relinkAt = now + relinkMs;
        }
        if (now >= relinkAt) {
            piano_contract_link(&c, true);
            c.connector = ERHAI_UCSI_CONNECTOR;
            ++relinks; relinkAt = 0;
        }
    } else if (piano_contract_status_fresh(&c, now)) relinkMs = 0;
    if (now >= s.deadline) {
        if (s.readingPdos) s.readingPdos = false;
        else if (pagani_bm_busy(&b)) pagani_bm_timeout(&b);
    }
    if (otgEnabled && s.otg.complete(b)) publishOtg();
    if (b.cycles_done != s.completed) { s.completed = b.cycles_done; sample(now); }
    charge(now);
    /* If UCSI lacks GET_PDOS, read the board's source objects between two
     * agreeing connector-status replies. Keep the battery owner serialized. */
    bool verify = c.stage == PianoContractVerify && !c.wire && !c.in_flight && !(c.features & 16u);
    if (!verify) s.attemptedPdos = false;
    if (verify && !s.attemptedPdos && !pagani_bm_busy(&b) && !(otgEnabled && s.otg.mustTurnOff)) {
        pbat_put32(bytes, PBM_OWNER); pbat_put32(bytes+4, PBM_TYPE_REQUEST);
        pbat_put32(bytes+8, ERHAI_READ_PDOS); pbat_put32(bytes+12, 512);
        s.attemptedPdos = true;
        if (!piano_adsp_send(runtime.channel, bytes, 16)) {
            s.readingPdos = true; s.deadline = now + 1000;
        }
    }
    if (!s.readingPdos && (!verify || s.attemptedPdos)) {
        unsigned n = piano_contract_next(&c, now, bytes);
        if (n && piano_adsp_send(runtime.channel, bytes, n)) piano_contract_timeout(&c, now);
    }
    if (!s.readingPdos && (!verify || s.attemptedPdos || (otgEnabled && s.otg.mustTurnOff))) {
        if (otgEnabled) {
            const bool freshPort = piano_contract_status_fresh(&c, now);
            const bool conflict = (freshPort && (!c.connected || c.sink)) || chargerOwnsVoltage(s.model);
            const bool stopping = __atomic_load_n(&otgStopping, __ATOMIC_ACQUIRE);
            if (s.otg.next(b, conflict, stopping)) publishOtg();
        }
        unsigned n = pagani_bm_next(&b, bytes);
        if (n) {
            if (piano_adsp_send(runtime.channel, bytes, n)) pagani_bm_timeout(&b);
            else {
                // The vendor kernel waits 2.5 s for the answer to a write.
                s.deadline = now + (b.set_in_flight ? 2500 : 1000);
                if (s.firstQuery) { s.firstQuery = false; flag("FirstQueryQueued", true); }
            }
        }
    }
}

static void worker(void *, wait_result_t) {
    IOLockLock(runtime.lock);
    while (!runtime.registered) IOLockSleep(runtime.lock, &runtime.registered, THREAD_UNINT);
    bool registered = runtime.channel != nullptr;
    IOLockUnlock(runtime.lock);
    if (!registered) {
        // No callbacks are registered. The preparatory worker is the last lock user.
        IOLockFree(runtime.lock);
        bzero(&runtime, sizeof(runtime));
        return;
    }
    for (;;) {
        Frame packet;
        IOLockLock(runtime.lock);
        bool up = runtime.up;
        uint32_t epoch = runtime.epoch, dropped = runtime.dropped;
        IOLockUnlock(runtime.lock);
        uint32_t pd;
        bool ready = piano_qrtr_charger_pd(&pd) == pdUp && up;
        if (session.epoch != epoch || session.pd != pd || session.ready != ready) {
            reset(epoch, pd, ready); flag("PMICChannelUp", up);
        }
        // Drain every queued reply before running deadline/refresh logic so an answer
        // received during or right after s2idle is never spuriously timed out.
        for (;;) {
            IOLockLock(runtime.lock);
            if (!runtime.count || runtime.epoch != epoch || runtime.up != up) {
                IOLockUnlock(runtime.lock);
                break;
            }
            packet = runtime.inbox[runtime.head];
            runtime.head = (runtime.head + 1) % slots;
            --runtime.count;
            IOLockUnlock(runtime.lock);
            if (ready) dispatch(packet, uptimeMs());
        }
        uint64_t now = uptimeMs();
        if (ready) pump(now);
        IOLockLock(runtime.lock);
        if (portEvents && runtime.epoch == session.epoch) {
            PianoUsbcObservation nextObs = piano_usbc_observe(&session.contract, true, ready, now);
            nextObs.generation = observationGeneration;
            // Preserve the last valid snapshot across an in-flight UCSI refresh until it expires.
            const bool refreshing = !nextObs.valid && nextObs.ready && observation.valid &&
                                    observationEpoch == session.epoch && observationPD == session.pd &&
                                    nextObs.generation == observation.generation && nextObs.seq == observation.seq &&
                                    now <= observation.expires_ms;
            if (!refreshing) observation = nextObs;
            observationPD = session.pd;
            observationEpoch = session.epoch;
            const uint64_t supply = ready && otgEnabled ? session.otg.sourceToken(observationGeneration) : 0;
            if (!supply || !runtime.count) observedSupply = supply;
        }
        otgActive = ready && otgEnabled && session.otg.activeOrPending();
        if (!otgActive) IOLockWakeup(runtime.lock, &otgActive, false);
        if (!runtime.count && !runtime.wake) {
            uint64_t deadline;
            unsigned delay = !ready ? 1000 : session.contract.stage != PianoContractIdle ? 100 : 1000;
            uint64_t sleepStart = uptimeMs();
            clock_interval_to_deadline(delay, kMillisecondScale, &deadline);
            IOLockSleepDeadline(runtime.lock, &runtime.wake, deadline, THREAD_UNINT);
            uint64_t wokeAt = uptimeMs();
            if (wokeAt > sleepStart + delay + 1500) {
                // mach_absolute_time advances across s2idle retention; shift active
                // command timestamps by the suspended interval so neither UCSI nor
                // battery queries falsely time out or quarantine across sleep.
                uint64_t slept = wokeAt - sleepStart;
                if (session.deadline) session.deadline += slept;
                asleep += slept;
                session.model.wake();
                PianoChargeContract &c = session.contract;
                if (c.sent_ms) c.sent_ms += slept;
                if (c.command_ms) c.command_ms += slept;
                if (c.poll_ms) c.poll_ms += slept;
                if (c.notify_ms) c.notify_ms += slept;
                if (c.reset_ms) c.reset_ms += slept;
                if (ready && c.quarantined) {
                    piano_contract_link(&c, true);
                    c.connector = ERHAI_UCSI_CONNECTOR;
                }
                session.refresh = 0;
                session.slowRefresh = 0;
                session.contractRefresh = 0;
            }
        }
        runtime.wake = false;
        IOLockUnlock(runtime.lock);
        if (dropped) number("DroppedMessages", dropped);
    }
}
static bool start(IOService *service) {
    if (runtime.service) return false;
    runtime.lock = IOLockAlloc();
    if (!runtime.lock) return false;
    uint32_t events = 1;
    PE_parse_boot_argn("erhai-port-events", &events, sizeof(events));
    portEvents = events != 0;
    uint32_t enableOtg = 0, usbHost = 0;
    PE_parse_boot_argn("erhai-usb-otg", &enableOtg, sizeof(enableOtg));
    PE_parse_boot_argn("piano-usbhost", &usbHost, sizeof(usbHost));
    otgEnabled = portEvents && enableOtg == 1 && usbHost == 4;
    PE_parse_boot_argn("erhai-charge-limit", &chargeLimit, sizeof(chargeLimit));
    if (!ChargeModel::validLimit(chargeLimit)) chargeLimit = 0;
    runtime.service = service;
    session.model.fixedMv = ERHAI_FIXED_PD_MV;
    session.model.maxInputUA = ERHAI_PD_INPUT_MAX_UA;
    flag("ChargerServiceReady", false); flag("TelemetryValid", false); flag("PMICChannelUp", false);
    thread_t th;
    if (kernel_thread_start(worker, nullptr, &th) != KERN_SUCCESS) {
        IOLockFree(runtime.lock); bzero(&runtime, sizeof(runtime)); return false;
    }
    thread_deallocate(th);
    static const PianoAdspClient client = {link, receive};
    PianoAdspChannel *ch = piano_adsp_channel(ERHAI_PMIC_CHANNEL, 1024, 8, 0, &client, nullptr);
    if (ch) service->retain();
    IOLockLock(runtime.lock);
    runtime.channel = ch; runtime.registered = true;
    IOLockWakeup(runtime.lock, &runtime.registered, true);
    IOLockUnlock(runtime.lock);
    if (!ch) return false;
    __atomic_store_n(&snapshotLock, runtime.lock, __ATOMIC_RELEASE);
    service->registerService();
    return true;
}
}

class ErhaiPower : public IOService {
    OSDeclareDefaultStructors(ErhaiPower)
public:
    void stop(IOService *provider) override {
        // The worker returns to 5 V and drops its sleep assertion on its next decision.
        __atomic_store_n(&erhaipower::pdStop, true, __ATOMIC_RELAXED);
        __atomic_store_n(&erhaipower::otgStopping, true, __ATOMIC_RELEASE);
        if (erhaipower::otgEnabled && erhaipower::runtime.lock) {
            IOLockLock(erhaipower::runtime.lock);
            erhaipower::observedSupply = 0;
            erhaipower::signal();
            // Wait up to BATTMGR_SET_TIMEOUT_MS (2500 ms, qcom_battmgr.c) + 500 ms for OTG shutoff.
            const uint64_t end = erhaipower::uptimeMs() + 3000;
            while (erhaipower::otgActive) {
                const uint64_t now = erhaipower::uptimeMs();
                if (now >= end) break;
                uint64_t deadline;
                clock_interval_to_deadline(uint32_t(end - now), kMillisecondScale, &deadline);
                IOLockSleepDeadline(erhaipower::runtime.lock, &erhaipower::otgActive, deadline, THREAD_UNINT);
            }
            IOLockUnlock(erhaipower::runtime.lock);
        }
        IOService::stop(provider);
    }
    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
        OSNumber *n = dict ? OSDynamicCast(OSNumber, dict->getObject("erhai-charge-limit")) : nullptr;
        if (!n || n->unsigned64BitValue() > 80 || !erhaipower::ChargeModel::validLimit(n->unsigned32BitValue()))
            return kIOReturnBadArgument;
        __atomic_store_n(&erhaipower::chargeLimit, n->unsigned32BitValue(), __ATOMIC_RELAXED);
        return kIOReturnSuccess;
    }
    bool start(IOService *provider) override {
        return IOService::start(provider) && erhaipower::start(this);
    }
};
OSDefineMetaClassAndStructors(ErhaiPower, IOService)
