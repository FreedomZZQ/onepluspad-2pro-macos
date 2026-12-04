// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "ControllerLoan.h"
#include "PortRole.h"
#include "UsbRoleObservation.h"
#include <cassert>
using namespace pianousbhost;
// Feed the port manager the observations built by the real UCSI owner.
static void dockStatusRead(bool startsAsSource)
{
    PianoChargeContract c = {};
    piano_contract_link(&c, true);
    c.initialized = 1;
    c.version = 0x0120;
    constexpr uint32_t connectedUfp = (1u << 19) | (2u << 29);
    constexpr uint32_t provider = 1u << 20;
    auto flags = [&](bool source) { return connectedUfp | (source ? provider : 0u); };
    c.stage_connected = 1;
    c.stage_sink = !startsAsSource;
    c.stage_flags = flags(startsAsSource);
    c.stage_status_bytes = 9;
    piano_contract_put32(c.stage_status_raw, c.stage_flags);
    piano_contract_publish(&c, 100);
    erhaipower::UsbRoleObservation role;
    uint32_t portGeneration = 1;
    PortWitnesses w;
    auto observed = [&](uint64_t now, bool active) {
        auto current = piano_usbc_observe(&c, true, true, now);
        auto held = role.pending(c, current, portGeneration);
        return observePort(w, active && !current.valid ? held : current, now);
    };
    assert(observed(100, false) && portView(w).role.role == Role::host);
    ControllerLoan failed;
    RoleSwitch failedRoles;
    assert(failed.begin(100, 0, false, portGeneration, role.unplugs) && failed.returning());
    failed.returned(true, true, true);
    failedRoles.done(SwitchAction::toHost, false);
    auto failedPort = [&](uint64_t now) {
        const bool unplugged = w.detached();
        failedRoles.step(Role::device, !unplugged, now);
        if (unplugged) failed.disconnected();
        return failed.latched && failedRoles.failedThisConnection;
    };

    uint8_t event[24] = {};
    piano_contract_put32(event, PIANO_CONTRACT_OWNER);
    piano_contract_put32(event + 4, 1);
    piano_contract_put32(event + 8, PIANO_CONTRACT_NOTIFY);
    assert(piano_contract_receive(&c, 101, event, sizeof(event)) == 1);
    assert(!observed(101, false) && !w.panSeen && failedPort(101));
    assert(observed(101, true) && role.powerDirectionKnown(c));
    assert(role.blocksBoost(c) == !startsAsSource); // an ordinary read does not free a powered input
    // A lost owner or a changed service generation cannot hold the loan.
    auto old = role;
    auto unavailable = piano_usbc_observe(&c, true, false, 101);
    assert(!old.pending(c, unavailable, 1).valid);
    old = role;
    auto another = piano_usbc_observe(&c, true, true, 101);
    assert(!old.pending(c, another, 2).valid);
    const uint64_t expiry = role.last.expires_ms;
    assert(!piano_usbc_observation_fresh(&role.last, expiry + 1));

    uint8_t wire[64] = {};
    piano_contract_put32(wire, PIANO_CONTRACT_OWNER);
    piano_contract_put32(wire + 4, 1);
    piano_contract_put32(wire + 8, PIANO_CONTRACT_READ);
    piano_contract_put32(wire + 12, c.version);
    piano_contract_put32(wire + 16, 2);   // connector 1 changed
    c.in_flight = PIANO_CONTRACT_READ;
    assert(piano_contract_receive(&c, 102, wire, sizeof(wire)) == 2);
    assert(!observed(102, false) && observed(102, true));

    auto status = [&](uint32_t statusFlags, uint64_t now) {
        c.stage = PianoContractStatus;
        c.in_flight = PIANO_CONTRACT_READ;
        piano_contract_put32(wire + 16, (1u << 31) | (9u << 8));
        piano_contract_put32(wire + 28, statusFlags);
        assert(piano_contract_receive(&c, now, wire, sizeof(wire)) > 0);
        if (role.received(c, PianoContractStatus)) ++portGeneration;
    };
    status(flags(!startsAsSource), 103);
    assert(!role.powerDirectionKnown(c) && role.blocksBoost(c)); // the published direction belongs to the old supply
    assert(observed(103, true) && portView(w).role.role == Role::host);
    assert(role.last.expires_ms == expiry);
    piano_contract_publish(&c, 104);
    assert(observed(104, false) && w.ucsi.provider != startsAsSource && role.powerDirectionKnown(c));
    assert(role.blocksBoost(c) == startsAsSource);

    ControllerLoan loan;
    assert(loan.begin(104, 0, false, portGeneration));
    loan.started();
    auto missedUnplug = failed;
    assert(!missedUnplug.rearm(portGeneration + 1, role.unplugs)); // a service restart alone
    c.connector_event = 1;
    status(flags(!startsAsSource) | (1u << 14), 105);
    piano_contract_publish(&c, 106); // the port manager slept through the replacement
    assert(observed(106, true) && portView(w).role.role == Role::host);
    assert(!loan.hostAllowed(true, true, role.last.generation));
    assert(missedUnplug.rearm(portGeneration, role.unplugs)); // old hub gone between polls

    // A new data partner or an unplug is known as soon as its status arrived.
    status((1u << 19) | (1u << 29), 107);
    assert(!observed(107, true));
    piano_contract_publish(&c, 108);
    assert(observed(108, true) && portView(w).role.role == Role::device);
    status(0, 109);
    assert(!observed(109, true));
    piano_contract_publish(&c, 110);
    assert(observed(110, true) && !w.ucsi.connected);
    assert(!failedPort(110) && !failed.latched && !failedRoles.failedThisConnection);
    piano_contract_timeout(&c, 111);
    assert(!observed(111, true));
    piano_contract_link(&c, false);
    assert(!observed(112, true));
}
static void dockPowerSwap() {
    ControllerLoan loan;
    RoleSwitch roles;
    roles.enabled = true;
    auto step = [&](bool host, bool power, uint64_t now) {
        return roles.step(loan.hostAllowed(host, power, 7) ? Role::host : Role::device, true, now);
    };
    assert(step(true, false, 0) == SwitchAction::none);
    assert(step(true, true, 1) == SwitchAction::none);
    assert(step(true, true, 1 + roles.debounceMs) == SwitchAction::toHost);
    assert(loan.begin(1 + roles.debounceMs, 0, false, 7));
    roles.done(SwitchAction::toHost, true);
    loan.started();
    // Both host profiles must return the controller until the new supply qualifies.
    assert(step(true, false, 2000) == SwitchAction::toDevice);
    const auto end = loan.end(2000, true, true, loan.hostAllowed(true, false, 7), true, false);
    assert(end == LoanEnd::relay && loan.returning());
    loan.returned(true, true, true, end);
    roles.done(SwitchAction::toDevice, true);
    assert(!loan.latched);
    assert(step(true, true, 3000) == SwitchAction::none);
    assert(step(true, true, 3000 + roles.debounceMs) == SwitchAction::toHost);
    assert(loan.begin(4000, 0, false, 7));
    loan.started();
    roles.done(SwitchAction::toHost, true);
    assert(step(false, true, 5000) == SwitchAction::toDevice);
    assert(loan.end(5000, true, true, loan.hostAllowed(false, true, 7), true, true) == LoanEnd::role);
}

static void replacementBetweenPolls()
{
    ControllerLoan loan;
    RoleSwitch roles;
    roles.enabled = true;
    auto step = [&](uint32_t port, bool powered, uint64_t now) {
        if (loan.rearm(port)) roles.failedThisConnection = false;
        return roles.step(loan.hostAllowed(true, powered, port) ? Role::host : Role::device, true, now, port);
    };
    assert(step(8, true, 0) == SwitchAction::none);
    assert(step(1, true, 999) == SwitchAction::none); // another hub needs its own debounce
    assert(step(1, true, 1000) == SwitchAction::none);
    assert(step(1, true, 1999) == SwitchAction::toHost);
    assert(loan.begin(1999, 0, false, 1));
    loan.started();
    roles.done(SwitchAction::toHost, true);
    // Both reads report a connected hub. The owner saw the replacement
    // (or service restart) between them; the port manager missed the gap.
    assert(step(2, true, 2000) == SwitchAction::toDevice);
    assert(loan.returning());
    loan.returned(true, true, true);
    roles.done(SwitchAction::toDevice, true);
    roles.failedThisConnection = true;
    assert(!loan.rearm(1));
    assert(step(2, false, 3000) == SwitchAction::none);
    assert(step(2, true, 4000) == SwitchAction::none);
    assert(step(2, true, 5000) == SwitchAction::toHost);
    assert(loan.begin(5000, 0, false, 2));
    // A failed start remains latched when the observation service restarts.
    assert(loan.returning());
    loan.returned(true, true, true);
    assert(!loan.rearm(3));
}

static void dockAfterSleep()
{
    ControllerLoan loan;
    RoleSwitch roles;
    roles.enabled = true;
    auto step = [&](bool host, bool powered, uint64_t now) {
        const bool ready = loan.hostAllowed(host, powered, 1);
        return roles.step(ready ? Role::host : Role::device, true, now, 1);
    };
    assert(step(true, true, 0) == SwitchAction::none);
    assert(step(true, true, 1000) == SwitchAction::toHost);
    assert(loan.begin(1000, 0, false, 1));
    roles.done(SwitchAction::toHost, true);
    loan.started();
    const auto end = loan.end(20000, false, true, false, true);
    assert(end == LoanEnd::relay && step(false, false, 20000) == SwitchAction::toDevice);
    assert(loan.returning());
    auto held = loan;
    held.returned(true, true, false, end);
    assert(held.latched && !held.rearm(1));
    loan.returned(true, true, true, end);
    roles.done(SwitchAction::toDevice, true);
    roles.failedThisConnection = loan.latched;
    assert(step(true, false, 21000) == SwitchAction::none);
    assert(step(true, true, 22000) == SwitchAction::none);
    assert(step(true, true, 22999) == SwitchAction::none);
    assert(step(true, true, 23000) == SwitchAction::toHost && loan.begin(23000, 0, false, 1));
}
int main() {
    dockStatusRead(true);
    dockStatusRead(false);
    dockPowerSwap();
    replacementBetweenPolls();
    dockAfterSleep();
    ControllerLoan c;
    assert(c.begin(100, 0, false)); c.started();
    assert(!c.deadline);
    assert(c.end(864000000, true, true, true, true)==LoanEnd::none);
    assert(c.end(864000001, true, false, true, false)==LoanEnd::unplug);
    assert(c.returning()); c.returned(true,true,true);
    assert(!c.begin(0,0,false)); c.disconnected();
    assert(c.begin(0,3600000,false)); c.started();
    assert(c.end(3600001,true,true,true,true)==LoanEnd::none);
    assert(c.end(3600001,true,true,false,true)==LoanEnd::role);
    assert(c.end(3600001,false,true,true,true)==LoanEnd::relay);
    ControllerLoan test;
    assert(!test.begin(0,0,true)); assert(test.begin(100,1000,true)); test.started();
    assert(test.end(1099,false,false,false,false)==LoanEnd::none);
    assert(test.end(1100,false,false,false,false)==LoanEnd::timeout);
    assert(test.returning()); test.returned(false,true,true);
    test.disconnected(); assert(!test.begin(0,1000,true));
}
