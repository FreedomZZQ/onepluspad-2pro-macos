// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "CompositeHid.h"
#include "PhysicalHid.h"
#include <algorithm>
#include <cassert>
#include <vector>

struct OutputSink {
  unsigned created = 0, removed = 0;
  int dx = 0, dy = 0;
  bool neutralAfterRejection = false;
  bool rejectFirstKey = false, rejected = false, down = false, released = false, moved = false;
  std::vector<uint8_t> report;
};

static OutputSink sink;

static int32_t submitComposite(const uint8_t *v, unsigned n)
{
  if (v[0] == erhaicomposite::kKeyboardReportId) {
    assert(n == 9 && !v[2]);
    const bool key = std::find(v + 3, v + n, 4) != v + n;
    if (key && sink.rejectFirstKey && !sink.rejected) {
      sink.rejected = true;
      return -5;
    }
    if (!key && sink.rejected)
      sink.neutralAfterRejection = true;
    if (key)
      sink.down = true;
    if (!key && sink.down)
      sink.released = true;
  } else {
    assert(v[0] == erhaicomposite::kMouseReportId && n == 8);
    sink.dx += int16_t(unsigned(v[2]) | unsigned(v[3]) << 8);
    sink.dy += int16_t(unsigned(v[4]) | unsigned(v[5]) << 8);
    sink.moved = sink.dx == 9 && sink.dy == -4;
  }
  sink.report.assign(v, v + n);
  return 0;
}

static erhaicomposite::Routes<-1, -2> routes;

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
  r.bytes = data;
  const int32_t result = routes.dispatch(r, submitComposite);
  if (!result && op == erhaiphysicalhid::Publish)
    ++sink.created;
  if (!result && op == erhaiphysicalhid::Remove)
    ++sink.removed;
  return result;
}
