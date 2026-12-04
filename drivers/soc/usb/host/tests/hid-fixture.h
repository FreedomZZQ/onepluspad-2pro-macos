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
  unsigned buttons = 0;
  int firstWheel = 0;
  bool scrolled = false, reversed = false;
  bool neutralAfterRejection = false;
  bool rejectFirstKey = false, rejected = false, down = false, released = false, moved = false;
  unsigned rejectReleases = 0;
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
    if (!key && sink.down && sink.rejectReleases) {
      --sink.rejectReleases;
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
    sink.buttons = v[1];
    sink.dx += int16_t(unsigned(v[2]) | unsigned(v[3]) << 8);
    sink.dy += int16_t(unsigned(v[4]) | unsigned(v[5]) << 8);
    sink.moved = sink.dx == 9 && sink.dy == -4;
    if (int8_t wheel = int8_t(v[6])) {
      if (!sink.scrolled) sink.firstWheel = wheel;
      else if (wheel == -sink.firstWheel) sink.reversed = true;
      sink.scrolled = true;
    }
  }
  sink.report.assign(v, v + n);
  return 0;
}

static erhaicomposite::Routes<-1, -2> routes;

static int32_t receivePhysical(erhaiphysicalhid::Request r)
{
  const int32_t result = routes.dispatch(r, submitComposite);
  if (!result && r.operation == erhaiphysicalhid::Publish)
    ++sink.created;
  // Remove retires the route even if the sink asks to retry the key-up.
  if (r.operation == erhaiphysicalhid::Remove)
    ++sink.removed;
  return result;
}
