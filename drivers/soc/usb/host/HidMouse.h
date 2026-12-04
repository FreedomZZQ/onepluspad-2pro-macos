// SPDX-License-Identifier: BSD-2-Clause-Patent
// HID 1.11 §§6.2.2, 8: locals apply to one Main item, Input offsets are per report ID.
// HUT: Button 1..3, Generic Desktop X/Y/Wheel, Consumer AC Pan. See linux-sm8750
// 658c139dd9f3 drivers/hid/{hid-core.c,hid-input.c} for report parsing and usage mapping.
#pragma once
#include "PhysicalHid.h"

namespace erhaiphysical {

struct MouseReport {
  enum Control : unsigned { Left, Right, Middle, X, Y, Wheel, Pan, Controls };
  enum class Input { Complete, Other, Short };
  struct Field {
    uint16_t bit = 0;
    uint8_t width = 0;
  };
  Field fields[Controls] = {};
  uint16_t bytes = 0;
  uint8_t id = 0;

  // Use Report protocol only when the descriptor maps a relative pointer with a wheel.
  // Everything else keeps the existing Boot protocol path.
  template <class Byte> static MouseReport parse(unsigned length, unsigned packet, Byte read)
  {
    struct Global {
      uint32_t page = 0, size = 0, count = 0;
      int32_t minimum = 0;
      uint8_t id = 0;
    } g, saved[4]; // HID_GLOBAL_STACK_SIZE in include/linux/hid.h
    constexpr uint32_t wanted[Controls] = {0x90001, 0x90002, 0x90003, 0x10030, 0x10031, 0x10038, 0xc0238};
    struct Local {
      uint32_t count = 0, first = 0, last = 0, low = 0;
      uint32_t indices[Controls] = {}; // one-based index in the local usage list
      bool range = false, shortUsage = false;
    } local;
    unsigned pushed = 0, depth = 0, mouseDepth = 0;
    uint16_t offsets[256] = {}; // 8-bit Report ID; Output and Feature have independent offsets.
    bool numbered = false, selected = false;
    MouseReport map{};
    if (!packet || packet > 64)
      return {};
    const unsigned limit = packet * 8;
    for (unsigned pos = 0; pos < length;) {
      const unsigned prefix = read(pos++), item = prefix & 0xfc;
      const unsigned n = (prefix & 3) == 3 ? 4 : prefix & 3;
      if (prefix == 0xfe || n > length - pos)
        return {};
      uint32_t v = 0;
      for (unsigned i = 0; i < n; ++i)
        v |= uint32_t(read(pos++)) << (i * 8);
      if ((item & 0x0c) == 4) { // Global
        switch (item) {
        case 0x04:
          // Short local usages can inherit the final page before the Main item.
          if (v > 0xffff || (local.shortUsage && g.page != v)) return {};
          g.page = v;
          break;
        case 0x14:
          g.minimum = n == 1 ? int8_t(v) : n == 2 ? int16_t(v) : int32_t(v);
          break;
        case 0x74: g.size = v; break;
        case 0x84:
          if (!v || v > 255) return {};
          g.id = uint8_t(v);
          numbered = true;
          break;
        case 0x94: g.count = v; break;
        case 0xa4:
          if (pushed == sizeof(saved) / sizeof(saved[0])) return {};
          saved[pushed++] = g;
          break;
        case 0xb4:
          if (!pushed || (local.shortUsage && saved[pushed - 1].page != g.page)) return {};
          g = saved[--pushed];
          break;
        }
      } else if ((item & 0x0c) == 8) { // Local
        const uint32_t usage = n == 4 ? v : (g.page << 16) | v;
        if (item == 0x08 || item == 0x18 || item == 0x28)
          local.shortUsage |= n != 4;
        if (item == 0x18) {
          local.range = true;
          local.low = usage;
        } else if (item == 0x08 || item == 0x28) {
          const uint32_t low = item == 0x08 ? usage : local.low;
          if (item == 0x28 && (!local.range || low > usage || (low >> 16) != (usage >> 16))) return {};
          if (!local.count) local.first = low;
          local.last = usage;
          for (unsigned f = 0; f < Controls; ++f)
            if (low <= wanted[f] && wanted[f] <= usage)
              local.indices[f] = local.indices[f] ? UINT32_MAX : local.count + (wanted[f] - low) + 1;
          local.count += usage - low + 1;
          if (item == 0x28) local.range = false;
        } else if (item == 0xa8) {
          return {}; // Alternative usage sets cannot identify an unambiguous pointer.
        }
      } else if ((item & 0x0c) == 0) { // Main
        if (local.range)
          return {};
        if (item == 0xa0) {
          ++depth;
          // HID 1.11 §6.2.2.6: a collection's type and usage define its fields.
          // Recognize Pointer and the logical scroll collections used for wheel resolution.
          if (mouseDepth && ((v != 0 && v != 2) ||
              (local.first != 0x10001 && local.first != wanted[Wheel] && local.first != wanted[Pan])))
            return {};
          if (depth == 1 && v == 1 && local.first == 0x10002) {
            if (selected) return {};
            mouseDepth = depth;
          }
        } else if (item == 0xc0) {
          if (!depth) return {};
          if (depth == mouseDepth) mouseDepth = 0;
          --depth;
        } else if (item == 0x80) {
          unsigned start = offsets[g.id];
          const bool fits = g.size && start <= limit && g.count <= (limit - start) / g.size;
          offsets[g.id] = uint16_t(fits ? start + g.size * g.count : limit + 1);
          if (mouseDepth && !(v & 1)) {
            for (unsigned f = 0; f < Controls; ++f) {
              const unsigned idx = local.indices[f];
              if (!idx) continue;
              // Array usages are selector values, not one usage per report field.
              if (!(v & 2)) return {};
              // HID 1.11 §6.2.2.8 repeats the last usage to fill a variable Input.
              if (idx == UINT32_MAX || (local.count < g.count && local.last == wanted[f])) return {};
              if (idx > g.count) continue;
              const bool button = f <= Middle;
              // Null State (bit 6) and Buffered Bytes (bit 8) aren't numeric deltas.
              if (!fits || (v & 0x140) || (button ? (g.size != 1 || (v & 4)) :
                  (!(v & 4) || g.minimum >= 0 || g.size > 16)) || map.fields[f].width ||
                  (selected && g.id != map.id))
                return {};
              map.fields[f] = {uint16_t(start + (idx - 1) * g.size), uint8_t(g.size)};
              map.id = g.id;
              selected = true;
            }
          }
        }
        local = {};
      } else {
        return {};
      }
    }
    if (depth || pushed || !map.fields[Left].width || !map.fields[X].width || !map.fields[Y].width ||
        !map.fields[Wheel].width || (numbered && (!map.id || offsets[0])))
      return {};
    // HID 1.11 §8.4: any Input ID can span packets. These interrupt TDs
    // receive one packet, so every ID on the endpoint must fit, ID byte included.
    for (const unsigned bits : offsets)
      if (bits > limit - (numbered ? 8 : 0)) return {};
    map.bytes = uint16_t((offsets[map.id] + 7) / 8 + (map.id != 0));
    return map;
  }

private:
  int value(const uint8_t *p, Control which) const
  {
    const Field field = fields[which];
    unsigned v = 0;
    for (unsigned i = 0; i < field.width; ++i) {
      const unsigned bit = field.bit + i;
      v |= unsigned((p[bit / 8] >> (bit % 8)) & 1) << i;
    }
    if (which <= Middle || !field.width)
      return int(v);
    const int sign = 1 << (field.width - 1);
    return (int(v) ^ sign) - sign;
  }

public:
  Input decode(const uint8_t *p, unsigned length, uint8_t (&out)[erhaiphysicalhid::kPointerBytes]) const
  {
    if (id && length && p[0] != id)
      return Input::Other;
    if (!bytes || length < bytes)
      return Input::Short;
    p += id != 0;
    out[0] = uint8_t(value(p, Left) | (value(p, Right) << 1) | (value(p, Middle) << 2));
    // Match the declared logical ranges of the composite pointer descriptor.
    auto clamp = [](int v, int limit) { return v < -limit ? -limit : v > limit ? limit : v; };
    const uint16_t x = uint16_t(clamp(value(p, X), 32767)), y = uint16_t(clamp(value(p, Y), 32767));
    out[1] = uint8_t(x); out[2] = uint8_t(x >> 8);
    out[3] = uint8_t(y); out[4] = uint8_t(y >> 8);
    out[5] = uint8_t(clamp(value(p, Wheel), 127));
    out[6] = uint8_t(clamp(value(p, Pan), 127));
    return Input::Complete;
  }
};

} // namespace erhaiphysical
