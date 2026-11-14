#pragma once

#include <stdint.h>

/*
  Splitting a payload into 1D DMA descriptors.

  This is the arithmetic the camera's benches and its frame chain depend on, and
  it is wrong in a way that is easy to make and hard to see: a 1D descriptor
  encodes only xCount (the PDL writes xCount-1 into xCtl and puts the *next
  descriptor pointer* in the word a 2D descriptor would use for yCount), so a
  1D descriptor with xCount 256 and yCount 8 moves 256 elements, not 2048. The
  yCount is silently ignored.

  Measured consequence before this was separated out: a 2048-element benchmark
  moved 256 elements in the time reported for 2048, and a 16384-element raw
  capture wrote 256 bytes and left the rest of the buffer at its zero
  initialisation, which then read as "99.8 percent zeros from the sensor".

  So the rule is: one 1D descriptor covers at most 256 elements, a larger
  payload is a chain of them, and the number of descriptors is checked against
  the array before anything is built. `capacity` is what the descriptors cover,
  and a caller that asked for more than it got has a bug, not a slow transfer.
 */
namespace MT9V034CaptureChain {

static constexpr uint32_t max_x_count = 256;

struct Plan {
    uint32_t capacity;      // elements the plan covers; equals `elements` when ok
    uint32_t descriptors;   // 1D descriptors needed, excluding the terminal one
    bool ok;                // false when the plan cannot cover the request
};

inline Plan split(uint32_t elements, uint32_t max_descriptors)
{
    Plan plan = {};
    if (elements == 0) {
        return plan;
    }
    /*
      One descriptor is reserved for the terminal sentinel, so a chain of n
      payload descriptors needs max_descriptors >= n + 1.
     */
    const uint32_t per = max_x_count;
    const uint32_t count = (elements + per - 1) / per;
    if (count + 1 > max_descriptors) {
        return plan;
    }
    plan.descriptors = count;
    plan.capacity = elements;   // the last descriptor may be short
    plan.ok = true;
    return plan;
}

/* Offset of descriptor `index`'s first element in a contiguous destination. */
constexpr uint32_t offset_at(uint32_t elements, uint32_t index)
{
    return (index * max_x_count) < elements ? (index * max_x_count) : elements;
}

/* Elements descriptor `index` carries, with the last one short. */
constexpr uint32_t remaining_at(uint32_t elements, uint32_t index)
{
    return elements - offset_at(elements, index);
}

constexpr uint32_t length_at(uint32_t elements, uint32_t index)
{
    return remaining_at(elements, index) > max_x_count ? max_x_count
                                                       : remaining_at(elements, index);
}

}  // namespace MT9V034CaptureChain
