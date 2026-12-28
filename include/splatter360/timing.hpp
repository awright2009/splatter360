#pragma once
#include <cstdint>
namespace s360 {
// Compare common-clock PTS without overflowing a signed subtraction.
// A tie at half a frame cannot be paired unambiguously.
enum class Pairing { drop_first, drop_second, match };
inline Pairing pair_pts(int64_t a, int64_t b, double period) {
  uint64_t gap = a < b ? uint64_t(b) - uint64_t(a) : uint64_t(a) - uint64_t(b);
  return gap < period * .5
             ? Pairing::match
             : (a < b ? Pairing::drop_first : Pairing::drop_second);
}
} // namespace s360