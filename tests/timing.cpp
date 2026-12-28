#include "splatter360/timing.hpp"
#include <array>
using namespace s360;
int main() {
  if (pair_pts(0, 500, 1000) != Pairing::drop_first ||
      pair_pts(0, -499, 1000) != Pairing::match ||
      pair_pts(INT64_MAX, INT64_MIN, 1000) != Pairing::drop_second)
    return 1;
  std::array<int64_t, 5> a = {0, 33367, 66733, 100100, 166833},
                         b = {33368, 66734, 100101, 133468, 166834};
  int i = 0, j = 0, matches = 0;
  while (i < 5 && j < 5) {
    auto r = pair_pts(a[i], b[j], 1001000. / 30);
    if (r != Pairing::drop_second)
      ++i;
    if (r != Pairing::drop_first)
      ++j;
    if (r == Pairing::match)
      ++matches;
  }
  return matches == 4 ? 0 : 2;
}