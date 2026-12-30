#pragma once
#include <algorithm>
#include <cstddef>

namespace veng {
// Partitions records in place. Equal keys follow the library's nth_element order.
template <class Bounds, class Order, class GetBounds, class Publish,
          class SetChildren>
auto BuildMedianBvh2(std::size_t begin, std::size_t end, Order& order,
                     std::size_t leafSize, GetBounds bounds, Publish publish,
                     SetChildren setChildren) {
  using Result = decltype(publish(Bounds{}, begin, end));
  const auto build = [&](auto&& self, std::size_t first,
                         std::size_t last) -> Result {
    Bounds box;
    for (auto at = first; at < last; ++at) {
      const auto& source = bounds(order[at]);
      box.minX = std::min(box.minX, source.minX);
      box.minY = std::min(box.minY, source.minY);
      box.maxX = std::max(box.maxX, source.maxX);
      box.maxY = std::max(box.maxY, source.maxY);
    }
    auto result = publish(box, first, last);
    if (last - first <= leafSize) return result;
    const bool splitX = box.maxX - box.minX >= box.maxY - box.minY;
    const auto middle = first + (last - first) / 2;
    std::nth_element(order.begin() + first, order.begin() + middle,
                     order.begin() + last, [&](auto left, auto right) {
                       const auto& a = bounds(left);
                       const auto& b = bounds(right);
                       return splitX ? a.minX + a.maxX < b.minX + b.maxX
                                     : a.minY + a.maxY < b.minY + b.maxY;
                     });
    auto left = self(self, first, middle);
    auto right = self(self, middle, last);
    setChildren(result, left, right);
    return result;
  };
  return build(build, begin, end);
}
}  // namespace veng
