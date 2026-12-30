#pragma once

#include <array>
#include <cstdint>
#include <initializer_list>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <type_traits>

namespace veng {

/// Use root-to-leaf child indices. MarkPath({}) marks the initially unmarked root.
template <uint32_t N>
struct SparseTreePaths {
  static_assert(N >= 2);
  std::array<std::unique_ptr<SparseTreePaths>, N> children{};

  SparseTreePaths& EnsureChild(uint32_t child) {
    if (child >= N) throw std::out_of_range("tree path child is out of range");
    if (!children[child]) children[child] = std::make_unique<SparseTreePaths>();
    return *children[child];
  }
  template <typename ForwardIterator>
  SparseTreePaths& MarkPath(ForwardIterator first, ForwardIterator last) {
    static_assert(std::is_base_of_v<std::forward_iterator_tag,
        typename std::iterator_traits<ForwardIterator>::iterator_category>);
    // Validate the full path before creating prefixes.
    for (auto at = first; at != last; ++at)
      if (static_cast<uint64_t>(*at) >= N) throw std::out_of_range("tree path child is out of range");
    auto* current = this;
    for (; first != last; ++first) current = &current->EnsureChild(static_cast<uint32_t>(*first));
    current->selected_ = true;
    return *current;
  }
  SparseTreePaths& MarkPath(std::initializer_list<uint32_t> path) {
    return MarkPath(path.begin(), path.end());
  }
  bool SelectedHere() const noexcept { return selected_; }
  bool HasChildren() const noexcept {
    for (const auto& child : children) if (child) return true;
    return false;
  }
  bool HasPaths() const noexcept { return selected_ || HasChildren(); }

 private:
  bool selected_ = false;
};

}  // namespace veng
