#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace veng {
template <class T, size_t N>
class CopyOnWriteArray {
 public:
  using Array = std::array<T, N>;
  CopyOnWriteArray() = default;
  CopyOnWriteArray(const Array& value)
      : data_(std::make_shared<Array>(value)) {}
  CopyOnWriteArray& operator=(const Array& value) {
    data_ = std::make_shared<Array>(value);
    return *this;
  }
  operator const Array&() const { return Read(); }
  constexpr size_t size() const { return N; }
  const T* data() const { return Read().data(); }
  T* data() { return Write().data(); }
  auto begin() const { return Read().begin(); }
  auto end() const { return Read().end(); }
  auto begin() { return Write().begin(); }
  auto end() { return Write().end(); }
  const T& operator[](size_t i) const { return Read()[i]; }
  T& operator[](size_t i) { return Write()[i]; }

 private:
  const Array& Read() const {
    if (!data_) throw std::logic_error("internal node has no leaf payload");
    return *data_;
  }
  Array& Write() {
    if (!data_)
      data_ = std::make_shared<Array>();
    else if (data_.use_count() != 1)
      data_ = std::make_shared<Array>(*data_);
    return *data_;
  }
  std::shared_ptr<Array> data_;
};
// Snapshots have separate roots and share immutable nodes in an append-only arena.
template <class Node>
class SharedIndexedArena {
  struct Arena {
    std::vector<Node> values;
    std::unordered_multimap<size_t, uint32_t> interned;
  };

 public:
  size_t size() const { return arena_->values.size(); }
  const Node& operator[](size_t i) const { return arena_->values[i]; }
  const Node& at(size_t i) const { return arena_->values.at(i); }
  void push_back(const Node& node) { arena_->values.push_back(node); }
  auto& Interned() { return arena_->interned; }

 private:
  std::shared_ptr<Arena> arena_ = std::make_shared<Arena>();
};

}  // namespace veng
