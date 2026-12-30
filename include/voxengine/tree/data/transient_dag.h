#pragma once
#include "voxengine/tree/data/gen_handle.h"
#include "voxengine/tree/data/node_handle.h"
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

namespace veng {


struct TempChildRef {
  enum class Kind : uint8_t { Invalid, Persistent, Transient };

  Kind kind = Kind::Invalid;
  veng::NodeHandle persistent{};
  GenHandle transient{};

  static TempChildRef Persistent(veng::NodeHandle handle) noexcept {
    TempChildRef result;
    if (handle.IsValid()) {
      result.kind = Kind::Persistent;
      result.persistent = handle;
    }
    return result;
  }
  static TempChildRef Transient(GenHandle handle) noexcept {
    TempChildRef result;
    if (handle.IsValid()) {
      result.kind = Kind::Transient;
      result.transient = handle;
    }
    return result;
  }
  bool operator==(const TempChildRef& other) const noexcept {
    return kind == other.kind && persistent == other.persistent &&
           transient == other.transient;
  }
};

template <class Payload, std::size_t Arity, class PayloadHash, class PayloadEqual>
class TransientDag;

template <class ArenaType>
class TransientStrongRef {
 public:
  TransientStrongRef() = default;
  TransientStrongRef(const TransientStrongRef& other);
  TransientStrongRef& operator=(const TransientStrongRef& other);
  TransientStrongRef(TransientStrongRef&& other) noexcept;
  TransientStrongRef& operator=(TransientStrongRef&& other) noexcept;
  ~TransientStrongRef();

  bool IsValid() const noexcept { return arena_ != nullptr && handle_.IsValid(); }
  GenHandle Handle() const noexcept { return handle_; }
  ArenaType* Arena() const noexcept { return arena_; }
  void Reset();

 private:
  friend ArenaType;
  TransientStrongRef(ArenaType* arena, GenHandle handle, bool adopt)
      : arena_(arena), handle_(handle) {
    (void)adopt;
  }
  ArenaType* arena_ = nullptr;
  GenHandle handle_{};
};

// Single-threaded arena. Do not move or copy while strong references exist.
// Keep payload hash and equality stable.
template <class Payload, std::size_t Arity, class PayloadHash, class PayloadEqual>
class TransientDag {
 public:
  static_assert(Arity > 0, "a DAG node needs children");
  using Handle = GenHandle;
  using StrongTempRef = TransientStrongRef<TransientDag>;
  struct Node {
    uint32_t refs = 0;
    uint32_t generation = 0;
    uint32_t internerEpoch = 0;
    bool live = false;
    bool leaf = true;
    std::size_t contentHash = 0;
    Payload payload{};
    std::array<TempChildRef, Arity> children{};
  };

  TransientDag(const TransientDag&) = delete;
  TransientDag& operator=(const TransientDag&) = delete;
  explicit TransientDag(std::thread::id owner = std::this_thread::get_id())
      : owner_(owner) {}

  void AssertOwner() const {
    if (std::this_thread::get_id() != owner_) {
      throw std::logic_error("transient DAG accessed from non-owner thread");
    }
  }

  void BeginPass() {
    AssertOwner();
    leafInterner_.clear();
    internalInterner_.clear();
    if (++internerEpoch_ == 0) ++internerEpoch_;
  }

  StrongTempRef InternLeaf(const Payload& payload) {
    AssertOwner();
    const std::size_t hash = PayloadHash{}(payload);
    auto range = leafInterner_.equal_range(hash);
    for (auto it = range.first; it != range.second;) {
      if (!IsLive(it->second)) {
        it = leafInterner_.erase(it);
        continue;
      }
      const Node& node = slots_[it->second.GetIndex()];
      if (node.internerEpoch == internerEpoch_ && node.leaf &&
          PayloadEqual{}(node.payload, payload)) {
        AddRef(it->second);
        return StrongTempRef(this, it->second, true);
      }
      ++it;
    }
    const Handle handle = Allocate();
    Node& node = slots_[handle.GetIndex()];
    node.refs = 1;
    node.leaf = true;
    node.contentHash = hash;
    node.internerEpoch = internerEpoch_;
    node.payload = payload;
    leafInterner_.emplace(hash, handle);
    return StrongTempRef(this, handle, true);
  }

  StrongTempRef InternInternal(const std::array<TempChildRef, Arity>& children) {
    AssertOwner();
    for (const TempChildRef& child : children) {
      if (child.kind == TempChildRef::Kind::Transient) {
        Validate(child.transient);
      } else if (child.kind == TempChildRef::Kind::Invalid) {
        throw std::logic_error("invalid transient child");
      }
    }
    const std::size_t hash = HashChildren(children);
    auto range = internalInterner_.equal_range(hash);
    for (auto it = range.first; it != range.second;) {
      if (!IsLive(it->second)) {
        it = internalInterner_.erase(it);
        continue;
      }
      const Node& node = slots_[it->second.GetIndex()];
      if (node.internerEpoch == internerEpoch_ && !node.leaf &&
          node.children == children) {
        AddRef(it->second);
        return StrongTempRef(this, it->second, true);
      }
      ++it;
    }
    const Handle handle = Allocate();
    Node& node = slots_[handle.GetIndex()];
    node.refs = 1;
    node.leaf = false;
    node.contentHash = hash;
    node.internerEpoch = internerEpoch_;
    node.children = children;
    for (const TempChildRef& child : children) {
      if (child.kind == TempChildRef::Kind::Transient) AddRef(child.transient);
    }
    internalInterner_.emplace(hash, handle);
    return StrongTempRef(this, handle, true);
  }

  StrongTempRef InternInternal(const std::array<Handle, Arity>& children) {
    std::array<TempChildRef, Arity> refs;
    for (uint32_t child = 0; child < Arity; ++child) {
      refs[child] = TempChildRef::Transient(children[child]);
    }
    return InternInternal(refs);
  }

  const Node& Get(Handle handle) const {
    AssertOwner();
    Validate(handle);
    return slots_[handle.GetIndex()];
  }

  const Payload* GetLeaf(Handle handle) const {
    const Node& node = Get(handle);
    return node.leaf ? &node.payload : nullptr;
  }

  StrongTempRef Acquire(Handle handle) {
    AddRef(handle);
    return StrongTempRef(this, handle, true);
  }

  void AddRef(Handle handle) {
    AssertOwner();
    Validate(handle);
    ++slots_[handle.GetIndex()].refs;
  }

  void Release(Handle handle) {
    AssertOwner();
    Validate(handle);
    Node& node = slots_[handle.GetIndex()];
    if (node.refs == 0) throw std::logic_error("transient refcount underflow");
    if (--node.refs != 0) return;

    const bool leaf = node.leaf;
    const auto children = node.children;
    const std::size_t hash = node.contentHash;
    const uint32_t epoch = node.internerEpoch;
    if (epoch == internerEpoch_) {
      Unlink(leaf ? leafInterner_ : internalInterner_, hash, handle);
    }
    const uint32_t generation = node.generation;
    node = Node{};
    node.generation = generation;
    free_.push_back(handle.GetIndex());
    --live_;
    if (!leaf) {
      for (const TempChildRef& child : children) {
        if (child.kind == TempChildRef::Kind::Transient) Release(child.transient);
      }
    }
  }

  bool IsLive(Handle handle) const noexcept {
    const auto index = handle.GetIndex();
    return handle.IsValid() && index < slots_.size() && slots_[index].live &&
           slots_[index].generation == handle.GetGeneration();
  }

  std::size_t LiveCount() const noexcept { return live_; }
  std::size_t PeakLiveCount() const noexcept { return peakLive_; }
  std::size_t SlotCount() const noexcept { return slots_.size(); }
  std::thread::id Owner() const noexcept { return owner_; }

 private:
  using WeakInterner = std::unordered_multimap<std::size_t, Handle>;

  void Validate(Handle handle) const {
    if (!IsLive(handle)) {
      throw std::logic_error("stale or invalid transient handle");
    }
  }

  Handle Allocate() {
    uint32_t index;
    uint32_t generation;
    if (free_.empty()) {
      index = static_cast<uint32_t>(slots_.size());
      slots_.push_back(Node{});
      generation = 1;
    } else {
      index = free_.back();
      free_.pop_back();
      generation = slots_[index].generation + 1u;
      if (generation == 0) ++generation;
    }
    Node& node = slots_[index];
    node = Node{};
    node.live = true;
    node.generation = generation;
    ++live_;
    peakLive_ = std::max(peakLive_, live_);
    return Handle{index, generation};
  }

  static std::size_t HashChildren(
      const std::array<TempChildRef, Arity>& children) noexcept {
    std::size_t hash = 0;
    for (const TempChildRef& child : children) {
      uint64_t word = static_cast<uint64_t>(child.kind);
      if (child.kind == TempChildRef::Kind::Persistent) {
        word = (word << 32u) ^ child.persistent.GetRaw();
      } else if (child.kind == TempChildRef::Kind::Transient) {
        word = (word << 56u) ^ child.transient.GetRaw();
      }
      hash ^= std::hash<uint64_t>{}(word) + 0x9e3779b9u + (hash << 6u) +
              (hash >> 2u);
    }
    return hash;
  }

  static void Unlink(WeakInterner& interner, std::size_t hash,
                     Handle handle) {
    const auto range = interner.equal_range(hash);
    for (auto it = range.first; it != range.second; ++it) {
      if (it->second == handle) {
        interner.erase(it);
        return;
      }
    }
  }

  std::thread::id owner_;
  std::vector<Node> slots_;
  std::vector<uint32_t> free_;
  WeakInterner leafInterner_;
  WeakInterner internalInterner_;
  uint32_t internerEpoch_ = 0;
  std::size_t live_ = 0;
  std::size_t peakLive_ = 0;
};
template <class ArenaType>
inline TransientStrongRef<ArenaType>::TransientStrongRef(const TransientStrongRef& other)
    : arena_(other.arena_), handle_(other.handle_) {
  if (arena_ != nullptr) arena_->AddRef(handle_);
}

template <class ArenaType>
inline TransientStrongRef<ArenaType>& TransientStrongRef<ArenaType>::operator=(const TransientStrongRef& other) {
  if (this == &other) return *this;
  Reset();
  arena_ = other.arena_;
  handle_ = other.handle_;
  if (arena_ != nullptr) arena_->AddRef(handle_);
  return *this;
}

template <class ArenaType>
inline TransientStrongRef<ArenaType>::TransientStrongRef(TransientStrongRef&& other) noexcept
    : arena_(std::exchange(other.arena_, nullptr)),
      handle_(std::exchange(other.handle_, GenHandle{})) {}

template <class ArenaType>
inline TransientStrongRef<ArenaType>& TransientStrongRef<ArenaType>::operator=(TransientStrongRef&& other) noexcept {
  if (this == &other) return *this;
  Reset();
  arena_ = std::exchange(other.arena_, nullptr);
  handle_ = std::exchange(other.handle_, GenHandle{});
  return *this;
}

template <class ArenaType>
inline TransientStrongRef<ArenaType>::~TransientStrongRef() { Reset(); }

template <class ArenaType>
inline void TransientStrongRef<ArenaType>::Reset() {
  if (arena_ != nullptr) arena_->Release(handle_);
  arena_ = nullptr;
  handle_ = GenHandle{};
}


} // namespace veng
