#include "voxengine/core/storage.h"

#include <array>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>

struct StorageCollisionValue {
  uint32_t value = 0;

  bool operator==(const StorageCollisionValue& other) const noexcept {
    return value == other.value;
  }
};

struct StorageLargeCopyTrackedPayload {
  static volatile uint32_t copyCount;

  std::array<uint8_t, 6144> bytes{};

  StorageLargeCopyTrackedPayload() = default;
  StorageLargeCopyTrackedPayload(const StorageLargeCopyTrackedPayload& other)
      : bytes(other.bytes) {
    ++copyCount;
  }
  StorageLargeCopyTrackedPayload& operator=(
      const StorageLargeCopyTrackedPayload& other) {
    bytes = other.bytes;
    ++copyCount;
    return *this;
  }
  StorageLargeCopyTrackedPayload(StorageLargeCopyTrackedPayload&&) noexcept =
      default;
  StorageLargeCopyTrackedPayload& operator=(
      StorageLargeCopyTrackedPayload&&) noexcept = default;

  bool operator==(
      const StorageLargeCopyTrackedPayload& other) const noexcept {
    return bytes == other.bytes;
  }
};

volatile uint32_t StorageLargeCopyTrackedPayload::copyCount = 0;

namespace std {

template <>
struct hash<StorageCollisionValue> {
  size_t operator()(const StorageCollisionValue&) const noexcept {
    return 0xC0111DEu;
  }
};

template <>
struct hash<StorageLargeCopyTrackedPayload> {
  size_t operator()(const StorageLargeCopyTrackedPayload& value) const
      noexcept {
    return static_cast<size_t>(value.bytes[0]);
  }
};

}  // namespace std

static void Check(bool condition, const char* expression) {
  if (!condition) {
    std::cerr << "check failed: " << expression << std::endl;
    std::exit(EXIT_FAILURE);
  }
}

int main() {
  for (bool single : {false, true}) {
    veng::Storage<int> storage;
    if (single) storage.UseOneObjectPerAllocation();
    Check(!storage.MakeReadView().Lookup(0), "empty page view");
    for (int i = 0; i < 300; ++i) storage.Insert(i);
    storage.Remove(42);
    const auto view = storage.MakeReadView();
    Check(!view.Lookup(42), "missing slot");
    const auto* item = storage.Lookup(256);
    for (unsigned i = 300; i < 1100; ++i) storage.Put(i, static_cast<int>(i));
    Check(view.Lookup(256) == item && *item == 256, "stable page pointer");
    Check(*view.Lookup(299) == 299 && !view.Lookup(300), "published extent");
  }

  {
    veng::Storage<StorageCollisionValue> storage;
    const StorageCollisionValue first{11};
    const StorageCollisionValue second{29};

    const uint32_t firstIndex = storage.Insert(first);
    const uint32_t secondIndex = storage.Insert(second);
    const auto hash = std::hash<StorageCollisionValue>{}(first);
    const auto found = storage.InsertWithStatus(first, hash);
    Check(!found.second && found.first == firstIndex, "prehashed duplicate");
    Check(storage.FindWithHash(second, hash) == secondIndex, "prehashed collision");
    Check(firstIndex != secondIndex, "collision keeps distinct payloads");
    Check(*storage.Find(first) == firstIndex, "find first collision payload");
    Check(*storage.Find(second) == secondIndex, "find second collision payload");
    Check(storage.Insert(first) == firstIndex, "deduplicate first payload");
    Check(storage.Remove(firstIndex), "remove first collision payload");
    Check(!storage.Find(first).has_value(), "removed payload is absent");
    Check(*storage.Find(second) == secondIndex, "other collision survives");
  }

  {
    veng::Storage<int> storage;
    storage.Put(0, 77);
    storage.Put(1, 77);

    Check(*storage.Find(77) == 1u, "Put inserts at bucket head");
    Check(storage.Remove(1), "remove duplicate bucket head");
    Check(*storage.Find(77) == 0u, "Find falls back to older identity");
    Check(storage.Insert(77) == 0u, "Insert reuses older identity");
    Check(storage.Size() == 1u, "one identity remains");
  }

  {
    veng::Storage<int> storage;
    const uint32_t original = storage.Insert(10);
    Check(storage.Remove(original), "remove original slot");

    storage.Put(original, 20);
    Check(*storage.Find(20) == original, "Put revives original slot");
    const uint32_t other = storage.Insert(30);
    Check(other != original, "revived slot is no longer free");
    Check(*storage.Lookup(original) == 20, "revived payload survives");
    Check(*storage.Lookup(other) == 30, "new payload uses another slot");
  }

  {
    veng::Storage<StorageLargeCopyTrackedPayload> storage;
    StorageLargeCopyTrackedPayload payload;
    payload.bytes[0] = 0x5A;
    payload.bytes[6143] = 0xA5;
    StorageLargeCopyTrackedPayload::copyCount = 0;

    const uint32_t index = storage.Insert(payload);
    Check(StorageLargeCopyTrackedPayload::copyCount == 1u,
          "6144-byte payload has one necessary arena copy");

    const uint32_t copiesAfterArenaInsert =
        StorageLargeCopyTrackedPayload::copyCount;
    Check(*storage.Find(payload) == index, "large payload Find succeeds");
    Check(storage.Insert(payload) == index, "large payload deduplicates");
    Check(StorageLargeCopyTrackedPayload::copyCount == copiesAfterArenaInsert,
          "index operations do not copy the payload key");
  }

  return 0;
}
