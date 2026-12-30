#include <voxengine/tree/data/leaf_block.h>
#include <voxengine/core/storage.h>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <cstring>

namespace {
int comparisons = 0;
struct Bytes {
  uint8_t data[3]{};
  bool operator==(const Bytes& other) const {
    ++comparisons;
    return data[0] == other.data[0] && data[1] == other.data[1] && data[2] == other.data[2];
  }
};
struct Metadata { unsigned value = 0; };
struct Padded {
  uint8_t tag;
  uint32_t value;
  bool operator==(const Padded& other) const { return tag == other.tag && value == other.value; }
};
struct RawFloat { float value = 0; };
struct LogicalValue { int key = 0; int ignored = 0; };
struct ThrowingValue { bool operator==(const ThrowingValue&) const { return true; } };
volatile bool throwOnHash = true;
void Check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
}

template <> struct std::hash<Padded> {
  size_t operator()(const Padded& value) const { return value.value ^ value.tag; }
};
template <> struct std::hash<ThrowingValue> {
  size_t operator()(const ThrowingValue&) const {
    if (throwOnHash) throw std::runtime_error("hash failed");
    return 0;
  }
};

namespace veng {
template <> struct LeafValueTraits<Bytes> {
  static constexpr bool bytewise_equality = true;
};
template <> struct LeafValueTraits<RawFloat> : BytewiseLeafValueTraits<RawFloat> {};
template <> struct LeafValueTraits<LogicalValue> {
  static constexpr bool bytewise_equality = false;
  static size_t Hash(const LogicalValue& value) { return std::hash<int>{}(value.key); }
  static bool Equal(const LogicalValue& a, const LogicalValue& b) { return a.key == b.key; }
};
}

template <typename Scalar> void CheckSignedZero() {
  using Block = veng::LeafBlock<2, Scalar, 2>;
  Block positive, negative;
  positive.Fill(Scalar{0}); negative.Fill(-Scalar{0});
  Check(positive == negative && positive.Hash() == negative.Hash(), "equal zero blocks have different hashes");
  veng::Storage<Block> storage;
  const auto slot = storage.Insert(positive);
  Check(storage.Insert(negative) == slot, "signed zeros were not interned together");
  Check(storage.Find(negative) == slot, "signed-zero lookup missed the canonical block");
}

int main() {
  try {
    using Block = veng::LeafBlock<2, Bytes, 2, Metadata>;
    Block a, b;
    a.header.value = 1;
    b.header.value = 2;
    Check(a == b, "derived headers must not change equality");
    for (uint32_t cell = 0; cell < Block::TOTAL_CELLS; ++cell) {
      for (unsigned component = 0; component < 3; ++component) {
        b[cell].data[component] = 17;
        Check(a != b, "bytewise equality missed a changed byte");
        b[cell].data[component] = 0;
      }
    }
    Check(comparisons == 0, "opted-in bytewise policy called element equality");
    CheckSignedZero<float>(); CheckSignedZero<double>(); CheckSignedZero<long double>();
    using PaddedBlock = veng::LeafBlock<2, Padded, 2>;
    Padded first, second;
    std::memset(&first, 0x11, sizeof(first)); std::memset(&second, 0x22, sizeof(second));
    first.tag = second.tag = 3; first.value = second.value = 17;
    PaddedBlock pa, pb; pa.Fill(first); pb.Fill(second);
    Check(pa == pb && pa.Hash() == pb.Hash(), "padding changed value identity");
    veng::Storage<PaddedBlock> padded;
    const auto paddedSlot = padded.Insert(pa);
    Check(paddedSlot == padded.Insert(pb), "padded values were not interned together");
    using LogicalBlock = veng::LeafBlock<2, LogicalValue, 2>;
    LogicalBlock la, lb; la.Fill({7, 1}); lb.Fill({7, 99});
    Check(la == lb && la.Hash() == lb.Hash(), "custom hash/equality policy was not paired");
    using RawBlock = veng::LeafBlock<2, RawFloat, 2>;
    RawBlock ra, rb; ra.Fill({0.0f}); rb.Fill({-0.0f});
    Check(ra != rb, "byte identity lost signed zero");
    ra.Fill({std::numeric_limits<float>::quiet_NaN()}); rb = ra;
    veng::Storage<RawBlock> raw;
    const auto rawSlot = raw.Insert(ra);
    Check(ra == rb && raw.Insert(rb) == rawSlot, "byte identity lost stable NaN payload");
    using ThrowBlock = veng::LeafBlock<2, ThrowingValue, 2>;
    bool propagated = false;
    try { (void)std::hash<ThrowBlock>{}(ThrowBlock{}); }
    catch (const std::runtime_error&) { propagated = true; }
    Check(propagated, "value hash exceptions must propagate");
    veng::LeafBlock<2, float, 2> positive, negative;
    positive.Fill(0.0f);
    negative.Fill(-0.0f);
    Check(positive == negative, "default equality must preserve signed-zero semantics");
    positive[0] = std::numeric_limits<float>::quiet_NaN();
    negative[0] = positive[0];
    Check(positive != negative, "default equality must preserve NaN semantics");
    std::cout << "value-policy boundary checks passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
