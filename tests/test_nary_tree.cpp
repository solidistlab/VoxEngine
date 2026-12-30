#include "voxengine/tree/data/nary_tree.h"

#ifdef _MSC_VER
#pragma warning(disable : 4127)  // Constant conditions in test macros.
#endif

#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

static int g_testsPassed = 0;
static int g_testsFailed = 0;

#define TEST(name)                                                            \
  static void test_##name();                                                  \
  struct TestRegistrar_##name {                                               \
    TestRegistrar_##name() {                                                  \
      std::cout << "  RUN: " #name << std::endl;                              \
      try {                                                                   \
        test_##name();                                                        \
        std::cout << "  PASS: " #name << std::endl;                           \
        ++g_testsPassed;                                                      \
      } catch (const std::exception& e) {                                     \
        std::cout << "  FAIL: " #name << " — " << e.what() << std::endl;      \
        ++g_testsFailed;                                                      \
      } catch (...) {                                                         \
        std::cout << "  FAIL: " #name << " — unknown exception" << std::endl; \
        ++g_testsFailed;                                                      \
      }                                                                       \
    }                                                                         \
  } g_registrar_##name;                                                       \
  static void test_##name()

#define ASSERT_EQ(a, b)                                                                 \
  do {                                                                                  \
    if ((a) != (b)) {                                                                   \
      throw std::runtime_error(std::string(__FILE__) + ":" + std::to_string(__LINE__) + \
                               " ASSERT_EQ failed: " + #a " != " #b);                   \
    }                                                                                   \
  } while (false)

#define ASSERT_TRUE(x)                                                                  \
  do {                                                                                  \
    if (!(x)) {                                                                         \
      throw std::runtime_error(std::string(__FILE__) + ":" + std::to_string(__LINE__) + \
                               " ASSERT_TRUE failed: " #x);                             \
    }                                                                                   \
  } while (0)

#define ASSERT_FALSE(x) ASSERT_TRUE(!(x))

TEST(NodeHandle_Invalid) {
  auto h = veng::NodeHandle::Invalid();
  ASSERT_FALSE(h.IsValid());
  ASSERT_FALSE(h.IsLeaf());
  ASSERT_FALSE(h.IsInternal());
}

TEST(NodeHandle_Leaf) {
  auto h = veng::NodeHandle::Leaf(42);
  ASSERT_TRUE(h.IsValid());
  ASSERT_TRUE(h.IsLeaf());
  ASSERT_FALSE(h.IsInternal());
  ASSERT_EQ(h.GetIndex(), 42u);
}

TEST(NodeHandle_Internal) {
  auto h = veng::NodeHandle::Internal(7);
  ASSERT_TRUE(h.IsValid());
  ASSERT_FALSE(h.IsLeaf());
  ASSERT_TRUE(h.IsInternal());
  ASSERT_EQ(h.GetIndex(), 7u);
}

TEST(NodeHandle_Equality) {
  auto a = veng::NodeHandle::Leaf(1);
  auto b = veng::NodeHandle::Leaf(1);
  auto c = veng::NodeHandle::Leaf(2);
  auto d = veng::NodeHandle::Internal(1);
  ASSERT_TRUE(a == b);
  ASSERT_TRUE(a != c);
  ASSERT_TRUE(a != d);
}

TEST(NodeHandle_Hash) {
  auto a = veng::NodeHandle::Leaf(1);
  auto b = veng::NodeHandle::Leaf(1);
  std::hash<veng::NodeHandle> hasher;
  ASSERT_EQ(hasher(a), hasher(b));
}

struct CollisionValue {
  int value;
  bool operator==(const CollisionValue& other) const { return value == other.value; }
};
namespace std {
template <> struct hash<CollisionValue> {
  size_t operator()(const CollisionValue&) const noexcept { return 7; }
};
}

TEST(Storage_CollisionsAndCopy) {
  veng::Storage<CollisionValue> source;
  const auto a = source.Insert({11});
  const auto b = source.Insert({22});
  ASSERT_TRUE(a != b);
  ASSERT_EQ(source.Insert({11}), a);
  auto copy = source;
  source.Put(a, {33});
  ASSERT_FALSE(source.Find({11}).has_value());
  ASSERT_EQ(source.Find({22}).value(), b);
  ASSERT_EQ(copy.Find({11}).value(), a);
  ASSERT_EQ(copy.Lookup(a)->value, 11);
  ASSERT_TRUE(source.Remove(b));
  ASSERT_EQ(source.Insert({44}), b);
  ASSERT_EQ(source.Lookup(a)->value, 33);
}

TEST(Storage_AliasedGrowthAndOccupiedFreeSlot) {
  veng::Storage<int> source;
  source.Put(0, 17);
  source.Put(4096, *source.Lookup(0));
  ASSERT_EQ(*source.Lookup(0), 17);
  ASSERT_EQ(source.Find(17).value(), 4096u);
  ASSERT_TRUE(source.Remove(0));
  ASSERT_EQ(source.Find(17).value(), 4096u);
  source.Put(0, 23);
  const auto inserted = source.Insert(29);
  ASSERT_TRUE(inserted != 0u);
  ASSERT_EQ(*source.Lookup(0), 23);
  ASSERT_EQ(source.Find(23).value(), 0u);
}

TEST(Storage_CanonicalInsertionPreservesOccupiedIndexOnHit) {
  veng::Storage<CollisionValue> storage;
  storage.Put(0, {11});
  storage.Put(1, {22});
  auto found = storage.FindOrPutAt(1, {11});
  ASSERT_EQ(found.first, 0u);
  ASSERT_FALSE(found.second);
  ASSERT_EQ(storage.Lookup(1)->value, 22);
  auto inserted = storage.FindOrPutAt(1, {33});
  ASSERT_EQ(inserted.first, 1u);
  ASSERT_TRUE(inserted.second);
  ASSERT_FALSE(storage.Find({22}).has_value());
  ASSERT_EQ(storage.Find({11}).value(), 0u);
  ASSERT_EQ(storage.Find({33}).value(), 1u);
  auto alias = storage.FindOrPutAt(4096, *storage.Lookup(0));
  ASSERT_EQ(alias.first, 0u);
  ASSERT_FALSE(alias.second);
  ASSERT_EQ(storage.Capacity(), 2u);
}


TEST(Storage_InsertDedup) {
  veng::Storage<int> s;
  uint32_t i1 = s.Insert(10);
  uint32_t i2 = s.Insert(10);
  uint32_t i3 = s.Insert(20);
  ASSERT_EQ(i1, i2);
  ASSERT_TRUE(i1 != i3);
  ASSERT_EQ(s.Size(), 2u);
}

TEST(Storage_Lookup) {
  veng::Storage<int> s;
  uint32_t idx = s.Insert(42);
  const int* val = s.Lookup(idx);
  ASSERT_TRUE(val != nullptr);
  ASSERT_EQ(*val, 42);
  ASSERT_TRUE(s.Lookup(999) == nullptr);
}

TEST(Storage_Find) {
  veng::Storage<int> s;
  s.Insert(42);
  auto result = s.Find(42);
  ASSERT_TRUE(result.has_value());
  auto missing = s.Find(99);
  ASSERT_FALSE(missing.has_value());
}

TEST(Storage_Remove) {
  veng::Storage<int> s;
  uint32_t idx = s.Insert(42);
  ASSERT_TRUE(s.Remove(idx));
  ASSERT_FALSE(s.Remove(idx));
  ASSERT_EQ(s.Size(), 0u);
}

TEST(Storage_Put) {
  veng::Storage<int> s;
  s.Put(5, 100);
  const int* val = s.Lookup(5);
  ASSERT_TRUE(val != nullptr);
  ASSERT_EQ(*val, 100);
}

TEST(Storage_PutOverwrite) {
  veng::Storage<int> s;
  s.Put(3, 10);
  s.Put(3, 20);
  const int* val = s.Lookup(3);
  ASSERT_TRUE(val != nullptr);
  ASSERT_EQ(*val, 20);
}

TEST(LeafBlock_2D) {
  veng::LeafBlock<4, uint8_t, 2> block;
  block.Get(2, 3) = 42;
  ASSERT_EQ(block.Get(2, 3), 42);
  ASSERT_EQ(block[2 * 4 + 3], 42);
}


TEST(LeafBlock_Hash) {
  veng::LeafBlock<4, uint8_t, 2> a;
  veng::LeafBlock<4, uint8_t, 2> b;
  ASSERT_EQ(a.Hash(), b.Hash());
  a.Get(0, 0) = 1;
  ASSERT_TRUE(a.Hash() != b.Hash());
}

TEST(LeafBlock_Equality) {
  veng::LeafBlock<4, uint8_t, 2> a;
  veng::LeafBlock<4, uint8_t, 2> b;
  ASSERT_TRUE(a == b);
  a.Get(0, 0) = 1;
  ASSERT_TRUE(a != b);
}

TEST(LeafBlock_Fill) {
  veng::LeafBlock<4, uint8_t, 2> block;
  block.Fill(99);
  for (uint32_t y = 0; y < 4; ++y) {
    for (uint32_t x = 0; x < 4; ++x) {
      ASSERT_EQ(block.Get(x, y), 99);
    }
  }
}

TEST(TopoNode_Default) {
  veng::TopoNode<8> node;
  for (uint32_t i = 0; i < 8; ++i) {
    ASSERT_FALSE(node.GetChild(i).IsValid());
  }
}

TEST(TopoNode_SetChild) {
  veng::TopoNode<8> node;
  auto leaf = veng::NodeHandle::Leaf(0);
  node.SetChild(3, leaf);
  ASSERT_EQ(node.GetChild(3), leaf);
}

TEST(TopoNode_Hash) {
  veng::TopoNode<4> a;
  veng::TopoNode<4> b;
  ASSERT_EQ(a.Hash(), b.Hash());
  a.SetChild(0, veng::NodeHandle::Leaf(1));
  ASSERT_TRUE(a.Hash() != b.Hash());
}

TEST(TreeTopology_Initial) {
  veng::TreeTopology<8> topo;
  ASSERT_TRUE(topo.GetRoot().IsValid());
  ASSERT_TRUE(topo.GetRoot().IsInternal());
  ASSERT_EQ(topo.GetDepth(), 0u);
  ASSERT_EQ(topo.GetLeafCount(), 0u);
}

TEST(TreeTopology_CreateLeaf) {
  veng::TreeTopology<8> topo;
  auto leaf = topo.CreateLeaf();
  ASSERT_TRUE(leaf.IsLeaf());
  ASSERT_EQ(leaf.GetIndex(), 0u);
  ASSERT_EQ(topo.GetLeafCount(), 1u);

  auto leaf2 = topo.CreateLeaf();
  ASSERT_EQ(leaf2.GetIndex(), 1u);
  ASSERT_EQ(topo.GetLeafCount(), 2u);
}

TEST(TreeTopology_AttachChild) {
  veng::TreeTopology<8> topo;
  auto leaf = topo.CreateLeaf();
  auto root = topo.GetRoot();

  auto newRoot = topo.AttachChild(root, 0, leaf);
  ASSERT_TRUE(newRoot.IsInternal());
  ASSERT_EQ(topo.GetDepth(), 1u);

  const auto* node = topo.LookupNode(newRoot);
  ASSERT_TRUE(node != nullptr);
  ASSERT_EQ(node->GetChild(0), leaf);
}

TEST(TreeTopology_DepthTracking) {
  veng::TreeTopology<8> topo;
  auto root = topo.GetRoot();

  auto leaf = topo.CreateLeaf();
  auto level1 = topo.AttachChild(root, 0, leaf);
  ASSERT_EQ(topo.GetDepth(), 1u);

  auto leaf2 = topo.CreateLeaf();
  auto level1v2 = topo.AttachChild(level1, 1, leaf2);
  (void)level1v2;
  ASSERT_EQ(topo.GetDepth(), 1u);

  // Unattached nodes must leave the published depth unchanged.
  auto deepLeaf = topo.CreateLeaf();
  veng::TopoNode<8> innerNode;
  innerNode.SetChild(0, deepLeaf);
  auto deepLeaf2 = topo.CreateLeaf();
  (void)deepLeaf2;
  ASSERT_EQ(topo.GetDepth(), 1u);
}

TEST(TreeTopology_RecomputeDepth) {
  veng::TreeTopology<8> topo;
  auto root = topo.GetRoot();
  auto leaf = topo.CreateLeaf();
  topo.AttachChild(root, 0, leaf);
  ASSERT_EQ(topo.GetDepth(), 1u);

  topo.RecomputeDepth();
  ASSERT_EQ(topo.GetDepth(), 1u);
}

TEST(TreeTopology_Clear) {
  veng::TreeTopology<8> topo;
  auto leaf = topo.CreateLeaf();
  topo.AttachChild(topo.GetRoot(), 0, leaf);
  ASSERT_EQ(topo.GetDepth(), 1u);

  topo.Clear();
  ASSERT_EQ(topo.GetDepth(), 0u);
  ASSERT_EQ(topo.GetLeafCount(), 0u);
}

TEST(NaryTree_KnownHeightMatchesBulkConstruction) {
  using Block = veng::LeafBlock<4, uint8_t, 3>;
  veng::NaryTree<Block> tree;
  Block material;
  material.Fill(7);
  auto leaf = tree.CreateLeaf(material);
  std::array<veng::NodeHandle, 8> children;
  children.fill(leaf);
  auto first = tree.BuildInternalAtHeight(children, 1);
  ASSERT_EQ(first, tree.BuildInternal(children));
  children.fill(first);
  auto root = tree.BuildInternalAtHeight(children, 2);
  ASSERT_EQ(root, tree.BuildInternal(children));
  ASSERT_EQ(tree.GetDepth(), 2u);
  ASSERT_EQ(tree.topology()->GetNodeLevel(root), 2u);
  auto copy = tree.DeepClone();
  ASSERT_EQ(copy->LookupNode(root)->GetChild(3), first);
  ASSERT_EQ(copy->GetLeafBlock(leaf)->Get(1, 2, 3), 7);
}

TEST(NaryTree_SetRootRecomputesSubtreeHeights) {
  using Block = veng::LeafBlock<4, uint8_t, 3>;
  veng::NaryTree<Block> tree;
  Block material;
  material.Fill(7);
  const auto leaf = tree.CreateLeaf(material);
  std::array<veng::NodeHandle, 8> children;
  children.fill(leaf);
  const auto lower = tree.BuildInternalAtHeight(children, 1);
  children.fill(lower);
  const auto root = tree.BuildInternalAtHeight(children, 2);

  // Rerooting must preserve subtree heights.
  tree.topology()->SetRoot(root);
  ASSERT_EQ(tree.GetDepth(), 2u);
  ASSERT_EQ(tree.topology()->GetNodeLevel(root), 2u);
  ASSERT_EQ(tree.topology()->GetNodeLevel(lower), 1u);
  ASSERT_EQ(tree.topology()->GetNodeLevel(leaf), 0u);
}


TEST(NaryTree_QuadTree) {
  using Block2D = veng::LeafBlock<4, uint8_t, 2>;
  veng::QuadTree<Block2D> qt;
  constexpr uint32_t expectedN = 4u;
  ASSERT_EQ(veng::QuadTree<Block2D>::N, expectedN);

  auto leaf = qt.CreateLeaf();
  auto root = qt.GetRoot();
  auto newRoot = qt.AttachChild(root, 0, leaf);
  (void)newRoot;
  ASSERT_EQ(qt.GetDepth(), 1u);
}

class CountVisitor : public veng::TopologyVisitor<8> {
public:
  int internalCount = 0;
  int leafCount = 0;

  bool VisitInternal(veng::NodeHandle, const veng::TopoNode<8>&, uint32_t) override {
    ++internalCount;
    return true;
  }

  void VisitLeaf(veng::NodeHandle, uint32_t) override { ++leafCount; }
};


TEST(Storage_FrozenSnapshotsIsolateWritesAndRecycle) {
  veng::Storage<int> source;
  source.Put(0,10); source.Put(1,20); source.Put(2,30);
  source.Remove(1);
  auto fork=source;
  auto nested=fork;
  ASSERT_EQ(fork.Insert(40),1u);
  ASSERT_EQ(source.Insert(50),1u);
  ASSERT_TRUE(nested.Lookup(1)==nullptr);
  source.Put(0,60);
  ASSERT_EQ(*fork.Lookup(0),10);
  ASSERT_EQ(*nested.Lookup(0),10);
  fork.Put(2,*fork.Lookup(0));
  ASSERT_EQ(*fork.Lookup(2),10);
  ASSERT_EQ(*nested.Lookup(2),30);
  ASSERT_EQ(*source.Lookup(2),30);
  ASSERT_EQ(*fork.Find(10),2u);
  ASSERT_EQ(*nested.Find(10),0u);
  nested.Put(3,30);
  ASSERT_EQ(*nested.Find(30),3u);
  nested.Remove(3);
  ASSERT_EQ(*nested.Find(30),2u);
  ASSERT_EQ(*source.Find(30),2u);
  nested.Clear();
  ASSERT_EQ(nested.Capacity(),0u);
  ASSERT_EQ(*source.Lookup(0),60);
}


TEST(AppendOnlyForkSharesPayloadAndKeepsIndependentRoots) {
  using Block = veng::LeafBlock<4, uint8_t, 3>;
  veng::NaryTree<Block> source;
  Block a; a.Fill(7);
  const auto leaf=source.CreateLeaf(a);
  std::array<veng::NodeHandle,8> children; children.fill(leaf);
  const auto root=source.BuildInternal(children);
  source.topology()->SetRootDirect(root);
  auto fork=source.ForkAppendOnly();
  ASSERT_TRUE(fork->GetLeafBlock(leaf)==source.GetLeafBlock(leaf));
  ASSERT_TRUE(fork->LookupNode(root)==source.LookupNode(root));
  Block b; b.Fill(11);
  const auto other=fork->CreateLeaf(b);
  children[0]=other;
  const auto next=fork->BuildInternal(children);
  fork->topology()->SetRootDirect(next);
  ASSERT_TRUE(source.GetRoot()==root);
  ASSERT_TRUE(source.LookupNode(root)->GetChild(0)==leaf);
  ASSERT_TRUE(fork->GetRoot()==next);
  // Sibling forks must share the allocation counter.
  auto sibling=source.ForkAppendOnly();
  Block c; c.Fill(15);
  const auto third=sibling->CreateLeaf(c);
  ASSERT_TRUE(third!=other);
  ASSERT_EQ((*fork->GetLeafBlock(other))[0],11);
  auto clone=fork->DeepClone();
  clone->SetLeafBlock(other,c);
  ASSERT_EQ((*fork->GetLeafBlock(other))[0],11);
  ASSERT_EQ((*clone->GetLeafBlock(other))[0],15);
}

int main() {
  std::cout << "=== nary_tree test suite ===" << std::endl;
  std::cout << "\nResults: " << g_testsPassed << " passed, " << g_testsFailed << " failed"
            << std::endl;
  return g_testsFailed > 0 ? 1 : 0;
}

TEST(AppendOnlyLevelViewsRemainIndependent) {
  veng::TreeTopology<8> source;
  const auto leaf = source.CreateLeaf();
  source.SetNodeLevel(leaf, 7);
  const auto original = source.GetRoot();
  source.SetNodeLevel(original, UINT32_MAX);
  auto fork = source.ForkAppendOnly();
  ASSERT_EQ(fork->GetNodeLevel(original), UINT32_MAX);
  fork->SetNodeLevel(leaf, 12);
  ASSERT_EQ(source.GetNodeLevel(leaf), 7u);
  source.SetNodeLevel(leaf, 9);
  ASSERT_EQ(fork->GetNodeLevel(leaf), 12u);
  std::array<veng::NodeHandle, 8> children;
  children.fill(leaf);
  const auto parent = fork->BuildInternal(children);
  ASSERT_EQ(fork->GetNodeLevel(parent), 13u);
  ASSERT_EQ(source.GetNodeLevel(parent), 0u);
  ASSERT_EQ(source.GetRoot(), original);
  auto next = fork->ForkAppendOnly();
  next->SetNodeLevel(parent, 23);
  ASSERT_EQ(fork->GetNodeLevel(parent), 13u);
  veng::TreeTopology<8> copied = *next;
  copied.SetNodeLevel(parent, 42);
  ASSERT_EQ(next->GetNodeLevel(parent), 23u);
  const auto same = fork->BuildInternal(children);
  ASSERT_EQ(same, parent);
}


TEST(StoragePagedAppendAndClone) {
  veng::Storage<int> source;
  const auto index=source.Insert(17);
  const auto* payload=source.Lookup(index);
  for (int i=100;i<5000;++i) source.Insert(i);
  ASSERT_TRUE(payload==source.Lookup(index));
  ASSERT_EQ(*payload,17);
  auto clone=source;
  clone.Put(index,18);
  ASSERT_EQ(*source.Lookup(index),17);
  ASSERT_EQ(*clone.Lookup(index),18);
  ASSERT_TRUE(clone.Remove(index));
  const auto recycled=clone.Insert(19);
  ASSERT_EQ(recycled,index);
  ASSERT_EQ(*source.Lookup(index),17);
  clone=source;
  ASSERT_EQ(*clone.Lookup(index),17);
  auto moved=std::move(clone);
  ASSERT_EQ(*moved.Lookup(index),17);
  ASSERT_EQ(clone.Capacity(),size_t(0));
  clone=std::move(moved);
  ASSERT_EQ(*clone.Lookup(index),17);
  ASSERT_EQ(moved.Capacity(),size_t(0));
  clone.Clear();
  ASSERT_EQ(clone.Capacity(),size_t(0));
  ASSERT_EQ(*source.Lookup(index),17);
}

TEST(StorageSingleProbeAllocationAndRollback) {
  veng::Storage<int> storage;
  unsigned allocations=0;
  const auto first=storage.FindOrInsert(7,[&]{ ++allocations; return 0u; });
  ASSERT_EQ(storage.FindOrInsert(7,[&]{ ++allocations; return 1u; }),first);
  ASSERT_EQ(allocations,1u);
  bool caught=false;
  try { storage.FindOrInsert(8,[]()->uint32_t { throw std::runtime_error("allocation failure"); }); }
  catch (const std::runtime_error&) { caught=true; }
  ASSERT_TRUE(caught);
  ASSERT_TRUE(!storage.Find(8).has_value());
  ASSERT_EQ(*storage.Lookup(first),7);
  ASSERT_EQ(storage.FindOrInsert(8,[]{return 1u;}),1u);
  ASSERT_EQ(*storage.Lookup(1),8);
}
