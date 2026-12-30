#include "voxengine/tree/ops/block_repack.h"
#include "voxengine/tree/ops/region_copy.h"
#include "voxengine/tree/walk/state_traversal.h"
#include "voxengine/tree/view/spatial_tree.h"
#include <cstring>
#include <future>
#include <iostream>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
void Check(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
template<unsigned Dim> void Repack() {
  using Small = veng::LeafBlock<2, uint32_t, Dim>;
  using Large = veng::LeafBlock<4, uint32_t, Dim>;
  Large input;
  for (unsigned i = 0; i < Large::TOTAL_CELLS; ++i) input[i] = i * 19 + 7;
  Large output; output.Fill(0);
  for (unsigned child = 0; child < (1u << Dim); ++child) {
    Small tile;
    std::vector<uint32_t> visited;
    veng::SplitBlockChild(tile, input, child, [&](uint32_t value) { visited.push_back(value); return value; });
    for (unsigned i = 0; i < Small::TOTAL_CELLS; ++i) {
      unsigned rest = i, largeIndex = 0, multiplier = 1;
      for (unsigned axis = Dim; axis-- > 0;) {
        const auto coordinate = (rest % 2) + ((child >> (Dim - axis - 1)) & 1u) * 2;
        largeIndex += coordinate * multiplier; multiplier *= 4; rest /= 2;
      }
      Check(tile[i] == input[largeIndex] && visited[i] == input[largeIndex], "split layout/conversion order changed");
    }
    veng::MergeBlockChild(output, tile, child, [](uint32_t v) { return v; });
  }
  Check(output == input, "repack roundtrip changed payload");
  bool failed = false;
  try { Small tile; veng::SplitBlockChild(tile, input, 0, [](uint32_t) -> uint32_t { throw std::runtime_error("convert"); }); }
  catch (const std::runtime_error&) { failed = true; }
  Check(failed, "conversion failure swallowed");
}
template<unsigned Dim> void Regions() {
  using Block = veng::LeafBlock<2, int, Dim>;
  using Spatial = veng::SpatialTree<Block>;
  auto storage = std::make_shared<typename Spatial::Tree>();
  Block payload;
  for (unsigned i = 0; i < Block::TOTAL_CELLS; ++i) payload[i] = int(i + 1);
  auto root = storage->CreateLeaf(payload);
  std::array<veng::NodeHandle, 1u << Dim> children;
  children.fill(root);
  // Shared layer with one hole.
  children[1] = veng::NodeHandle::Invalid();
  root = storage->BuildInternal(children);
  storage->topology()->SetRootDirect(root);
  typename Spatial::Domain domain;
  domain.extent = 2;
  for (unsigned axis = 0; axis < Dim; ++axis) domain.min[axis] = -2;
  Spatial spatial(storage, domain);
  std::array<int64_t, Dim> low{}, high{};
  low.fill(-3); high.fill(2);
  unsigned writes = 0, leaves = 0;
  veng::CopyTreeRegion(spatial, low, high, veng::RepeatLeafPayload{},
      [&](const auto& point, int value) {
        unsigned child = 0, local = 0;
        for (unsigned axis = 0; axis < Dim; ++axis) {
          Check(point[axis] >= -2 && point[axis] <= 1, "domain clipping failed");
          child = child * 2 + unsigned(point[axis] >= 0);
          local = local * 2 + unsigned((point[axis] + 2) % 2);
        }
        Check(child != 1 && value == int(local + 1), "DAG occurrence or payload copy changed");
        ++writes;
      }, veng::RejectRegionPayload{}, [&](auto, const auto&, auto) { ++leaves; });
  Check(leaves == (1u << Dim) - 1 && writes == leaves * Block::TOTAL_CELLS, "shared occurrences skipped/counted uniquely");
  std::array<int, Dim> extent{};
  extent.fill(3);
  extent[0] = 4;
  std::vector<int> first(Dim == 2 ? 12 : 36, -1), last(first);
  veng::CopyTreeToDense(*storage, 4, extent, first);
  veng::CopyTreeToDense(*storage, 4, extent, last,
                        [](int n) { return 2 * n; }, veng::DenseAxisOrder::LastFastest);
  for (std::size_t i = 0; i < first.size(); ++i) {
    std::size_t rest = i, reversed = 0;
    int child = 0, local = 0;
    for (int n : extent) {
      const int x = static_cast<int>(rest % n);
      rest /= n;
      reversed = reversed * n + x;
      child = child * 2 + x / 2;
      local = local * 2 + x % 2;
    }
    Check(first[i] == (child == 1 ? -1 : local + 1), "first axis fastest");
    Check(last[reversed] == (child == 1 ? -1 : 2 * (local + 1)), "last axis fastest");
  }
  first.pop_back();
  bool tooSmall = false;
  try { veng::CopyTreeToDense(*storage, 4, extent, first); }
  catch (const std::length_error&) { tooSmall = true; }
  Check(tooSmall, "short buffer");
  // An early leaf repeats at its original scale across the signed domain.
  storage = std::make_shared<typename Spatial::Tree>();
  storage->topology()->SetRootDirect(storage->CreateLeaf(payload));
  first.assign(last.size(), -1);
  veng::CopyTreeToDense(*storage, 8, extent, first);
  Check(first[0] == 1 && first[2] == -1, "dense export must not tile early leaves");
  domain.extent = 32;
  for (unsigned axis = 0; axis < Dim; ++axis) domain.min[axis] = std::numeric_limits<int32_t>::min();
  Spatial early(storage, domain);
  low.fill(std::numeric_limits<int32_t>::max() - 1LL);
  high.fill(std::numeric_limits<int32_t>::max());
  writes = 0;
  veng::CopyTreeRegion(early, low, high, veng::RepeatLeafPayload{}, [&](const auto& point, int value) {
    unsigned index = 0;
    for (unsigned axis = 0; axis < Dim; ++axis) index = index * 2 + unsigned((point[axis] - domain.min[axis]) % 2);
    Check(value == int(index + 1), "early terminal tiling/signed endpoint changed"); ++writes;
  });
  Check(writes == (1u << Dim), "large domain expanded instead of clipped");
  auto bad = high; bad[0] = low[0] - 1;
  bool failed = false;
  try { veng::CopyTreeRegion(early, low, bad, veng::RepeatLeafPayload{}, [](const auto&, int) {}); }
  catch (const std::invalid_argument&) { failed = true; }
  Check(failed, "invalid inclusive region accepted");
}
template <unsigned Dim>
void DenseImport() {
  using Block = veng::LeafBlock<2, int, Dim>;
  using Tree = veng::NaryTree<Block>;
  Tree tree(veng::EmptyTreeTopologyTag{});
  const auto leaf = [&](const Block& b) { return tree.CreateLeaf(b); };
  const auto node = [&](const auto& children) { return tree.BuildInternal(children); };
  std::array<uint64_t, Dim> origin{};
  std::array<uint32_t, Dim> shape{};
  std::array<int, Dim> extent{};
  origin.fill(1);
  shape.fill(3);
  extent.fill(4);
  shape[0] = 2;
  std::vector<int> values(Dim == 2 ? 6 : 18);
  for (std::size_t i = 0; i < values.size(); ++i) values[i] = int(i) + 1;
  for (auto order : {veng::DenseAxisOrder::FirstFastest, veng::DenseAxisOrder::LastFastest}) {
    const auto root = veng::CopyDenseToTree<Block>(1, origin, shape, values, -7, leaf, node, order);
    tree.topology()->SetRootDirect(root);
    std::vector<int> output(Dim == 2 ? 16 : 64, 0);
    veng::CopyTreeToDense(tree, 4, extent, output);
    for (std::size_t i = 0; i < output.size(); ++i) {
      bool inside = true;
      std::size_t index = 0;
      for (unsigned j = 0; j < Dim; ++j) {
        const auto axis = order == veng::DenseAxisOrder::FirstFastest ? Dim - 1 - j : j;
        const auto x = (i >> (2 * axis)) & 3u;
        if (x == 0 || x > shape[axis]) { inside = false; break; }
        index = index * shape[axis] + x - 1;
      }
      Check(output[i] == (inside ? values[index] : -7), "dense import padding or order");
    }
  }

  const auto uniform = veng::CopyDenseToTree<Block>(1, {}, {}, {}, -7, leaf, node);
  const auto* branch = tree.LookupNode(uniform);
  Check(branch && branch->GetChild(0) == branch->GetChild(1), "shared background");
  std::fill(values.begin(), values.end(), -7);
  Check(veng::CopyDenseToTree<Block>(1, origin, shape, values, -7, leaf, node) == uniform,
        "uniform input changed root");
  bool failed = false;
  try { veng::CopyDenseToTree<Block>(1, origin, shape, {}, -7, leaf, node); }
  catch (const std::length_error&) { failed = true; }
  Check(failed, "short input accepted");
  origin[0] = 3;
  failed = false;
  try { veng::CopyDenseToTree<Block>(1, origin, shape, values, -7, leaf, node); }
  catch (const std::out_of_range&) { failed = true; }
  Check(failed, "window outside root accepted");
}

void Traversals() {
  struct State { unsigned level, id; };
  using Frame = veng::TreeTraversalFrame<std::string, unsigned>;
  std::vector<unsigned> pre, post;
  std::map<unsigned, std::string> memo;
  bool inject = false;
  auto operation = veng::MakeTreeStateTraversal<State, std::string, 2>(
      [&](State s) -> Frame {
        pre.push_back(s.id);
        if (auto it = memo.find(s.id); it != memo.end()) return {it->second, {}};
        if (!s.level) {
          if (inject && s.id == 5) throw std::runtime_error("leaf");
          return {std::to_string(s.id), {}};
        }
        return {std::nullopt, s.id};
      }, [](State s, auto&, unsigned child) { return State{s.level - 1, s.id * 2 + child}; },
      [&](State, Frame& f, const auto& children) {
        post.push_back(f.context);
        return memo.emplace(f.context, "(" + children[0] + children[1] + ")").first->second;
      });
  inject = true;
  bool failed = false;
  try { operation.Traverse({2, 1}); } catch (const std::runtime_error&) { failed = true; }
  Check(failed && post.empty(), "failure assembled an unfinished ancestor");
  pre.clear(); inject = false;
  Check(operation.Traverse({2, 1}) == "((45)(67))", "ordered traversal changed");
  Check(pre == std::vector<unsigned>{1, 2, 4, 5, 3, 6, 7} && post == std::vector<unsigned>{2, 3, 1}, "pre/post order changed");
  // Join child work before assembling the parent.
  auto parallel = veng::MakeTreeStateTraversal<State, unsigned, 2>(
      [](State s) -> veng::TreeTraversalFrame<unsigned> { return s.level ? veng::TreeTraversalFrame<unsigned>{} : veng::TreeTraversalFrame<unsigned>{s.id, {}}; },
      [](State s, auto&, unsigned c) { return State{s.level - 1, s.id * 2 + c}; },
      [](State, auto&, const auto& c) { return c[0] + c[1]; },
      [](const State&, auto&, unsigned n, auto work, auto) {
        std::vector<std::future<unsigned&>> tasks;
        for (unsigned c = 0; c < n; ++c) tasks.push_back(std::async(std::launch::async, work, c));
        std::exception_ptr error;
        for (auto& task : tasks) try { task.get(); } catch (...) { error = std::current_exception(); }
        if (error) std::rethrow_exception(error);
      });
  Check(parallel.Traverse({2, 1}) == 22, "parallel scheduler returned before assembly");
}
}
int main() {
  try { Repack<2>(); Repack<3>(); Regions<2>(); Regions<3>(); DenseImport<2>(); DenseImport<3>(); Traversals();
    std::cout << "block repack, clipped occurrence copy, signed endpoints, ordered/planned/parallel traversal passed\n";
  } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
