#include <voxengine/core/bitmap_runs.h>
#include <voxengine/core/open_address.h>
#include <voxengine/core/shared_indexed_arena.h>
#include <voxengine/tree/ops/dag_algorithms.h>
#include <voxengine/tree/ops/hierarchy_components.h>
#include <voxengine/tree/ops/occurrence_copy.h>
#include <voxengine/tree/ops/uniform_subtree.h>
#include <voxengine/tree/walk/ordered_state_fold.h>
#include <voxengine/tree/walk/recursive_driver.h>
#include <voxengine/tree/walk/spatial_driver.h>
#include <voxengine/tree/walk/state_traversal.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <future>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {
void Check(bool value) {
  if (!value) throw std::runtime_error("complete mechanism oracle mismatch");
}
uint32_t Random() {
  static uint32_t word = 0x78167u;
  word = word * 1664525u + 1013904223u;
  return word;
}

void ReductionsAndPublication() {
  const std::array<std::array<unsigned, 2>, 3> links{
      {{{1, 2}}, {{3, 4}}, {{4, 5}}}};
  for (bool shortCircuit : {false, true}) {
    std::map<unsigned, bool> memo;
    std::vector<unsigned> stores, leaves;
    auto run = [&] {
      return veng::ReduceDagExternalMemo<bool, 2>(
          0u,
          [&](unsigned id) -> std::optional<bool> {
            auto found = memo.find(id);
            if (found != memo.end()) return found->second;
            return std::nullopt;
          },
          [&](unsigned id) -> std::optional<bool> {
            if (id < 3) return std::nullopt;
            leaves.push_back(id);
            return id == 3;
          },
          [&](unsigned id) { return links[id]; }, false,
          [](bool a, bool b) { return a || b; },
          [&](bool value) { return shortCircuit && value; },
          [&](unsigned id, bool value) {
            stores.push_back(id);
            memo.emplace(id, value);
          });
    };
    Check(run());
    Check(leaves == (shortCircuit ? std::vector<unsigned>{3}
                                  : std::vector<unsigned>{3, 4, 5}));
    const auto visits = stores.size();
    Check(run() && stores.size() == visits);
  }
  std::map<unsigned, unsigned> memo;
  std::vector<unsigned> built;
  bool fail = true;
  auto copy = [&] {
    return veng::MapDagExternalMemo<unsigned, 2>(
        0u,
        [&](unsigned id) -> std::optional<unsigned> {
          auto found = memo.find(id);
          return found == memo.end() ? std::nullopt
                                     : std::optional<unsigned>{found->second};
        },
        [](unsigned id) -> std::optional<unsigned> {
          if (id >= 3) return id * 10;
          return std::nullopt;
        },
        [&](unsigned id) { return links[id]; },
        [&](unsigned id, const auto& children) {
          built.push_back(id);
          if (id == 2 && fail)
            throw std::runtime_error("injected publication failure");
          return children[0] + children[1];
        },
        [&](unsigned id, unsigned value) { memo.emplace(id, value); });
  };
  bool rejected = false;
  try {
    (void)copy();
  } catch (const std::runtime_error&) {
    rejected = true;
  }
  Check(rejected && memo.count(1) && !memo.count(0) && !memo.count(2));
  fail = false;
  Check(copy() == 160 && std::count(built.begin(), built.end(), 1u) == 1);

  struct State {
    unsigned depth, seed;
  };
  auto oracle = [&](auto&& self, State at) -> unsigned {
    if (!at.depth) return at.seed;
    unsigned sum = at.seed;
    for (unsigned child = 0; child < 2; ++child)
      sum += self(self, State{at.depth - 1, sum + child});
    return sum;
  };
  auto fold = veng::MakeOrderedStateFold<State, unsigned, 2>(
      [](State at) {
        veng::TreeTraversalFrame<unsigned, unsigned> frame;
        if (!at.depth) frame.result = at.seed;
        frame.context = at.seed;
        return frame;
      },
      [](State at, auto& frame, unsigned child) {
        return State{at.depth - 1, frame.context + child};
      },
      [](State, auto& frame, unsigned, unsigned value) {
        frame.context += value;
        return true;
      },
      [](State, auto& frame) { return frame.context; });
  for (unsigned seed = 0; seed < 20; ++seed)
    Check(fold.Fold(State{4, seed}) == oracle(oracle, State{4, seed}));

  std::map<unsigned, unsigned> uniform;
  std::vector<unsigned> order;
  auto fill = [&](unsigned height) {
    return veng::ResolveUniformSubtree<unsigned>(
        height,
        [&](unsigned key) -> std::optional<unsigned> {
          auto found = uniform.find(key);
          if (found != uniform.end()) return found->second;
          return std::nullopt;
        },
        [](unsigned key) { return key == 0; },
        [](unsigned key) { return key - 1; }, [](unsigned) { return 0u; },
        [](unsigned, unsigned child) { return child + 7; },
        [&](unsigned key, unsigned value) {
          uniform.emplace(key, value);
          order.push_back(key);
        });
  };
  Check(fill(5) == 35 && order == std::vector<unsigned>({0, 1, 2, 3, 4, 5}));
  Check(fill(3) == 21 && order.size() == 6);
}

void JoinedPairSchedule() {
  struct State {
    unsigned depth, seed;
  };
  unsigned leaves = 0;
  std::vector<unsigned> descents;
  auto traversal = veng::MakeTreeStateTraversal<State, unsigned, 4>(
      [&](State at) {
        veng::TreeTraversalFrame<unsigned, unsigned> frame;
        frame.context = at.seed;
        if (!at.depth) {
          ++leaves;
          frame.result = at.seed;
        }
        return frame;
      },
      [&](State at, auto& frame, unsigned child) {
        descents.push_back(child);
        return State{at.depth - 1, frame.context + child};
      },
      [](State, auto& frame, const auto& children) {
        unsigned sum = frame.context;
        for (auto child : children) sum += child;
        return sum;
      },
      [](State, auto& frame, unsigned, auto work, auto bypass) {
        const std::array<unsigned, 4> pairs{0, 1, 2, 3};
        veng::EvaluateChildPairs(
            pairs,
            [&](unsigned child) {
              auto value = work(child);
              frame.context += value;
              return value;
            },
            [](unsigned first) { return first % 2 == 0; },
            [&](unsigned child, unsigned) {
              auto value = work(child);
              frame.context += value;
              return value;
            },
            [&](unsigned child) { bypass(child, 10); },
            [&](unsigned, unsigned, unsigned last) {
              frame.context += 2 * last;
            });
      });
  Check(traversal.Traverse(State{1, 1}) == 79);
  Check(leaves == 3 && descents == std::vector<unsigned>({0, 2, 3}));
}

void BitmapOracles() {
  for (unsigned trial = 0; trial < 1000; ++trial) {
    std::vector<uint64_t> words(32);
    std::array<bool, 2048> dense{};
    for (unsigned edit = 0; edit < 9; ++edit) {
      const auto first = Random() % 1900;
      const auto length = Random() % 148;
      veng::bitmap::SetBitRange(words, first, length);
      for (unsigned at = first; at < first + length; ++at) dense[at] = true;
    }
    const auto first = Random() % 1700, length = Random() % 300;
    bool any = false, all = true;
    for (unsigned at = first; at < first + length; ++at) {
      any |= dense[at];
      all &= dense[at];
    }
    Check(veng::bitmap::BitRangeHasAny(words, first, length) == any);
    Check(veng::bitmap::BitRangeIsAll(words, first, length) == all);
    for (bool selected : {false, true}) {
      std::vector<std::pair<unsigned, unsigned>> actual, expected;
      (void)veng::VisitBitmapRuns(words, first, length, selected,
                                  [&](auto a, auto b) {
                                    actual.emplace_back(a, b);
                                    return false;
                                  });
      for (unsigned at = 0; at < length;) {
        while (at < length && dense[first + at] != selected) ++at;
        const auto begin = at;
        while (at < length && dense[first + at] == selected) ++at;
        if (at > begin) expected.emplace_back(begin, at);
      }
      Check(actual == expected);
    }
  }
  const std::array<std::pair<unsigned, unsigned>, 6> intervals{
      {{0, 3}, {4, 8}, {9, 10}, {2, 5}, {7, 9}, {10, 11}}};
  std::set<std::pair<size_t, size_t>> actual, expected;
  (void)veng::JoinSortedIntervals(
      size_t{0}, size_t{3}, size_t{3}, size_t{6},
      [&](size_t i) { return intervals[i].first; },
      [&](size_t i) { return intervals[i].second; },
      [&](size_t i, size_t j) {
        actual.emplace(i, j);
        return false;
      });
  for (size_t i = 0; i < 3; ++i)
    for (size_t j = 3; j < 6; ++j)
      if (intervals[i].first < intervals[j].second &&
          intervals[j].first < intervals[i].second)
        expected.emplace(i, j);
  Check(actual == expected);
}

void ProbeAndOwnership() {
  struct Slot {
    uint64_t hash = 0;
    unsigned key = 0, value = 0;
  };
  std::vector<Slot> slots(8);
  auto insert = [&](unsigned key, unsigned value) {
    auto found = veng::ProbeOpenAddress<unsigned>(
        slots.size(), 4, [&](size_t at) -> std::optional<unsigned> {
          auto& slot = slots[at];
          if (!slot.hash) {
            slot = {4, key, value};
            return value;
          }
          if (slot.key == key) return slot.value;
          return std::nullopt;
        });
    Check(found.has_value());
  };
  for (unsigned i = 0; i < 8; ++i) insert(i, i * 3);
  Check(!veng::ProbeOpenAddress<unsigned>(
      slots.size(), 4,
      [](size_t) -> std::optional<unsigned> { return std::nullopt; }));
  std::vector<unsigned> rehashed;
  veng::RehashOpenAddress(
      slots, 16, [](const auto&, const auto&) {},
      [](const Slot& slot) { return slot.hash != 0; },
      [&](const Slot& slot) {
        rehashed.push_back(slot.key);
        insert(slot.key, slot.value);
      });
  Check(rehashed == std::vector<unsigned>({4, 5, 6, 7, 0, 1, 2, 3}));
  for (unsigned i = 0; i < 8; ++i) {
    auto found = veng::ProbeOpenAddress<unsigned>(
        slots.size(), 4, [&](size_t at) -> std::optional<unsigned> {
          if (slots[at].hash && slots[at].key == i) return slots[at].value;
          return std::nullopt;
        });
    Check(found && *found == i * 3);
  }
  std::vector<unsigned> cloned;
  Check(veng::CopySharedOccurrenceSuffix(
      4, [](unsigned depth) { return depth == 2 ? 2 : 1; },
      [&] {
        cloned.push_back(4);
        return 100u;
      },
      [&](unsigned depth, unsigned child) {
        cloned.push_back(depth);
        return child + 1;
      },
      [&](unsigned depth, unsigned child) {
        Check(depth == 1 && child == 102);
      }));
  Check(cloned == std::vector<unsigned>({4, 3, 2}));
  unsigned unnecessaryClones = 0;
  Check(!veng::CopySharedOccurrenceSuffix(
      4, [](unsigned) { return 1; },
      [&]() -> unsigned {
        ++unnecessaryClones;
        return 0u;
      },
      [](unsigned, unsigned) { return 0u; }, [](unsigned, unsigned) {}));
  Check(unnecessaryClones == 0);
  veng::CopyOnWriteArray<int, 4> payload(std::array<int, 4>{1, 2, 3, 4});
  auto snapshot = payload;
  Check(std::as_const(payload).data() == std::as_const(snapshot).data());
  payload[0] = 8;
  Check(snapshot[0] == 1 && payload[0] == 8);
  veng::SharedIndexedArena<unsigned> arena;
  arena.push_back(3);
  auto shared = arena;
  shared.push_back(5);
  Check(arena.size() == 2 && arena[1] == 5);
}

void SpatialOrder() {
  std::vector<unsigned> order;
  veng::VisitSpatialTreeOccurrences<3>(
      0u, std::array<int64_t, 3>{-2, -2, -2}, uint64_t{4},
      [&](unsigned id, const auto& region) {
        if (id == 0) return true;
        Check(region.depth == 1 && region.span == 2);
        const unsigned slot = id - 1;
        for (unsigned axis = 0; axis < 3; ++axis)
          Check(region.minimum[axis] ==
                -2 + int64_t((slot >> (2 - axis)) & 1) * 2);
        order.push_back(id);
        return false;
      },
      [](unsigned, unsigned child) { return child + 1; },
      [](unsigned slot) {
        return ((slot & 1) << 2) | (slot & 2) | (slot >> 2);
      });
  Check(order == std::vector<unsigned>({1, 5, 3, 7, 2, 6, 4, 8}));
  const auto sum = veng::BuildSpatialTreeRegions<unsigned>(
      veng::TreeRegion<3, int64_t, uint64_t>{{0, 0, 0}, 4, 0},
      [](const auto& region) -> std::optional<unsigned> {
        if (region.span != 2) return std::nullopt;
        return unsigned(region.minimum[0] * 2 + region.minimum[1] +
                        region.minimum[2] / 2);
      },
      [](const auto&, const auto& children) {
        unsigned sum = 0;
        for (auto child : children) sum += child;
        return sum;
      });
  Check(sum == 28);
}
void StackLocalDriver() {
  std::vector<unsigned> order;
  auto tree = veng::MakeRecursiveTreeDriver<unsigned, unsigned>(
      [&](unsigned depth, auto& children) -> unsigned {
        if (!depth) return 1;
        unsigned sum = 0;
        children.ForEach(3, [&](unsigned slot, auto&& descend) {
          order.push_back(depth * 10 + slot);
          sum += descend(depth - 1);
        });
        return sum;
      });
  Check(tree.Traverse(2) == 9);
  Check(order == std::vector<unsigned>(
                     {20, 10, 11, 12, 21, 10, 11, 12, 22, 10, 11, 12}));
  unsigned seen = 0;
  auto stop = veng::MakeRecursiveTreeDriver<unsigned, void>(
      [&](unsigned depth, auto& children) -> void {
        ++seen;
        if (!depth) return;
        children.ForEach(8, [&](unsigned slot, auto&& descend) {
          descend(depth - 1);
          return slot < 1;
        });
      });
  stop.Traverse(2);
  Check(seen == 7);
  unsigned sum = 0;
  auto thrower = veng::MakeRecursiveTreeDriver<unsigned, unsigned>(
      [&](unsigned state, auto& children) -> unsigned {
        if (state < 3) {
          if (state == 1) throw std::runtime_error("child failure");
          return state;
        }
        children.ForEach(
            3, [](unsigned slot) { return slot; },
            [&](unsigned, unsigned value) { sum += value; });
        return sum;
      });
  bool failed = false;
  try {
    (void)thrower.Traverse(3);
  } catch (const std::runtime_error&) {
    failed = true;
  }
  Check(failed && sum == 0);
}
void HierarchyFaceOracle() {
  struct Node {
    bool branch = false;
    std::array<unsigned, 8> data{};
  };
  struct View {
    const std::vector<Node>& nodes;
    veng::HierarchyLabelKind Kind(unsigned id) const {
      return nodes[id].branch ? veng::HierarchyLabelKind::Branch
                              : veng::HierarchyLabelKind::Block;
    }
    unsigned Component(unsigned) const { return 0; }
    unsigned Cell(unsigned id, unsigned slot) const {
      return nodes[id].data[slot];
    }
    unsigned Child(unsigned id, unsigned slot) const {
      return nodes[id].data[slot];
    }
  };
  for (unsigned trial = 0; trial < 100; ++trial) {
    std::vector<Node> nodes(18);
    nodes[0].branch = nodes[9].branch = true;
    unsigned dense[2][4][4][4]{};
    for (unsigned tree = 0; tree < 2; ++tree)
      for (unsigned child = 0; child < 8; ++child) {
        unsigned leaf = tree * 9 + child + 1;
        nodes[tree * 9].data[child] = leaf;
        for (unsigned x = 0; x < 2; ++x)
          for (unsigned y = 0; y < 2; ++y)
            for (unsigned z = 0; z < 2; ++z) {
              unsigned value = Random() % 7;
              nodes[leaf].data[4 * x + 2 * y + z] = value;
              dense[tree][(child / 4) * 2 + x][((child / 2) % 2) * 2 + y]
                   [(child % 2) * 2 + z] = value;
            }
      }
    for (unsigned axis = 0; axis < 3; ++axis)
      for (unsigned maximum = 0; maximum < 2; ++maximum) {
        std::vector<std::pair<unsigned, unsigned>> expected, actual;
        for (unsigned u = 0; u < 4; ++u)
          for (unsigned v = 0; v < 4; ++v) {
            const unsigned firstPlane = maximum ? 3u : 0u,
                           secondPlane = maximum ? 0u : 3u;
            unsigned av = 0, bv = 0;
            if (axis == 0) {
              av = dense[0][firstPlane][u][v];
              bv = dense[1][secondPlane][u][v];
            } else if (axis == 1) {
              av = dense[0][u][firstPlane][v];
              bv = dense[1][u][secondPlane][v];
            } else {
              av = dense[0][u][v][firstPlane];
              bv = dense[1][u][v][secondPlane];
            }
            if (av && bv) expected.emplace_back(av, bv);
          }
        bool joined = veng::JoinHierarchyFaces(
            View{nodes}, 0, maximum != 0, 9, maximum == 0, axis, 0, 1, 2,
            [&](unsigned a, unsigned b) { actual.emplace_back(a, b); });
        std::sort(actual.begin(), actual.end());
        std::sort(expected.begin(), expected.end());
        if (actual != expected || joined != !expected.empty()) {
          std::cerr << "face mismatch trial=" << trial << " axis=" << axis
                    << " max=" << maximum << " joined=" << joined
                    << " actual=" << actual.size()
                    << " expected=" << expected.size() << "\n";
          for (auto x : actual)
            std::cerr << "A " << x.first << "," << x.second << "\n";
          for (auto x : expected)
            std::cerr << "E " << x.first << "," << x.second << "\n";
          Check(false);
        }
      }
  }
}
void JoinedRecursiveDriver() {
  struct State {
    unsigned depth, path;
  };
  auto driver = veng::MakeRecursiveTreeDriver<State, unsigned>(
      [&](const State& at, auto& children) -> unsigned {
        if (!at.depth) return at.path;
        std::array<unsigned, 3> result{};
        children.Scheduled(
            3,
            [&](unsigned slot, auto&& descend) {
              result[slot] = descend(State{at.depth - 1, at.path * 3 + slot});
            },
            [](auto count, auto work) {
              std::vector<std::future<void>> pending;
              for (unsigned slot = 0; slot < count; ++slot)
                pending.push_back(
                    std::async(std::launch::async, [=] { work(slot); }));
              for (auto& future : pending) future.get();
            });
        return result[0] + result[1] + result[2];
      });
  Check(driver.Traverse(State{3, 0}) == 351);
}
}  // namespace

int main() {
  try {
    std::cerr << "hierarchy faces\n";
    HierarchyFaceOracle();
    std::cerr << "joined recursive driver\n";
    JoinedRecursiveDriver();
    std::cerr << "stack local driver\n";
    StackLocalDriver();
    ReductionsAndPublication();
    JoinedPairSchedule();
    BitmapOracles();
    ProbeAndOwnership();
    SpatialOrder();
    std::cout << "Ordered memo/publication, sibling dependencies, 1000 bitmap "
                 "oracles, "
                 "collision/rehash, COW and spatial-order checks passed\n";
  } catch (const std::exception& error) {
    std::cerr << "mechanism failure: " << error.what() << "\n";
    return 1;
  }
}
