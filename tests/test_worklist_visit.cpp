#include <voxengine/tree/walk/state_visit.h>

#include <array>
#include <cstdint>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
struct Node {
  bool leaf = false;
  std::array<uint32_t, 4> children{};
};
struct Result {
  std::vector<uint32_t> pending, order;
  std::vector<uint8_t> seen;
  std::string error;
};
Result Run(const std::vector<Node>& nodes, bool core) {
  Result result;
  result.pending.reserve(nodes.size());
  result.seen.resize(nodes.size());
  result.seen[0] = 1;
  result.pending.push_back(0);
  const auto enter = [&](uint32_t index) -> const Node* {
    if (index >= nodes.size()) throw std::runtime_error("invalid record");
    result.order.push_back(index);
    return nodes[index].leaf ? nullptr : &nodes[index];
  };
  const auto discover = [&](uint32_t, const Node* node,
                            uint32_t slot) -> std::optional<uint32_t> {
    const auto child = node->children[slot];
    if (child >= nodes.size()) throw std::runtime_error("invalid child");
    if (result.seen[child]) return std::nullopt;
    result.seen[child] = 1;
    return child;
  };
  try {
    if (core) veng::VisitLifoTreeStates<4>(result.pending, enter, discover);
    else {
      // Check discovery order and pending work on failure.
      while (!result.pending.empty()) {
        const auto index = result.pending.back();
        result.pending.pop_back();
        const auto* node = enter(index);
        if (!node) continue;
        for (uint32_t slot = 0; slot < 4; ++slot)
          if (auto child = discover(index, node, slot)) result.pending.push_back(*child);
      }
    }
  } catch (const std::runtime_error& e) { result.error = e.what(); }
  return result;
}
void Check(bool ok) { if (!ok) throw std::runtime_error("LIFO discovery or partial state changed"); }
}
int main() {
  try {
    uint32_t seed = 123456789;
    unsigned failures = 0;
    for (unsigned round = 0; round < 1024; ++round) {
      std::vector<Node> nodes(8 + round % 249);
      for (auto& node : nodes) {
        seed = seed * 1664525u + 1013904223u;
        node.leaf = seed % 7 == 0;
        for (auto& child : node.children) {
          seed = seed * 1664525u + 1013904223u;
          child = seed % static_cast<uint32_t>(nodes.size() + (round % 3 == 0 ? 2 : 0));
        }
      }
      nodes[0].leaf = false;
      const auto actual = Run(nodes, true), expected = Run(nodes, false);
      Check(actual.order == expected.order && actual.pending == expected.pending &&
            actual.pending.capacity() == expected.pending.capacity() &&
            actual.seen == expected.seen && actual.error == expected.error);
      failures += !actual.error.empty();
    }
    Check(failures > 0 && failures < 1024);
    // Empty seeds skip both callbacks.
    std::vector<uint32_t> empty;
    veng::VisitLifoTreeStates<4>(empty, [](uint32_t) -> bool { throw 1; },
        [](uint32_t, bool, uint32_t) -> std::optional<uint32_t> { throw 2; });
    std::cout << "1024 cyclic/shared DAGs preserve discovery, capacity and partial exception state; "
              << failures << " corrupt graphs rejected\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
