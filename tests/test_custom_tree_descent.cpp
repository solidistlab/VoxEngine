#include <voxengine/tree/walk/recursive_driver.h>
#include <voxengine/tree/walk/state_visit.h>

#include <atomic>
#include <exception>
#include <future>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

namespace {
void Check(bool condition) {
  if (!condition) throw std::runtime_error("custom traversal contract changed");
}

void StopAndResume() {
  std::vector<unsigned> pending{0}, trace;
  const bool drained = veng::VisitLifoTreeStates(pending, [&](unsigned state) {
    trace.push_back(state);
    if (state == 0) { pending.push_back(1); pending.push_back(2); }
    return state != 2;
  });
  Check(!drained && trace == std::vector<unsigned>({0,2}));
  Check(pending == std::vector<unsigned>({1}));
  Check(veng::VisitLifoTreeStates(pending, [&](unsigned state) {
    trace.push_back(state); return true;
  }));
  Check(trace == std::vector<unsigned>({0,2,1}) && pending.empty());
}

void ExceptionsAndPostDiscovery() {
  std::vector<unsigned> pending{0}, trace;
  try {
    veng::VisitLifoTreeStates(pending, [&](unsigned state) -> bool {
      trace.push_back(state);
      if (state == 0) { pending.push_back(1); pending.push_back(2); }
      if (state == 2) throw std::runtime_error("leaf failure");
      return true;
    });
    Check(false);
  } catch (const std::runtime_error& e) {
    Check(std::string(e.what()) == "leaf failure");
  }
  Check(pending == std::vector<unsigned>({1}));
  Check(trace == std::vector<unsigned>({0,2}));
  pending = {0};
  try {
    veng::VisitLifoTreeStates(pending, [&](unsigned) -> bool {
      pending.push_back(1); pending.push_back(2);
      throw std::runtime_error("summary validation");
    });
    Check(false);
  } catch (const std::runtime_error& e) {
    Check(std::string(e.what()) == "summary validation");
  }
  Check(pending == std::vector<unsigned>({1,2}));
  pending = {0}; trace.clear();
  veng::VisitLifoTreeStates<2>(pending,
      [&](unsigned state) -> std::optional<unsigned> {
        trace.push_back(state);
        return state == 0 ? std::optional<unsigned>(state) : std::nullopt;
      },
      [](unsigned, const auto&, unsigned slot) { return std::optional<unsigned>(slot+1); });
  Check(trace == std::vector<unsigned>({0,2,1}));
}

void MoveOnlyStateAndResults() {
  struct State {
    unsigned depth;
    std::unique_ptr<int> value;
  };
  std::vector<unsigned> trace;
  auto driver = veng::MakeRecursiveTreeDriver<State, std::unique_ptr<int>>(
      [&](const State& state, auto& children) -> std::unique_ptr<int> {
        trace.push_back(state.depth);
        if (state.depth == 0) return std::make_unique<int>(*state.value);
        auto value = children.Descend(State{state.depth-1, std::make_unique<int>(*state.value+1)});
        if (state.depth == 2) {
          value = children.Descend(State{0, std::make_unique<int>(*value+5)});
        }
        return value;
      });
  State root{2, std::make_unique<int>(3)};
  auto value = driver.Traverse(root);
  Check(*value == 10 && *root.value == 3);
  Check(trace == std::vector<unsigned>({2,1,0,0}));
}

void JoinedCustomScheduler() {
  struct State { unsigned depth, tag; };
  std::atomic<unsigned> completed{0};
  auto driver = veng::MakeRecursiveTreeDriver<State, unsigned>(
      [&](const State& state, auto& children) -> unsigned {
        if (state.depth == 0) {
          completed.fetch_or(state.tag, std::memory_order_relaxed);
          if (state.tag == 1) throw std::runtime_error("child failure");
          return state.tag;
        }
        auto first = std::async(std::launch::async, [&] { return children.Descend(State{0,1}); });
        auto second = std::async(std::launch::async, [&] { return children.Descend(State{0,2}); });
        std::exception_ptr failure;
        unsigned result = 0;
        try { result += first.get(); } catch (...) { failure = std::current_exception(); }
        try { result += second.get(); } catch (...) { if (!failure) failure = std::current_exception(); }
        if (failure) std::rethrow_exception(failure);
        return result;
      });
  try { (void)driver.Traverse(State{1,0}); Check(false); }
  catch (const std::runtime_error& e) { Check(std::string(e.what()) == "child failure"); }
  Check(completed.load(std::memory_order_relaxed) == 3);
}
}  // namespace

int main() {
  try {
    StopAndResume(); ExceptionsAndPostDiscovery(); MoveOnlyStateAndResults(); JoinedCustomScheduler();
    std::cout << "custom descent, move-only ownership, joined failure and resumable LIFO contracts passed\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
