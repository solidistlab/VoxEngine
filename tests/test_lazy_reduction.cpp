#include <voxengine/tree/walk/ordered_state_fold.h>
#include <array>
#include <iostream>
#include <map>
#include <optional>
#include <stdexcept>
#include <vector>

namespace {
void Check(bool ok) { if (!ok) throw std::runtime_error("lazy reduction contract"); }
void Case(unsigned hit, bool fail) {
  std::map<unsigned,bool> memo;
  std::vector<unsigned> reads, terminals, stores;
  const auto run = [&] {
    return veng::ReduceDagExternalMemo<bool,8>(0u,
      [&](unsigned node) -> std::optional<bool> {
        const auto found=memo.find(node);
        return found==memo.end() ? std::nullopt : std::optional<bool>{found->second};
      },
      [&](unsigned node) -> std::optional<bool> {
        if (!node) return std::nullopt;
        terminals.push_back(node);
        return node==hit+1;
      },
      [&](unsigned, uint32_t slot) {
        // Access after a successful child must fail.
        Check(hit>=8 || slot<=hit);
        reads.push_back(slot);
        if (fail && slot==3) throw std::runtime_error("child failure");
        return slot+1;
      }, false, [](bool a,bool b){return a||b;}, [](bool value){return value;},
      [&](unsigned node,bool value){memo.emplace(node,value);stores.push_back(node);});
  };
  if (fail) {
    bool rejected=false;
    try { run(); } catch (const std::runtime_error& e) { rejected=std::string(e.what())=="child failure"; }
    Check(rejected && reads==std::vector<unsigned>({0,1,2,3}) && !memo.count(0) && memo.size()==3);
    Check(stores==std::vector<unsigned>({1,2,3}));
    return;
  }
  Check(run()==(hit<8));
  const auto visited=hit<8 ? hit+1 : 8;
  Check(reads.size()==visited && terminals.size()==visited && stores.back()==0);
  for (unsigned i=0;i<visited;++i) Check(reads[i]==i && stores[i]==i+1);
  const auto before=reads.size(); Check(run()==(hit<8) && reads.size()==before);
}
}
int main() {
  try {
    for (unsigned hit=0;hit<=8;++hit) Case(hit,false);
    Case(8,true);
    unsigned children=0;
    const auto value=veng::ReduceDagExternalMemo<int,4>(0u,
      [](unsigned)->std::optional<int>{return std::nullopt;},
      [](unsigned n)->std::optional<int>{return n ? std::optional<int>{int(n)} : std::nullopt;},
      [&](unsigned){++children;return std::array<unsigned,4>{1,2,3,4};},
      0,[](int a,int b){return a+b;},[](int){return false;},[](unsigned,int){});
    Check(value==10 && children==1);
    std::cout << "all eight short-circuit positions, false memo, partial exceptions and eager child traversal passed\n";
  } catch (const std::exception& e) { std::cerr<<e.what()<<'\n';return 1; }
}
