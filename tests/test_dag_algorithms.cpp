#include "voxengine/tree/ops/dag_algorithms.h"
#include "voxengine/tree/data/nary_tree.h"
#include <iostream>
#include <stdexcept>
#include <vector>
void Check(bool b) {if(!b) throw std::runtime_error("DAG analysis/copy contract");}
int main() {
  using Block=veng::LeafBlock<2,uint32_t,2>;using Tree=veng::NaryTree<Block>;
  Tree source(veng::EmptyTreeTopologyTag{});Block block;block.Fill(7);
  auto leaf=source.CreateLeaf(block);
  const auto a=source.BuildInternal(std::array<veng::NodeHandle,4>{leaf,leaf,leaf,{}});
  const auto root=source.BuildInternal(std::array<veng::NodeHandle,4>{a,a,a,a});
  const auto counts=veng::PhysicalReferenceCounts(source,root);
  Check(counts.at(root.GetRaw())==1 && counts.at(a.GetRaw())==4 && counts.at(leaf.GetRaw())==3);
  Check(veng::DagHeight(source,root)==2 && veng::DagHeight(source,a)==1 && veng::DagHeight(source,{})==0);
  const auto capped=veng::PhysicalReferenceCounts<uint8_t>(source,root,2);
  Check(capped.at(a.GetRaw())==2 && capped.at(leaf.GetRaw())==2);
  struct Node {bool leaf=false;int value=0;std::array<unsigned,2> children{};};
  std::vector<Node> input{{true,17,{}},{false,0,{0,0}},{true,99,{}},{false,0,{1,2}},{false,0,{4,4}}},output;
  auto importer=veng::MakeReachableDagImporter<unsigned,2>(
    [&](unsigned h){return input.at(h).leaf;},[&](unsigned h){return input.at(h).children;},
    [&](unsigned h){output.push_back(input.at(h));return unsigned(output.size()-1);},
    [&](unsigned,const auto& children){output.push_back({false,0,children});return unsigned(output.size()-1);});
  Check(importer.Import(3)==3 && importer.Import(1)==1 && importer.CopiedNodeCount()==4 && output.size()==4);
  Check(output[0].value==17 && output[1].children==std::array<unsigned,2>{0,0});
  // Skip unreachable node 4. Roots 1 and 3 share descendants.
  bool rejected=false;
  try {importer.Import(4);}catch(const std::invalid_argument&){rejected=true;}Check(rejected);
  Check(importer.CopiedNodeCount()==4 && importer.Import(3)==3);
  rejected=false;try {importer.Import(4);}catch(const std::invalid_argument&){rejected=true;}
  Check(rejected && importer.CopiedNodeCount()==4);
  std::cout<<"physical edges versus occurrences, sparse heights, saturation, multi-root compaction and cycle retry passed\n";
}
