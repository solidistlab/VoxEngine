#include <voxengine/tree/data/gen_handle.h>
#include <voxengine/tree/data/nary_tree.h>
#include <voxengine/tree/data/transient_dag.h>
#include <atomic>
#include <iostream>
#include <stdexcept>
#include <type_traits>
#include <unordered_set>
struct Payload { int key=0; int ignored=0; };
struct Hash { std::size_t operator()(const Payload& p) const { return std::hash<int>{}(p.key); } };
struct Equal { bool operator()(const Payload& a,const Payload& b) const { return a.key==b.key; } };
using Arena=veng::TransientDag<Payload,8,Hash,Equal>;
using Tree=veng::NaryTree<veng::LeafBlock<2,int,3>>;
static_assert(std::is_same_v<Tree::Handle, veng::NodeHandle>);
static_assert(std::is_same_v<Arena::Handle, veng::GenHandle>);
static_assert(sizeof(Tree::Handle) == 4 && sizeof(Arena::Handle) == 8);
static_assert(!std::is_convertible_v<Tree::Handle, Arena::Handle>);
static_assert(!std::is_convertible_v<Arena::Handle, Tree::Handle>);
void Check(bool b) {if(!b) throw std::runtime_error("transient DAG contract");}

template<class Storage>
void CheckHandle(typename Storage::Handle handle) {
  using Handle = typename Storage::Handle;
  Check(!Handle::Invalid().IsValid());
  Check(handle.IsValid() && handle != Handle::Invalid() && handle.GetIndex() == 5);
  std::unordered_set<Handle> handles{handle};
  Check(handles.count(handle) == 1);
}

int main() {
  CheckHandle<Tree>(veng::NodeHandle::Leaf(5));
  CheckHandle<Arena>(veng::GenHandle{5, 2});
  const veng::GenHandle id{5, 2};
  Check(id.GetGeneration() == 2 && id.GetRaw() == 0x0000000200000005ULL);
  Check(std::hash<veng::GenHandle>{}(id) == std::hash<uint64_t>{}(id.GetRaw()));
  Arena arena;arena.BeginPass();
  auto a=arena.InternLeaf({7,1});auto b=arena.InternLeaf({7,2});
  Check(a.Handle()==b.Handle());
  std::array<Arena::Handle,8> children{};children.fill(a.Handle());
  auto root=arena.InternInternal(children);auto copy=root;
  Check(arena.LiveCount()==2 && arena.Get(a.Handle()).refs==10);
  const auto stale=a.Handle();a.Reset();b.Reset();root.Reset();
  Check(arena.LiveCount()==2);copy.Reset();Check(arena.LiveCount()==0);
  auto replacement=arena.InternLeaf({8,0});Check(!arena.IsLive(stale));
  Check(stale.IsValid() && stale.GetIndex() == replacement.Handle().GetIndex());
  Check(stale.GetGeneration() != replacement.Handle().GetGeneration());
  Check(std::unordered_set<Arena::Handle>{stale, replacement.Handle()}.size() == 2);
  bool rejected=false;try{(void)arena.Get(stale);}catch(const std::logic_error&){rejected=true;}Check(rejected);
  arena.BeginPass();auto other=arena.InternLeaf({8,0});Check(!(other.Handle()==replacement.Handle()));
  std::atomic<bool> wrongThread{false};std::thread worker([&]{try{arena.Get(other.Handle());}catch(const std::logic_error&){wrongThread=true;}});worker.join();Check(wrongThread);
  std::array<veng::TempChildRef,8> mixed{};mixed.fill(veng::TempChildRef::Transient(other.Handle()));
  mixed[1]=veng::TempChildRef::Persistent(veng::NodeHandle::Leaf(0));
  auto mixedRoot=arena.InternInternal(mixed);
  Check(arena.Get(mixedRoot.Handle()).children[1].kind==veng::TempChildRef::Kind::Persistent);
  mixed[2]={};rejected=false;try{arena.InternInternal(mixed);}catch(const std::logic_error&){rejected=true;}Check(rejected);
  mixedRoot.Reset();other.Reset();replacement.Reset();Check(arena.LiveCount()==0);
  std::cout<<"8-way custom payload equality, RAII, ABA, epochs, mixed references, owner checks passed\n";
}
