#include "voxengine/core/linked_bucket_chain.h"
#include <array>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <vector>
namespace {
struct Node { Node* next=nullptr;uint64_t tag=0;unsigned key=0; };
struct Table {
  explicit Table(size_t count):slots(count+1),predecessors(count){}
  std::vector<Node*> slots;
  std::vector<Node**> predecessors;
};
struct View {
  using Entry=Node;Table& table;
  Node** HeadLink()const noexcept{return &table.slots.back();}
  Node** NextLink(Node* n)const noexcept{return &n->next;}
  Node* Read(Node** link)const noexcept{return *link;}
  void Write(Node** link,Node* n)const noexcept{*link=n;}
  uint64_t Tag(Node* n)const noexcept{return n->tag;}
  void SetTag(Node* n,uint64_t tag)const noexcept{n->tag=tag;}
  Node** Predecessor(size_t bucket)const noexcept{return table.predecessors[bucket];}
  void SetPredecessor(size_t bucket,Node** link)const noexcept{table.predecessors[bucket]=link;}
};
unsigned Hash(unsigned key){return key/4;}
void Check(bool yes,const char* message){if(!yes)throw std::runtime_error(message);}
void Verify(Table& table,const std::map<unsigned,Node*>& expected){
  View view{table};std::set<Node*> seen;
  auto* node=view.Read(view.HeadLink());
  while(node){Check(seen.insert(node).second,"entry duplicated or chain cyclic");node=node->next;}
  Check(seen.size()==expected.size(),"entry lost during relinking");
  for(auto [key,value]:expected){
    if(value->tag&veng::LinkedBucketContinuation)continue; // Skip attachments during lookup.
    auto* found = veng::FindLinkedBucketEntry(
        view, Hash(key) & (table.predecessors.size() - 1),
        [expectedKey = key](Node* n) { return n->key == expectedKey; });
    Check(found==value,"hash-collision lookup changed");
  }
  Check(!veng::FindLinkedBucketEntry(view,Hash(99999)&(table.predecessors.size()-1),[](Node* n){return n->key==99999;}),"missing key found");
}
void Reindex(Table& old,size_t count){
  Table replacement(count);replacement.slots.back()=old.slots.back();View view{replacement};
  veng::ReindexLinkedBucketChains(view,[&](Node* n){return Hash(n->key)&(count-1);});
  old=std::move(replacement); // The head link stays stable.
}
void Run(){
 Table table(4);std::map<unsigned,Node*> expected;std::vector<std::unique_ptr<Node>> storage;
 Verify(table,expected);
 for(unsigned i=0;i<768;++i){
  auto n=std::make_unique<Node>();n->key=(i*421)%769;auto* pointer=n.get();
  View view{table};veng::InsertLinkedBucketEntry(view,pointer,Hash(pointer->key)&(table.predecessors.size()-1));
  expected.emplace(pointer->key,pointer);storage.push_back(std::move(n));
  if(i%61==0)Verify(table,expected);
  if(i==127||i==511){Reindex(table,i==127?64:256);Verify(table,expected);}
 }
 // Continuations need equal full hashes across bucket resizes.
 unsigned attached=0;
 for(Node* n=table.slots.back();n&&n->next;n=n->next)
  if(Hash(n->key)==Hash(n->next->key)){n->next->tag|=veng::LinkedBucketContinuation;++attached;}
 Check(attached>0,"continuation fixture did not exercise attached entries");
 for(size_t count:std::array<size_t,5>{512,8,128,4,1024}){Reindex(table,count);Verify(table,expected);}
}
}
int main(){try{Run();std::cout<<"linked bucket chains: independent lookup oracle, collisions, growth/shrink and attached cohorts passed\n";}
 catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
