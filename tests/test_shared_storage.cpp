#include "voxengine/core/concurrent_memo.h"
#include "voxengine/core/intrusive_interner.h"
#include "voxengine/core/linked_result_cache.h"
#include <array>
#include <chrono>
#include <condition_variable>
#include <iostream>
#include <thread>

namespace {
void Check(bool value,const char* message) {if(!value) throw std::runtime_error(message);}
void CompletedResults() {
  veng::CompletedResultMemo<int,int> memo;
  // A reentrant miss on the same worker must avoid waiting on its parent.
  int computes = 0;
  const int result = memo.GetOrCompute(7, [&] {
    ++computes;
    const int sibling = memo.GetOrCompute(7, [&] { ++computes; return 42; });
    Check(sibling == 42, "nested result was lost");
    return 43;  // Identify the late publisher.
  });
  int hits = 0;
  Check(result == 42 && computes == 2, "first completed result must win");
  Check(memo.GetOrCompute(7, [] { return 0; }, [&] {
    ++hits;
    Check(memo.GetOrCompute(7, [] { return 0; }) == 42, "reentrant hit");
  }) == 42 && hits == 1, "completed memo lookup");
  bool threw = false;
  try {
    memo.GetOrCompute(9, []() -> int { throw std::runtime_error("failure"); });
  } catch (const std::runtime_error&) { threw = true; }
  Check(threw && memo.GetOrCompute(9, [] { return 12; }) == 12,
        "failed computation must allow retry");
}
void Memo(bool fail) {
  veng::ConcurrentMemo<int,int> memo;
  std::mutex mutex;std::condition_variable changed;
  bool entered=false,release=false;unsigned hits=0,computes=0;
  std::array<int,12> results{};std::vector<std::thread> threads;
  auto run=[&](unsigned i) {
    try {
      results[i]=memo.GetOrCompute(7,[&] {
        std::unique_lock<std::mutex> lock(mutex);++computes;entered=true;changed.notify_all();
        changed.wait(lock,[&] {return release;});
        if(fail) throw std::runtime_error("producer failed");
        return 42;
      },[&] {std::lock_guard<std::mutex> lock(mutex);++hits;changed.notify_all();});
    } catch(const std::runtime_error&) {results[i]=-1;}
  };
  threads.emplace_back(run,0);
  bool started;
  {std::unique_lock<std::mutex> lock(mutex);started=changed.wait_for(lock,std::chrono::seconds(5),[&] {return entered;});}
  for(unsigned i=1;i<results.size();++i) threads.emplace_back(run,i);
  bool joined;
  {std::unique_lock<std::mutex> lock(mutex);joined=changed.wait_for(lock,std::chrono::seconds(5),[&] {return hits==11;});release=true;changed.notify_all();}
  for(auto& thread:threads) thread.join();
  Check(started && joined && computes==1,"memo failed to coalesce in-flight producers");
  for(int result:results) Check(result==(fail ? -1:42),"memo did not publish the same value/exception");
  int retries=0;
  const auto value=memo.GetOrCompute(7,[&] {++retries;return 99;});
  Check(value==(fail ? 99:42) && retries==(fail ? 1:0),"memo failure retry/cache contract");
  Check(memo.GetOrCompute(100,[&] {return memo.GetOrCompute(101,[] {return 12;})+1;})==13,"nested distinct memo keys");
}
struct Object {unsigned key=0;Object* next=nullptr;void* owner=nullptr;};
struct Counters {std::atomic<unsigned> deleted{0},bytes{0};};
struct Policy {
  using Object=::Object;
  Counters* counters;void* owner;
  uint32_t Hash(const Object&) const noexcept {return 0;}
  bool Equal(const Object& a,const Object& b) const noexcept {return a.key==b.key;}
  Object*& Next(Object& o) const noexcept {return o.next;}
  bool Owns(const Object& o) const noexcept {return o.owner==owner;}
  void Attach(Object& o) const noexcept {o.owner=owner;}
  void Detach(Object& o) const noexcept {o.owner=nullptr;}
  void Release(Object* o) const noexcept {++counters->deleted;delete o;}
  void Inserted() const noexcept {counters->bytes+=sizeof(Object);}
  void Unlinked() const noexcept {counters->bytes-=sizeof(Object);}
  size_t RehashThreshold(size_t oldCount,size_t) const noexcept {return (6u*oldCount)>>2u;}
  const char* MissingMessage() const noexcept {return "missing identity";}
  const char* BucketMessage() const noexcept {return "bad bucket";}
};
void Interner() {
  Counters counters;int owner=0;
  veng::IntrusiveInterner<Policy> table({&counters,&owner},4,3);
  std::array<Object*,4> objects{};
  for(unsigned i=0;i<4;++i) objects[i]=table.Intern(new Object{i});
  auto chain=table.DebugBucketChain(0);
  Check(chain.size()==4 && chain[0]->key==0 && chain[3]->key==3,"rehash changed stable collision-chain ordering");
  auto stats=table.Snapshot();
  Check(stats.live==4 && stats.bucketCount==8 && stats.rehashCount==1 && stats.maximumChainLength==4,"interner rehash statistics");
  Check(table.Intern(new Object{2})==objects[2] && counters.deleted==1,"duplicate ownership");
  table.UnlinkReleased(objects[2]);delete objects[2];
  std::array<Object*,12> same{};std::vector<std::thread> threads;
  for(unsigned i=0;i<same.size();++i) threads.emplace_back([&,i] {same[i]=table.Intern(new Object{8});});
  for(auto& thread:threads) thread.join();
  for(auto* o:same) Check(o==same[0],"concurrent interning published duplicate identities");
  stats=table.Snapshot();
  Check(stats.live==4 && stats.reused==12 && stats.released==1 && counters.bytes==4*sizeof(Object),"interner lifetime statistics");
  for(auto* o:{objects[0],objects[1],objects[3],same[0]}) {table.UnlinkReleased(o);delete o;}
  Check(table.Snapshot().live==0 && counters.bytes==0,"interner unlink accounting");
  auto* detached=table.Intern(new Object{77});table.DetachAllAndReleaseBuckets();
  Check(!detached->owner && table.Snapshot().bucketCount==0,"terminal detach retained owner/buckets");delete detached;
}
struct CachePolicy {
  using Key=unsigned;using Result=int*;
  struct FindResult {Result result=nullptr;bool found=false;};
  struct InsertResult {Result result=nullptr;bool inserted=false;};
  struct DebugEntry {uint64_t tag=0;Result result=nullptr;};
  static constexpr std::size_t ClearThreshold=31;
  static uint64_t Hash(Key key) noexcept {return key%3;}
  static bool Equal(Key a,Key b) noexcept {return a==b;}
  static const char* InvalidBuckets() noexcept {return "bad buckets";}
  static const char* BucketOverflow() noexcept {return "bucket overflow";}
  static const char* SizeOverflow() noexcept {return "size overflow";}
};
void ResultCache() {
  veng::LinkedResultCache<CachePolicy> table(4);
  std::array<int,100> payload{};
  Check(!table.FindUnlocked(0).found && !table.slots,"cache eagerly allocated");
  for(unsigned i=0;i<30;++i) {
    const auto result=table.InsertIfAbsentUnlocked(i,i==7 ? nullptr:&payload[i]);
    Check(result.inserted,"new key rejected");
    for(unsigned j=0;j<=i;++j) {
      const auto found=table.FindUnlocked(j);
      Check(found.found && found.result==(j==7 ? nullptr:&payload[j]),"rehash/collision lost key or null value");
    }
  }
  const auto duplicate=table.InsertIfAbsentUnlocked(7,&payload[99]);
  Check(!duplicate.inserted && !duplicate.result && table.size==30,"cache overwrote existing null result");
  const auto buckets=table.bucketCount;const auto* slots=table.slots.get();
  table.ClearUnlocked();
  Check(!table.size && table.bucketCount==buckets && table.slots.get()==slots,"clear did not retain slots");
  for(unsigned i=0;i<33;++i) table.InsertIfAbsentUnlocked(i,&payload[i]);
  Check(table.size==1 && table.FindUnlocked(32).found && !table.FindUnlocked(0).found,"pre-insert clear threshold changed");
  Check(table.DebugGlobalOrderUnlocked().size()==table.size,"global chain count");
}
}
int main() {
  try {CompletedResults();Memo(false);Memo(true);Interner();ResultCache();
    std::cout<<"shared storage: concurrent values/errors, retries, intrusive lifetime/rehash, result cache passed\n";
  }catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
