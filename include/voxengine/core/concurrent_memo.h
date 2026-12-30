#pragma once
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <type_traits>
#include <unordered_map>
#include <utility>

namespace veng {
struct IgnoreMemoHit { void operator()() const noexcept {} };

// Cache completed values only to avoid recursive waits on the same worker.
// Misses may race. Compute must be repeatable and synchronize shared writes.
// The first published value wins.
template<class Key, class Value, class Hash = std::hash<Key>>
class CompletedResultMemo {
 public:
  template<class Compute, class Hit = IgnoreMemoHit>
  Value GetOrCompute(const Key& key, Compute compute, Hit hit = {}) {
    {
      std::unique_lock<std::mutex> lock(mutex_);
      const auto known = values_.find(key);
      if (known != values_.end()) {
        Value value = known->second;
        lock.unlock();
        hit();
        return value;
      }
    }
    Value value = compute();
    std::lock_guard<std::mutex> lock(mutex_);
    return values_.try_emplace(key, std::move(value)).first->second;
  }

 private:
  std::unordered_map<Key, Value, Hash> values_;
  std::mutex mutex_;
};

// One producer per key. Waiters share the value or error. Failures can retry.
// Keep inputs fixed and dependencies acyclic. Callbacks run unlocked. Hits must
// not throw. Synchronize writes and finish all calls before destruction.
template<class Key,class Value,class Hash=std::hash<Key>>
class ConcurrentMemo {
  static_assert(std::is_nothrow_copy_constructible_v<Value>, "memo values require nonthrowing copies");
 public:
  ConcurrentMemo()=default;
  ConcurrentMemo(const ConcurrentMemo&)=delete;
  ConcurrentMemo& operator=(const ConcurrentMemo&)=delete;
  template<class Compute,class Hit=IgnoreMemoHit>
  Value GetOrCompute(const Key& key,Compute compute,Hit hit={}) {
    std::shared_ptr<std::promise<Value>> producer;
    std::shared_future<Value> pending;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      const auto known=values_.find(key);
      if(known!=values_.end()) {auto value=known->second;lock.unlock();hit();return value;}
      const auto active=pending_.find(key);
      if(active!=pending_.end()) pending=active->second;
      else {
        producer=std::make_shared<std::promise<Value>>();
        pending=producer->get_future().share();pending_.emplace(key,pending);
      }
    }
    if(!producer) {hit();return pending.get();}
    try {
      Value result=compute();
      {std::lock_guard<std::mutex> lock(mutex_);values_.emplace(key,result);pending_.erase(key);}
      producer->set_value(result);return result;
    } catch(...) {
      producer->set_exception(std::current_exception());
      {std::lock_guard<std::mutex> lock(mutex_);pending_.erase(key);}
      throw;
    }
  }
 private:
  std::unordered_map<Key,Value,Hash> values_;
  std::unordered_map<Key,std::shared_future<Value>,Hash> pending_;
  std::mutex mutex_;
};
} // namespace veng
