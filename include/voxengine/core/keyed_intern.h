#pragma once
#include <utility>

namespace veng {
// Create runs only on a miss. Publish after creation. Caller handles rollback and locking.
struct IgnoreInternPublication {
  template <class Result>
  void operator()(const Result&) const {}
};
template <class Table, class Key, class Create,
          class After = IgnoreInternPublication>
auto InternKeyed(Table& table, const Key& key, Create create,
                 After after = {}) {
  const auto found = table.find(key);
  if (found != table.end()) return found->second;
  auto result = create();
  table.emplace(key, result);
  after(result);
  return result;
}
// Discard only the last appended slot to keep existing IDs stable.
template <class Table, class Key, class Index, class Discard>
Index InternAppendedCandidate(Table& table, Key&& key, Index candidate,
                              Discard discard) {
  const auto known = table.find(key);
  if (known != table.end()) {
    discard(candidate);
    return known->second;
  }
  table.emplace(std::forward<Key>(key), candidate);
  return candidate;
}
}  // namespace veng
