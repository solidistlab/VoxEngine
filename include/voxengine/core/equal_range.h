#pragma once
#include <optional>

namespace veng {
// A failed weak retain continues to the next matching entry.
template <class Result, class Table, class Key, class Select>
std::optional<Result> FindInEqualRange(const Table& table, const Key& key,
                                       Select select) {
  auto range = table.equal_range(key);
  for (auto it = range.first; it != range.second; ++it)
    if (auto result = select(it->second)) return result;
  return std::nullopt;
}
template <class Table, class Key, class Match>
bool EraseInEqualRange(Table& table, const Key& key, Match match) {
  auto range = table.equal_range(key);
  for (auto it = range.first; it != range.second; ++it)
    if (match(it->second)) {
      table.erase(it);
      return true;
    }
  return false;
}
}  // namespace veng
