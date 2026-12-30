#pragma once
#include <array>
#include <cstddef>
#include <type_traits>
#include <utility>
#include <vector>

namespace veng {
template <class Edge, class Same, class ChooseSeed, class Orient, class After>
auto LinkSegmentsOrdered(const std::vector<Edge>& input, Same same,
                         ChooseSeed chooseSeed, Orient orient,
                         After afterDeduplicate) {
  using Point = std::decay_t<decltype(std::declval<Edge>().first)>;

  std::vector<Edge> edges;
  edges.reserve(input.size());
  for (const auto& candidate : input) {
    bool duplicate = false;
    for (const auto& existing : edges) {
      duplicate = (same(candidate.first, existing.first) &&
                   same(candidate.second, existing.second)) ||
                  (same(candidate.first, existing.second) &&
                   same(candidate.second, existing.first));
      if (duplicate) break;
    }
    if (!duplicate) edges.push_back(candidate);
  }
  afterDeduplicate(edges.size());
  if (edges.empty()) return std::vector<Point>{};

  size_t seed = 0;
  for (size_t i = 1; i < edges.size(); ++i)
    if (chooseSeed(edges[i], edges[seed])) seed = i;
  Edge first = edges[seed];
  edges.erase(edges.begin() + static_cast<std::ptrdiff_t>(seed));
  orient(first);
  std::vector<Edge> linked{first};

  bool progress = true;
  while (progress) {
    progress = false;
    for (size_t i = 0; i < edges.size(); ++i) {
      if (same(linked.back().second, edges[i].first)) {
        linked.push_back(edges[i]);
      } else if (same(linked.back().second, edges[i].second)) {
        std::swap(edges[i].first, edges[i].second);
        linked.push_back(edges[i]);
      } else {
        continue;
      }
      edges.erase(edges.begin() + static_cast<std::ptrdiff_t>(i));
      progress = true;
      break;
    }
  }
  progress = true;
  while (progress) {
    progress = false;
    for (size_t i = 0; i < edges.size(); ++i) {
      if (same(linked.front().first, edges[i].second)) {
        linked.insert(linked.begin(), edges[i]);
      } else if (same(linked.front().first, edges[i].first)) {
        std::swap(edges[i].first, edges[i].second);
        linked.insert(linked.begin(), edges[i]);
      } else {
        continue;
      }
      edges.erase(edges.begin() + static_cast<std::ptrdiff_t>(i));
      progress = true;
      break;
    }
  }
  std::vector<Point> points;
  points.reserve(linked.size() + 1u);
  for (const auto& edge : linked) points.push_back(edge.first);
  points.push_back(linked.back().second);
  return points;
}
}  // namespace veng
