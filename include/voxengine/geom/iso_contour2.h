#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <tuple>
#include <utility>
#include <vector>

namespace veng {
template <class Point>
struct ContourGraph2 {
  struct Vertex {
    Point point;
    std::vector<std::size_t> segments;
  };
  struct Segment {
    std::size_t first, second;
    Point firstPoint, secondPoint;
    bool visited = false;
  };
  std::vector<Vertex> vertices;
  std::vector<Segment> segments;
};
template <class Point, class Sample, class Cells, class Cases, class Origins,
          class EdgePoint, class ChooseCase, class Emit>
ContourGraph2<Point> BuildIsoContourGraph2(
    Sample sample, const Cells& cells, double cellSizeDatabase, float iso,
    double collapseSquared, const Cases& caseTable, const Origins& edgeOrigins,
    EdgePoint edgePoint, ChooseCase chooseCase, Emit emit) {
  using Key = std::tuple<std::int32_t, std::int32_t, int>;
  std::map<Key, std::size_t> keys;
  ContourGraph2<Point> graph;
  auto& vertices = graph.vertices;
  auto& segments = graph.segments;
  const auto endpoint = [&](int x, int y, const std::array<float, 4>& values,
                            int edge, int orientation) {
    const auto point = edgePoint(values, static_cast<std::int8_t>(edge),
                                 static_cast<std::int8_t>(orientation));
    int ex = x, ey = y, axis = 0;
    if (edge == 1) {
      ++ex;
      axis = 1;
    }
    if (edge == 2) ++ey;
    if (edge == 3) axis = 1;
    Key key{ex, ey, axis};
    const float nearestX = std::round(point.x), nearestY = std::round(point.y);
    const float residualX = point.x - nearestX, residualY = point.y - nearestY;

    if ((residualX * residualX + 0.0 + residualY * residualY) <
        collapseSquared) {
      key = Key{x + static_cast<int>(nearestX), y + static_cast<int>(nearestY),
                2};
    }
    const auto found = keys.find(key);
    if (found != keys.end()) return found->second;
    const std::size_t index = vertices.size();
    vertices.push_back(
        {{{(static_cast<double>(x) + point.x) * cellSizeDatabase,
           (static_cast<double>(y) + point.y) * cellSizeDatabase}},
         {}});
    keys.emplace(key, index);
    return index;
  };

  const auto corner = [&](int x, int y) {
    const float first = (0.0F + sample(x - 1, y - 1)) + sample(x - 1, y);
    const float second = first + sample(x, y - 1);
    return (second + sample(x, y)) * 0.25F;
  };

  for (const auto& cell : cells) {
    const int x = cell[0], y = cell[1];
    const std::array<float, 4> values{{corner(x, y), corner(x + 1, y),
                                       corner(x + 1, y + 1), corner(x, y + 1)}};
    std::uint32_t cellCase = 0;
    for (int corner = 0; corner < 4; ++corner)
      if (values[corner] >= iso) cellCase |= 1u << corner;
    const float center = sample(x, y);
    cellCase = chooseCase(cellCase, center);
    for (const auto& record : caseTable[cellCase]) {
      if (record.marker == 2) continue;
      auto first =
          endpoint(x, y, values, record.firstEdge, record.firstOrientation);
      auto second =
          endpoint(x, y, values, record.secondEdge, record.secondOrientation);
      if (first == second || vertices[first].point == vertices[second].point)
        continue;

      const auto p =
          edgePoint(values, record.firstEdge, record.firstOrientation);
      const auto q =
          edgePoint(values, record.secondEdge, record.secondOrientation);
      Point firstPoint{{(x + static_cast<double>(p.x)) * cellSizeDatabase,
                        (y + static_cast<double>(p.y)) * cellSizeDatabase}};
      Point secondPoint{{(x + static_cast<double>(q.x)) * cellSizeDatabase,
                         (y + static_cast<double>(q.y)) * cellSizeDatabase}};
      constexpr int commonCorner[4][4] = {
          {-1, 1, -1, 0}, {1, -1, 2, -1}, {-1, 2, -1, 3}, {0, -1, 3, -1}};
      const int sharedCorner =
          commonCorner[record.firstEdge][record.secondEdge];
      for (int choice = 0; choice < 4; ++choice) {
        const int cornerIndex = sharedCorner >= 0 ? sharedCorner : choice;
        const auto cornerPoint = edgeOrigins[cornerIndex];
        const float cross = (q.x - p.x) * (cornerPoint.y - p.y) -
                            (q.y - p.y) * (cornerPoint.x - p.x);
        if (cross == 0.0F) continue;
        if ((cross < 0.0F) != (values[cornerIndex] < iso)) {
          std::swap(first, second);
          std::swap(firstPoint, secondPoint);
        }
        break;
      }
      const auto index = segments.size();
      segments.push_back({first, second, firstPoint, secondPoint});
      emit(firstPoint, secondPoint);
      vertices[first].segments.push_back(index);
      vertices[second].segments.push_back(index);
    }
  }
  return graph;
}
// Visit each segment once, taking the first unused incident edge in stored order.
template <class Point, class Emit, class Error>
void VisitContourGraphLoops(ContourGraph2<Point>& graph, Emit emit,
                            Error error) {
  auto& vertices = graph.vertices;
  auto& segments = graph.segments;
  for (std::size_t startSegment = 0; startSegment < segments.size();
       ++startSegment) {
    if (segments[startSegment].visited) continue;
    std::vector<Point> points;
    const std::size_t start = segments[startSegment].first;
    std::size_t current = start, segment = startSegment;
    Point currentPoint = segments[startSegment].firstPoint;
    bool closed = false;
    for (std::size_t steps = 0; steps <= segments.size(); ++steps) {
      auto& edge = segments[segment];

      points.push_back(currentPoint);
      const bool forward = edge.first == current;
      currentPoint = forward ? edge.secondPoint : edge.firstPoint;
      edge.visited = true;
      current = forward ? edge.second : edge.first;
      if (current == start) {
        closed = true;
        break;
      }
      const auto& next = vertices[current].segments;
      const auto found =
          std::find_if(next.begin(), next.end(),
                       [&](std::size_t id) { return !segments[id].visited; });
      if (found == next.end()) break;
      segment = *found;
    }
    if (!closed) error();
    emit(std::move(points));
  }
}
template <class Point, class Corners, class Origins, class Directions>
Point InterpolateSquareEdge(const std::array<float, 4>& values, int8_t edge,
                            int8_t orientation, float iso,
                            const Corners& edgeCorners,
                            const Origins& edgeOrigins,
                            const Directions& edgeDirections) {
  const auto corners = edgeCorners[static_cast<std::size_t>(edge)];
  const float numerator = iso - values[static_cast<std::size_t>(corners[0])];
  const float denominator = values[static_cast<std::size_t>(corners[1])] -
                            values[static_cast<std::size_t>(corners[0])];
  const float ratio = numerator / denominator;
  float temporary = 1.0F - ratio;
  if (orientation >= 0) temporary = ratio;
  const float parameter = orientation <= 0 ? 1.0F - temporary : temporary;
  const auto origin = edgeOrigins[static_cast<std::size_t>(edge)];
  const auto direction = edgeDirections[static_cast<std::size_t>(edge)];
  return {direction.x * parameter + origin.x,
          direction.y * parameter + origin.y};
}

struct ContourPoint2 {
  float x = 0.0F;
  float y = 0.0F;
};

struct ContourSegment2 {
  ContourPoint2 first;
  ContourPoint2 second;
};

struct SquareContourRecord {
  std::int8_t firstEdge;
  std::int8_t secondEdge;
  std::int8_t firstOrientation;
  std::int8_t secondOrientation;
  std::int8_t marker;
};

inline constexpr std::array<std::array<SquareContourRecord, 2>, 18>
    kSquareCases{{
        {{{-1, -1, 0, 0, 2}, {-1, -1, 0, 0, 2}}},
        {{{0, 3, 1, -1, 0}, {-1, -1, 0, 0, 2}}},
        {{{0, 1, -1, 1, 0}, {-1, -1, 0, 0, 2}}},
        {{{1, 3, 1, -1, 1}, {-1, -1, 0, 0, 2}}},
        {{{1, 2, -1, 1, 0}, {-1, -1, 0, 0, 2}}},
        {{{0, 1, -1, 1, 0}, {2, 3, -1, 1, 0}}},
        {{{0, 2, -1, 1, 1}, {-1, -1, 0, 0, 2}}},
        {{{2, 3, -1, 1, 0}, {-1, -1, 0, 0, 2}}},
        {{{2, 3, -1, 1, 0}, {-1, -1, 0, 0, 2}}},
        {{{0, 2, 1, -1, 1}, {-1, -1, 0, 0, 2}}},
        {{{0, 3, 1, -1, 0}, {1, 2, -1, 1, 0}}},
        {{{1, 2, -1, 1, 0}, {-1, -1, 0, 0, 2}}},
        {{{1, 3, -1, 1, 1}, {-1, -1, 0, 0, 2}}},
        {{{0, 1, -1, 1, 0}, {-1, -1, 0, 0, 2}}},
        {{{0, 3, 1, -1, 0}, {-1, -1, 0, 0, 2}}},
        {{{-1, -1, 0, 0, 2}, {-1, -1, 0, 0, 2}}},
        {{{0, 3, 1, -1, 0}, {1, 2, -1, 1, 0}}},
        {{{0, 1, -1, 1, 0}, {2, 3, -1, 1, 0}}},
    }};

inline constexpr std::array<std::array<std::int8_t, 2>, 4>
    kSquareEdgeCorners{{{{0, 1}}, {{1, 2}}, {{2, 3}}, {{3, 0}}}};
inline constexpr std::array<ContourPoint2, 4> kSquareEdgeOrigins{{
    {0.0F, 0.0F}, {1.0F, 0.0F}, {1.0F, 1.0F}, {0.0F, 1.0F}}};
inline constexpr std::array<ContourPoint2, 4> kSquareEdgeDirections{{
    {1.0F, 0.0F}, {0.0F, 1.0F}, {-1.0F, 0.0F}, {0.0F, -1.0F}}};

inline ContourPoint2 SquareEdgePoint(const std::array<float, 4>& values,
                                     std::int8_t edge, std::int8_t orientation,
                                     float iso) {
  return InterpolateSquareEdge<ContourPoint2>(
      values, edge, orientation, iso, kSquareEdgeCorners,
      kSquareEdgeOrigins, kSquareEdgeDirections);
}

inline std::uint32_t SquareContourCase(std::uint32_t cellCase, float center,
                                       float iso) {
  if (cellCase == 5u && center < iso) return 16u;
  if (cellCase == 10u && center < iso) return 17u;
  return cellCase;
}

template <class Point, class Sample, class Cells, class Emit>
ContourGraph2<Point> BuildIsoContourGraph2(
    Sample sample, const Cells& cells, double cellSize, float iso,
    double collapseSquared, Emit emit) {
  return BuildIsoContourGraph2<Point>(
      sample, cells, cellSize, iso, collapseSquared, kSquareCases,
      kSquareEdgeOrigins,
      [iso](const auto& values, std::int8_t edge, std::int8_t orientation) {
        return SquareEdgePoint(values, edge, orientation, iso);
      },
      [iso](std::uint32_t cellCase, float center) {
        return SquareContourCase(cellCase, center, iso);
      }, emit);
}

}  // namespace veng
