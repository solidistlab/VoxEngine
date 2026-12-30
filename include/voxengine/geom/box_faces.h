#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <algorithm>
#include <functional>
#include <limits>
#include <map>
#include <utility>
#include <vector>

namespace veng {
template <class Box>
bool BoxFaceOverlap(const Box& first, const Box& second, std::size_t normalAxis) {
    for (size_t axis = 0; axis < 3; ++axis) {
      if (axis == normalAxis) continue;
      if (first.max[axis] <= second.min[axis] ||
          second.max[axis] <= first.min[axis]) return false;
    }
    return true;
  }
// Face joins require positive overlap on every tangential axis.
template <class Boxes, class Join>
void JoinBoxFaces(const Boxes& boxes, Join join) {
    using Faces = std::pair<std::vector<size_t>, std::vector<size_t>>;
    std::map<std::pair<size_t, int64_t>, Faces> planes;
    for (size_t index = 0; index < boxes.size(); ++index) {
      for (size_t axis = 0; axis < 3; ++axis) {
        planes[{axis, boxes[index].min[axis]}].first.push_back(index);
        planes[{axis, boxes[index].max[axis]}].second.push_back(index);
      }
    }
    for (auto& entry : planes) {
      const size_t axis = entry.first.first;
      auto& faces = entry.second;
      if (faces.first.empty() || faces.second.empty()) continue;
      const size_t tangent0 = (axis + 1) % 3;
      const size_t tangent1 = (axis + 2) % 3;
      struct FaceNode {
        int64_t min0 = 0, max0 = 0, min1 = 0, max1 = 0;
        size_t begin = 0, end = 0;
        int left = -1, right = -1;
      };
      std::vector<size_t> indexed = faces.first;
      std::vector<FaceNode> nodes;
      std::function<int(size_t, size_t)> build =
          [&](size_t begin, size_t end) -> int {
        FaceNode node;
        node.begin = begin;
        node.end = end;
        node.min0 = node.min1 = std::numeric_limits<int64_t>::max();
        node.max0 = node.max1 = std::numeric_limits<int64_t>::min();
        for (size_t offset = begin; offset < end; ++offset) {
          const auto& box = boxes[indexed[offset]];
          node.min0 = std::min(node.min0, box.min[tangent0]);
          node.max0 = std::max(node.max0, box.max[tangent0]);
          node.min1 = std::min(node.min1, box.min[tangent1]);
          node.max1 = std::max(node.max1, box.max[tangent1]);
        }
        const int result = static_cast<int>(nodes.size());
        nodes.push_back(node);
        if (end - begin <= 12) return result;
        const size_t splitAxis =
            node.max0 - node.min0 >= node.max1 - node.min1 ? tangent0 : tangent1;
        const size_t middle = begin + (end - begin) / 2;
        std::nth_element(
            indexed.begin() + begin, indexed.begin() + middle,
            indexed.begin() + end, [&](size_t first, size_t second) {
              const auto& a = boxes[first];
              const auto& b = boxes[second];
              return a.min[splitAxis] + a.max[splitAxis] <
                     b.min[splitAxis] + b.max[splitAxis];
            });
        nodes[result].left = build(begin, middle);
        nodes[result].right = build(middle, end);
        return result;
      };
      const int root = build(0, indexed.size());
      std::function<void(int, size_t)> query = [&](int nodeIndex,
                                                   size_t negative) {
        const auto& node = nodes[nodeIndex];
        const auto& box = boxes[negative];
        if (node.max0 <= box.min[tangent0] ||
            box.max[tangent0] <= node.min0 ||
            node.max1 <= box.min[tangent1] ||
            box.max[tangent1] <= node.min1)
          return;
        if (node.left < 0) {
          for (size_t offset = node.begin; offset < node.end; ++offset) {
            const size_t positive = indexed[offset];
            if (negative != positive &&
                BoxFaceOverlap(boxes[negative], boxes[positive], axis))
              join(negative, positive);
          }
          return;
        }
        query(node.left, negative);
        query(node.right, negative);
      };
      for (size_t negative : faces.second) query(root, negative);
    }
  }

}  // namespace veng
