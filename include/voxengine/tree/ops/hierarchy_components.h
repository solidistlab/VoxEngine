#pragma once
#include <algorithm>
#include <cstdint>
#include <vector>

namespace veng {
enum class HierarchyLabelKind { Empty, Uniform, Branch, Block };
inline uint32_t HierarchyFaceChild(uint32_t axis, bool maximum, uint32_t slot) {
  const uint32_t a = slot >> 1, b = slot & 1;
  if (axis == 0) return 4u * uint32_t(maximum) + 2u * a + b;
  if (axis == 1) return 4u * a + 2u * uint32_t(maximum) + b;
  return 4u * a + 2u * b + uint32_t(maximum);
}
inline uint32_t HierarchyFaceCell(uint32_t side, uint32_t axis, bool maximum,
                                  uint32_t u, uint32_t v) {
  const auto at = maximum ? side - 1 : 0;
  if (axis == 0) return side * side * at + side * u + v;
  if (axis == 1) return side * side * u + side * at + v;
  return side * side * u + side * v + at;
}
// Borrows component labels, ordered children and block cells.
template <class View, class Callback>
void VisitHierarchyFaceComponents(const View& view, uint32_t label,
                                  bool maximum, uint32_t axis, uint8_t level,
                                  uint8_t blockLevel, uint32_t side,
                                  Callback callback) {
  const auto kind = view.Kind(label);
  if (kind == HierarchyLabelKind::Empty) return;
  if (kind == HierarchyLabelKind::Uniform) {
    callback(view.Component(label));
    return;
  }
  if (level == blockLevel) {
    for (uint32_t u = 0; u < side; ++u)
      for (uint32_t v = 0; v < side; ++v) {
        const auto component =
            view.Cell(label, HierarchyFaceCell(side, axis, maximum, u, v));
        if (component != 0) callback(component);
      }
    return;
  }
  for (uint32_t slot = 0; slot < 4; ++slot)
    VisitHierarchyFaceComponents(
        view, view.Child(label, HierarchyFaceChild(axis, maximum, slot)),
        maximum, axis, uint8_t(level + 1), blockLevel, side, callback);
}
template <class View, class Join>
bool JoinHierarchyFaces(const View& view, uint32_t first, bool firstMaximum,
                        uint32_t second, bool secondMaximum, uint32_t axis,
                        uint8_t level, uint8_t blockLevel, uint32_t side,
                        Join join) {
  const auto a = view.Kind(first), b = view.Kind(second);
  if (a == HierarchyLabelKind::Empty || b == HierarchyLabelKind::Empty)
    return false;
  if (a == HierarchyLabelKind::Uniform) {
    bool joined = false;
    VisitHierarchyFaceComponents(view, second, secondMaximum, axis, level,
                                 blockLevel, side, [&](uint32_t component) {
                                   join(view.Component(first), component);
                                   joined = true;
                                 });
    return joined;
  }
  if (b == HierarchyLabelKind::Uniform) {
    bool joined = false;
    VisitHierarchyFaceComponents(view, first, firstMaximum, axis, level,
                                 blockLevel, side, [&](uint32_t component) {
                                   join(component, view.Component(second));
                                   joined = true;
                                 });
    return joined;
  }
  if (level == blockLevel) {
    bool joined = false;
    for (uint32_t u = 0; u < side; ++u)
      for (uint32_t v = 0; v < side; ++v) {
        const auto ac =
            view.Cell(first, HierarchyFaceCell(side, axis, firstMaximum, u, v));
        const auto bc = view.Cell(
            second, HierarchyFaceCell(side, axis, secondMaximum, u, v));
        if (ac == 0 || bc == 0) continue;
        join(ac, bc);
        joined = true;
      }
    return joined;
  }
  bool joined = false;
  for (uint32_t slot = 0; slot < 4; ++slot)
    joined |= JoinHierarchyFaces(
        view, view.Child(first, HierarchyFaceChild(axis, firstMaximum, slot)),
        firstMaximum,
        view.Child(second, HierarchyFaceChild(axis, secondMaximum, slot)),
        secondMaximum, axis, uint8_t(level + 1), blockLevel, side, join);
  return joined;
}
template <class Values, class Resolve>
void NormalizeComponentRepresentatives(Values& values, Resolve resolve) {
  for (auto& value : values) value = resolve(value);
  std::sort(values.begin(), values.end());
  values.erase(std::unique(values.begin(), values.end()), values.end());
}
// LIFO visits child 7 before child 0.
template <class View, class Resolve>
uint32_t UniqueHierarchyRepresentative(const View& view, uint32_t label,
                                       bool& multiple, uint32_t cells,
                                       Resolve resolve) {
  uint32_t representative = 0;
  std::vector<uint32_t> pending{label};
  while (!pending.empty()) {
    const auto id = pending.back();
    pending.pop_back();
    const auto kind = view.Kind(id);
    if (kind == HierarchyLabelKind::Empty) continue;
    if (kind == HierarchyLabelKind::Branch) {
      for (uint32_t c = 0; c < 8; ++c) pending.push_back(view.Child(id, c));
      continue;
    }
    const auto consider = [&](uint32_t component) {
      if (component == 0 || multiple) return;
      const auto root = resolve(component);
      if (representative == 0)
        representative = root;
      else if (resolve(representative) != root)
        multiple = true;
    };
    if (kind == HierarchyLabelKind::Uniform)
      consider(view.Component(id));
    else
      for (uint32_t c = 0; c < cells; ++c) consider(view.Cell(id, c));
    if (multiple) break;
  }
  return representative == 0 ? 0 : resolve(representative);
}
template <class View>
uint32_t FirstHierarchyComponent(const View& view, uint32_t label,
                                 uint8_t level, uint8_t blockLevel) {
  for (;;) {
    const auto kind = view.Kind(label);
    if (kind == HierarchyLabelKind::Empty) return 0;
    if (kind == HierarchyLabelKind::Uniform) return view.Component(label);
    if (level == blockLevel) return view.Cell(label, 0);
    label = view.Child(label, 0);
    ++level;
  }
}

}  // namespace veng
