#pragma once
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace veng {

// Number in input order. Negative indices are unmapped. Count must fit Index.
template <class Index = std::ptrdiff_t>
struct SelectedIndexMap {
  std::vector<Index> index;
  Index count = 0;
};

template <class Index = std::ptrdiff_t, class Selected>
SelectedIndexMap<Index> BuildSelectedIndex(std::size_t count, Selected selected) {
  static_assert(std::is_integral_v<Index> && std::is_signed_v<Index>,
                "selected indices require a signed integral type");
  SelectedIndexMap<Index> result;
  result.index.assign(count, Index{-1});
  for (std::size_t cell = 0; cell < count; ++cell) {
    if (!selected(cell)) continue;
    if (result.count == (std::numeric_limits<Index>::max)())
      throw std::length_error("selected index count exceeds its index type");
    result.index[cell] = result.count++;
  }
  return result;
}

// Assemble sum_b w(a,b)*(u(a)-u(b)) over active neighbors with positive weights.
// Emit fixed RHS terms immediately and off-diagonals in visit order. Validate
// before the diagonal. Keep inputs stable. Errors preserve earlier writes.
template <class Scalar, class IndexMap, class Neighbors, class Active,
          class Fixed, class FixedValue, class Coefficient, class EmitEntry,
          class AddRhs, class ValidateDiagonal>
void AssembleDirichletLaplacian(std::size_t count, const IndexMap& equation,
    Neighbors neighbors, Active active, Fixed fixed, FixedValue fixedValue,
    Coefficient coefficient, EmitEntry emit, AddRhs addRhs,
    ValidateDiagonal validate) {
  using Index = std::decay_t<decltype(equation[std::size_t{}])>;
  static_assert(std::is_integral_v<Index> && std::is_signed_v<Index>,
                "equation indices require a signed integral type");
  for (std::size_t cell = 0; cell < count; ++cell) {
    const auto row = equation[cell];
    if (row < 0) continue;
    Scalar diagonal = Scalar{0};
    neighbors(cell, [&](std::size_t other) {
      if (!active(other)) return;
      const Scalar weight = coefficient(cell, other);
      if (!(weight > Scalar{0})) return;
      if (fixed(other)) {
        diagonal += weight;
        addRhs(row, weight * fixedValue(other));
      } else if (equation[other] >= 0) {
        diagonal += weight;
        emit(row, equation[other], -weight);
      }
    });
    validate(cell, row, diagonal);
    emit(row, row, diagonal);
  }
}

// Preserve unmapped entries. Writes must not overwrite unread input.
template <class IndexMap, class Input, class Output>
void ScatterIndexedValues(std::size_t count, const IndexMap& equation,
                          const Input& input, Output& output) {
  using Index = std::decay_t<decltype(equation[std::size_t{}])>;
  static_assert(std::is_integral_v<Index> && std::is_signed_v<Index>,
                "equation indices require a signed integral type");
  for (std::size_t cell = 0; cell < count; ++cell)
    if (equation[cell] >= 0) output[cell] = input[equation[cell]];
}
}  // namespace veng
