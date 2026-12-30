#pragma once

#include <utility>

namespace veng {

/// Read-only view. The backend defines coordinates, lifetime and synchronization.
/// Copies preserve borrowing. Tree adapters retain a root snapshot.
template <class Backend>
class FieldView {
 public:
  static constexpr auto Dim = Backend::Dim;
  using Value = typename Backend::Value;
  using Coordinate = typename Backend::Coordinate;

  explicit FieldView(Backend backend) : backend_(std::move(backend)) {}
  Value Sample(const Coordinate& coordinate) const { return backend_.Sample(coordinate); }
  template <class Center>
  auto Around(const Center& center) const { return backend_.Around(center); }
  decltype(auto) Domain() const { return backend_.Domain(); }
  decltype(auto) GetMetric() const { return backend_.GetMetric(); }
  decltype(auto) OutsideValue() const { return backend_.OutsideValue(); }

 private:
  Backend backend_;
};

}  // namespace veng
