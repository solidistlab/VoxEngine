#pragma once

namespace veng::api {

template <class Input, class Output, class ValueOp>
void MapValues(Input first, Input last, Output output, ValueOp op) {
  for (; first != last; ++first, ++output) *output = op(*first);
}

}  // namespace veng::api
