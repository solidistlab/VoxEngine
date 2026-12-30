#include <voxengine/tree/view/block_neighborhood.h>
#include <voxengine/tree/data/leaf_block.h>
#include <iostream>
#include <stdexcept>

namespace {
void Check(bool condition) { if (!condition) throw std::runtime_error("block neighborhood mismatch"); }
template <std::size_t B, std::size_t D>
void DenseOracle() {
  constexpr std::size_t cells = D == 2 ? B * B : B * B * B;
  constexpr std::size_t side = 3 * B;
  constexpr std::size_t total = D == 2 ? side * side : side * side * side;
  using Block = std::array<int, cells>;
  std::array<Block, veng::NeighborhoodBlockCount(D)> blocks{};
  std::array<const Block*, veng::NeighborhoodBlockCount(D)> pointers{};
  std::array<int, total> dense{};
  for (std::size_t slot = 0; slot < blocks.size(); ++slot) {
    pointers[slot] = &blocks[slot];
    for (std::size_t index = 0; index < cells; ++index) {
      blocks[slot][index] = static_cast<int>(1 + slot * cells + index);
      std::size_t block_rest = slot, cell_rest = index, offset = 0, stride = 1;
      for (std::size_t axis = 0; axis < D; ++axis) {
        offset += ((block_rest % 3) * B + cell_rest % B) * stride;
        block_rest /= 3;
        cell_rest /= B;
        stride *= side;
      }
      dense[offset] = blocks[slot][index];
    }
  }
  const int missing = -1;
  for (std::size_t index = 0; index < total; ++index) {
    std::array<int32_t, D> coordinate{};
    std::size_t rest = index;
    for (std::size_t axis = D; axis-- > 0;) {
      coordinate[axis] = static_cast<int32_t>(rest % side) - static_cast<int32_t>(B);
      rest /= side;
    }
    Check((veng::SampleBlockNeighborhood<B, D>(pointers, coordinate, missing) == dense[index]));
  }
  pointers[blocks.size() / 2] = nullptr;
  std::array<int32_t, D> center{};
  Check((&veng::SampleBlockNeighborhood<B, D>(pointers, center, missing) == &missing));
}
}
int main() {
  try {
    DenseOracle<2, 2>(); DenseOracle<4, 2>(); DenseOracle<8, 2>();
    DenseOracle<2, 3>(); DenseOracle<4, 3>(); DenseOracle<8, 3>();
    using Block = veng::LeafBlock<2, double, 2>;
    Block block;
    block.Fill(7.0);
    std::array<const Block*, 9> pointers{};
    pointers[4] = &block;
    const double missing = -3.0;
    Check((veng::SampleBlockNeighborhood<2, 2>(pointers, {0, 0}, missing) == 7.0));
    std::cout << "2D/3D shared-block dense oracles passed\n";
  } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
