#include <voxengine/tree/view/block_halo.h>
#include <voxengine/tree/data/leaf_block.h>
#include <iostream>
#include <stdexcept>

namespace {
void Check(bool ok) { if (!ok) throw std::runtime_error("dense halo oracle mismatch"); }
template <std::size_t B, std::size_t D, std::size_t P>
void Oracle() {
  constexpr auto cells = veng::detail::HaloCellCount(B, D);
  constexpr auto side = B + 2 * P;
  constexpr auto total = veng::detail::HaloCellCount(side, D);
  using Block = std::array<int, cells>;
  std::array<Block, veng::NeighborhoodBlockCount(D)> blocks{};
  std::array<const Block*, veng::NeighborhoodBlockCount(D)> pointers{};
  for (std::size_t slot = 0; slot < blocks.size(); ++slot)
    for (std::size_t i = 0; i < cells; ++i)
      blocks[slot][i] = static_cast<int>(slot * cells + i + 1);
  for (std::size_t mode = 0; mode < blocks.size() + 3; ++mode) {
    for (std::size_t slot = 0; slot < blocks.size(); ++slot)
      pointers[slot] = mode == 1 || mode == slot + 2 ||
          (mode == blocks.size() + 2 && slot % 3 == 0) ? nullptr : &blocks[slot];
    const auto halo = veng::AssembleBlockHalo<B, D, P>(pointers, -7);
    std::array<int, total> direct{};
    std::array<unsigned, veng::NeighborhoodBlockCount(D)> reads{};
    veng::AssembleBlockHaloInto<B, D, P>(direct, -7, [&](std::size_t slot) {
      ++reads[slot];
      return pointers[slot] ? pointers[slot]->data() : nullptr;
    });
    Check(direct == halo);
    std::array<unsigned, total> visits{};
    veng::ForEachHaloBlock<B, D, P>([&](std::size_t slot, const auto& piece) {
      std::size_t index = 0;
      for (int delta : piece.offset)
        index = index * 3 + static_cast<std::size_t>(delta + 1);
      Check(index == slot);
      piece.ForEachCell([&](std::size_t from, std::size_t to) {
        Check(from < cells && to < total);
        Check(halo[to] == (pointers[slot] ? blocks[slot][from] : -7));
        ++visits[to];
      });
    });
    for (auto times : visits) Check(times == 1);
    for (std::size_t slot = 0; slot < reads.size(); ++slot)
      Check(reads[slot] == (P != 0 || slot == reads.size() / 2 ? 1u : 0u));
    for (std::size_t i = 0; i < total; ++i) {
      std::array<int, D> coordinate{};
      auto rest = i;
      for (std::size_t axis = D; axis-- > 0;) {
        coordinate[axis] = static_cast<int>(rest % side) - static_cast<int>(P);
        rest /= side;
      }
      std::size_t slot = 0, cell = 0;
      for (auto c : coordinate) {
        const int global = c + static_cast<int>(B);
        slot = slot * 3 + static_cast<std::size_t>(global) / B;
        cell = cell * B + static_cast<std::size_t>(global) % B;
      }
      Check(halo[i] == (pointers[slot] ? blocks[slot][cell] : -7));
    }
  }
}
}
int main() {
  try {
    Oracle<1, 2, 0>(); Oracle<1, 3, 1>();
    Oracle<2, 2, 0>(); Oracle<2, 2, 1>(); Oracle<2, 2, 2>();
    Oracle<4, 3, 0>(); Oracle<4, 3, 1>(); Oracle<4, 3, 4>();
    Oracle<8, 2, 3>(); Oracle<8, 3, 2>(); Oracle<8, 3, 3>(); Oracle<8, 3, 8>();
    veng::LeafBlock<2, double, 2> block; block.Fill(5.5);
    std::array<const decltype(block)*, 9> blocks{}; blocks[4] = &block;
    auto halo = veng::AssembleBlockHalo<2, 2, 1>(blocks, -1.0);
    Check(halo[0] == -1.0 && halo[5] == 5.5 && halo[10] == 5.5);
    struct External { std::array<int, 4> values; } external{{2, 3, 4, 5}};
    std::array<const External*, 9> adapted{}; adapted[4] = &external;
    const auto adaptedHalo = veng::AssembleBlockHalo<2, 2, 0>(adapted, -1,
        [](const External& b) { return b.values.data(); });
    Check(adaptedHalo == external.values);
    std::cout << "12 dense halo oracles, sparse boundaries and custom block access passed\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
