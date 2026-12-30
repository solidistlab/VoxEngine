#pragma once

#include <voxengine/io/vsg1.h>
#include <voxengine/tree/data/nary_tree.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <map>
#include <vector>
#include <stdexcept>
#include <string>

namespace metropolis {
using Grid = veng::SparseGrid3<uint8_t>;
using Tree = veng::Octree<Grid::Block>;
using Handle = veng::NodeHandle;
constexpr int Lot = 32, District = 256, Height = District, Extent = 2048 * District;
static_assert(Lot % Grid::Side == 0, "City lots must contain complete leaf blocks");
constexpr auto Palette =
    "247B98 647284 354356 E6BE72 66835E 478778 266052 4C809B 539B9F "
    "294565 C0825B FFDA83 E9E0CA A2B4C0 334455 FF6241 81F2FE B44733 "
    "B6ADA0 425267";
enum Material : uint8_t {
  Air,
  Water,
  Stone,
  Road,
  Stripe,
  Grass,
  TreeTop,
  Pine,
  Glass,
  Jade,
  Indigo,
  Copper,
  Light,
  Ivory,
  Silver,
  Slate,
  Beacon,
  Neon,
  Vermilion,
  Pavement,
  Lobby
};

inline uint32_t Mix(uint32_t n) {
  n ^= n >> 16;
  n *= 0x7feb352du;
  n ^= n >> 15;
  n *= 0x846ca68bu;
  return n ^ (n >> 16);
}

inline uint8_t Bridge(int x, int y, int z) {
  const int dx = std::abs(x - Lot / 2), dy = std::min(y, District - 1 - y);
  const int deck = std::min(12, 6 + dy / 6);
  const int pier = std::abs(dy - 48);
  if (dx <= 12 && pier <= 5 && z < 8) return Stone;
  if (dx <= 9 && z == deck) return dx == 0 || dx == 7 ? Stripe : Road;
  if (dx <= 10 && z >= deck - 2 && z < deck) return z == deck - 1 ? Vermilion : Slate;
  if (pier <= 2 && z <= 73 && (std::abs(dx - 9) < 2 || (dx < 9 && (z == 40 || z == 64 || z == 65))))
    return Vermilion;
  if (dx == 9 && pier == 0 && z == 74) return Beacon;
  const int cable = dy < 48 ? 10 + dy * 60 / 48 : 23 + (128 - dy) * (128 - dy) * 47 / 6400;
  if (dx == 9 && (std::abs(z - cable) <= 1 || (dy % 6 == 0 && z >= deck && z < cable)))
    return Vermilion;
  if (dx == 8 && z == deck + 1) return dy % 8 == 0 ? Light : Silver;
  return z <= 2 ? Water : Air;
}

struct Parcel {
  int height, style, seed;
  uint8_t operator()(int i, int j, int k) const {
    if (style == -2) return Bridge(i, j + seed * Lot, k);
    if (style == -1) return k <= 2 ? Water : Air;
    const int x = std::abs(i - 16), y = std::abs(j - 16);
    const int edge = std::min({i, j, 31 - i, 31 - j});
    if (k < 6) return Stone;
    if (style == -3 && x <= 9) return k > 6 ? Air : (x == 0 || x == 7) ? Stripe : Road;
    if (k == 6) {
      if (edge == 0 && ((i + j) % 6) < 3) return Stripe;
      if (edge < 3) return Road;
      if (edge == 3 && (i + j) % 11 == 0) return Light;
      return !height && edge > 5 ? Grass : Pavement;
    }
    const int z = k - 7;
    if (!height) {
      const int u = i % 8 - 4, v = j % 8 - 4;
      if (edge < 5 || x < 2 || y < 2) return Air;
      const int dz = z - 4 - ((i / 8 + j / 8 + seed) % 4);
      if (u * u + v * v + dz * dz <= 9) return (i / 8 + j / 8 + seed) % 2 ? Pine : TreeTop;
      return u == 0 && v == 0 && dz < 0 ? Copper : Air;
    }

    // One foundation marker per occupied parcel makes building counts measurable on reload.
    if (x == 0 && y == 0 && z == 0) return Lobby;
    if (x <= 12 && y <= 12 && z < 5) return z == 3 ? Light : Slate;
    const int w = 8 + seed % 4, d = 8 + (seed / 4) % 4;
    const bool spire = style == 2 || style == 4;
    if (z >= height) {
      if (spire && x == 0 && y == 0 && z < height + 21) return z == height + 20 ? Beacon : Silver;
      if (spire && x <= 2 && y <= 2 && z < height + 6) return z == height + 5 ? Neon : Ivory;
      if (x <= 3 && y <= 2 && z < height + 3) return z == height + 2 ? Silver : Slate;
      return Air;
    }
    int a = w, b = d;
    if (style == 2) {
      const int tier = (z * 4 / height);
      a -= tier;
      b -= tier;
    }
    if (style == 3) {
      if (z > height / 2) b -= 3;
      if (z > height * 4 / 5) a -= 3;
    }
    if (style == 4) {
      const int tier = z * 10 / height;
      a -= std::max(0, tier - 5);
      b -= tier / 3;
    }
    const int dist = style == 1 ? (w * w - x * x - y * y) : std::min(a - x, b - y);
    if (dist < 0 || (style != 1 && x + y > a + b - 2)) return Air;
    const Material trim = seed % 3 ? Ivory : Silver;
    if (z == height - 1) return dist == 0 ? trim : Stone;
    if (z == height - 2 || (style == 4 && z % 22 == 0)) return seed % 2 ? Neon : Light;
    if (z == height - 3 || z % 16 == 0) return trim;
    if (dist > 1 && style != 1) return Stone;
    if (style == 2 && ((x + 1) % 5 == 0 || (y + 1) % 5 == 0)) return trim;
    if (style == 3 && (x % 6 == 0 || y % 6 == 0)) return Copper;
    if (z % 4 == 0 || (i + j) % 4 == 0) return Slate;
    const unsigned window = Mix((i / 2 + 17 * (j / 2) + 257 * (z / 4)) + seed * 7853);
    if (window % 13 < 2) return Light;
    constexpr uint8_t glass[] = {Glass, Jade, Indigo, Copper, Glass, Indigo};
    return glass[seed % 6];
  }
};

using Stack = std::array<Handle, Height / Lot>;
enum Zone { Sea, Grove, Low, Mid, High, Core, Crossing };

inline Parcel DistrictLot(Zone zone, int variant, int x, int y) {
  const uint32_t n = Mix((variant % 64) * 31337 + x + 391 * y);
  if (zone == Sea || zone == Crossing)
    return zone == Crossing && x == 3 * Lot ? Parcel{0, -2, y / Lot} : Parcel{0, -1, 0};
  if (variant >= 64 && x == 3 * Lot && y == (variant >= 128 ? District - Lot : 0))
    return Parcel{0, -3, 0};
  if (zone == Core && x == 4 * Lot && y == 3 * Lot) return Parcel{213, 4, 7};
  if (zone == Grove || n % 13 == 0) return Parcel{0, 0, int(n % 3)};
  const int rank = zone == Low ? 0 : zone == Mid ? 1 : zone == High ? 2 : 3;
  const int story = rank * 2 + int((n / 13) % 4);
  const int h = 12 + story * 4 + story * story;
  const int seed = int((n / 79) % 16);
  return Parcel{h, seed % 5, seed};
}

// Cache columns of cubes. Four parcels combine horizontally and two levels
// vertically. All cubes are aligned to the same leaf lattice.
class City {
  Tree tree{veng::EmptyTreeTopologyTag{}};
  std::map<std::array<int, 3>, Stack> lots;
  std::map<std::array<int, 2>, Handle> districts;

  Handle Cube(const Parcel& p, int x, int y, int z, int size) {
    if (z >= p.height + 28 && p.style != -2) return {};
    if (size == Grid::Side) {
      Grid::Block leaf;
      bool filled = false;
      for (int i = 0; i < Grid::Layout::Cells; ++i) {
        const auto a = veng::BlockPoint3({x, y, z}, i, Grid::Side);
        leaf[i] = p(a[0], a[1], a[2]);
        filled |= leaf[i] != Air;
      }
      return filled ? tree.CreateLeaf(leaf) : Handle{};
    }
    const int half = size / 2;
    std::array<Handle, 8> children{};
    for (int i = 0; i < 8; ++i)
      children[i] = Cube(p, x + (i >> 2) * half, y + (i / 2 % 2) * half, z + (i % 2) * half, half);
    return Join(children);
  }

  Handle Join(const std::array<Handle, 8>& children) {
    for (auto h : children)
      if (h.IsValid()) return tree.BuildInternal(children);
    return {};
  }

  Stack Plot(const Parcel& p) {
    auto [it, added] = lots.try_emplace({p.height, p.style, p.seed});
    if (added)
      for (int z = 0; z < Height; z += Lot) it->second[z / Lot] = Cube(p, 0, 0, z, Lot);
    return it->second;
  }

  Stack Quarter(Zone zone, int variant, int x, int y, int size) {
    if (size == Lot) return Plot(DistrictLot(zone, variant, x, y));
    std::array<Stack, 4> columns;
    for (int i = 0; i < 4; ++i)
      columns[i] = Quarter(zone, variant, x + i / 2 * (size / 2), y + i % 2 * (size / 2), size / 2);
    Stack out{};
    for (int z = 0; z < Height / size; ++z) {
      std::array<Handle, 8> children;
      for (int i = 0; i < 8; ++i) children[i] = columns[i / 2][2 * z + i % 2];
      out[z] = Join(children);
    }
    return out;
  }

  Handle Tile(int x, int y) {
    const uint32_t n = Mix(uint32_t(x) * 131071u + uint32_t(y));
    const double river = 27 * std::sin(x * .021) + 12 * std::sin(x * .064);
    const double coast =
        std::hypot(x * .95, y + 12.) + 47 * std::sin(y * .019 + x * .03) + 18 * std::cos(x * .081);
    // Warp the spacing of downtown clusters while retaining reusable districts.
    const double u = x + 13. + 17. * std::sin(y * .039) + 9. * std::sin(x * .068 + y * .021);
    const double v = y + 11. + 14. * std::sin(x * .044) + 7. * std::cos(y * .081 - x * .035);
    const double center = std::hypot(std::remainder(u, 53.), std::remainder(v, 43.));
    Zone zone = center < 2 ? Core : center < 6 ? High : center < 14 ? Mid : Low;
    if (n % 17 == 0) zone = Grove;
    if (coast > 0.45 * Extent / District || std::abs(y - river) < 4 ||
        std::abs(x + 60 * std::sin(y * .018) - 138) < 4)
      zone = Sea;
    if (std::abs(x) < 12 && std::abs(y) < 12) {
      const auto r = std::hypot(x + .4, y - .1);
      zone = r < 1 ? Core : r < 2.2 ? High : r < 5 ? Mid : Low;
      if (y == -1) zone = x % 2 == 0 ? Crossing : Sea;
      if (y == -2) zone = Low;
    }
    int variant = zone == Sea || zone == Crossing ? 0 : int(n % 64);
    if (std::abs(x) < 12 && x % 2 == 0 && (y == 0 || y == -2)) variant += y == 0 ? 64 : 128;
    auto [it, added] = districts.try_emplace({int(zone), variant});
    if (added) it->second = Quarter(zone, variant, 0, 0, District)[0];
    return it->second;
  }

  Handle Region(int x, int y, int count) {
    if (count == 1) return Tile(x, y);
    std::array<Handle, 8> children{};
    const int half = count / 2;
    for (int i = 0; i < 4; ++i)
      children[2 * i] = Region(x + (i / 2) * half, y + (i % 2) * half, half);
    return tree.BuildInternal(children);
  }

 public:
  veng::Volume3 Build() {
    constexpr auto n = Extent / District;
    tree.topology()->SetRootDirect(Region(-n / 2, -n / 2, n));
    veng::VolumeBuilder3 builder;
    builder.metadata["name"] = "Metropolis";
    builder.metadata["palette.rgb8"] = Palette;
    builder.AddTree("city", "blocks", tree, uint8_t{0});
    return builder.Build();
  }
};
struct Counts {
  uint64_t occupied = 0, towers = 0, leaves = 0;
  void Add(const Counts& rhs) {
    occupied += rhs.occupied;
    towers += rhs.towers;
    leaves += rhs.leaves;
  }
};

// Zero denotes an empty octant. Other indices start at one. Count and upload
// each handle once, while accounting for all spatial occurrences it represents.
struct Packed {
  std::vector<uint32_t> nodes;
  std::vector<uint8_t> blocks;
  uint32_t root = 0;
  int densityOffset = 0;
  Counts total;
  explicit Packed(const veng::Volume3& volume) {
    const auto field = volume.GetField<uint8_t>("blocks");
    const auto& layout = field.Topology();
    const auto& dag = layout.dag;
    const auto levels = dag.GetDepth();
    if (field.OutsideValue() != 0 || volume.metadata.at("name") != "Metropolis" ||
        layout.blockOrigin != veng::Coord3i{} || (uint64_t(Grid::Side) << levels) != Extent ||
        !dag.GetRoot().IsInternal())
      throw std::runtime_error("Expected a Metropolis VSG1 volume");
    constexpr size_t cells = Grid::Layout::Cells;
    const size_t n = dag.NodeStorage().Size();
    const size_t m = dag.GetLeafCount();
    std::vector<Counts> lower(m + 1), upper(n + 1);
    densityOffset = int((n + 1) * 8);
    nodes.resize((n + 1) * 9);
    blocks.resize((m + 1) * cells);
    for (uint32_t i = 0; i < m; ++i) {
      const auto block = field.ReadBlock(field.BlockId(i));
      auto& count = lower[i + 1];
      count.leaves = 1;
      for (unsigned j = 0; j < cells; ++j) {
        const auto label = block.Data()[j];
        count.occupied += label != 0;
        count.towers += label == Lobby;
        blocks[(i + 1) * cells + j] = label;
      }
    }
    for (uint32_t i = 0; i < n; ++i) {
      const auto* node = dag.LookupNode(Handle::Internal(i));
      for (unsigned j = 0; j < 8; ++j) {
        const auto h = node->GetChild(j);
        if (!h.IsValid()) continue;
        const auto id = h.GetIndex() + 1;
        nodes[(i + 1) * 8 + j] = id;
        upper[i + 1].Add(h.IsLeaf() ? lower.at(id) : upper.at(id));
      }
      if ((uint64_t(Grid::Side) << dag.GetNodeLevel(Handle::Internal(i))) == District)
        nodes[densityOffset + i + 1] = uint32_t(upper[i + 1].occupied);
    }
    root = dag.GetRoot().GetIndex() + 1;
    total = upper.at(root);
    std::cout << Extent << " x " << Extent << " x " << Height << "  dense envelope "
              << uint64_t(Extent) * Extent * Height << " bytes\n"
              << total.occupied << " occupied voxels, " << total.towers << " towers\n"
              << total.leaves << " spatial leaf blocks -> " << m << " unique leaves + " << n
              << " internal nodes\n"
              << nodes.size() * sizeof(uint32_t) + blocks.size()
              << " bytes of node, district density and voxel data\n";
  }
  uint8_t Sample(veng::Coord3i p) const {
    uint32_t h = root;
    for (int side = Extent / 2; side >= Grid::Side; side /= 2) {
      const unsigned slot = 4 * bool(p[0] & side) + 2 * bool(p[1] & side) + bool(p[2] & side);
      h = nodes.at(8 * h + slot);
      if (!h) return 0;
    }
    return blocks.at(h * Grid::Layout::Cells + Grid::Offset(p));
  }
  void Verify(const veng::Volume3& volume) const {
    constexpr int c = Extent / 2;
    if (total.towers < 10000000 || total.occupied < 100000000000ull ||
        total.leaves < 10000ull * blocks.size() / Grid::Layout::Cells ||
        Sample({c + 112, c - 272, 6}) != Stripe || Sample({c + 112, c + 16, 6}) != Stripe ||
        Sample({c + 112, c - 128, 12}) != Stripe || Sample({c + 144, c + 112, 7}) != Lobby ||
        Sample({c + 144, c + 112, 240}) != Beacon || Sample({c + 16, c - 120, 2}) != Water ||
        Sample({c + 16, c - 120, 12}) != Air)
      throw std::runtime_error("Missing city landmark or unexpected DAG expansion");
    const auto field = volume.GetField<uint8_t>("blocks");
    for (unsigned i = 0; i < 4096; ++i) {
      const veng::Coord3i p{int(Mix(i * 3) % Extent), int(Mix(i * 3 + 1) % Extent),
                            int(Mix(i * 3 + 2) % Height)};
      if (Sample(p) != field.Sample(p)) throw std::runtime_error("Packed DAG sample mismatch");
    }
  }
};
}  // namespace metropolis
