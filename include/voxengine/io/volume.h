#pragma once

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "voxengine/field/adapt/sparse_grid.h"
#include "voxengine/field/adapt/volume_topology.h"
#include "voxengine/io/volume_block.h"
#include "voxengine/tree/data/nary_tree.h"

namespace veng {

struct VolumeFieldInfo {
  std::string topology, type;
  uint32_t version = 0;
  VolumeMetadata metadata;
  uint32_t blockCount = 0;
};

namespace volume_detail {
struct Archive;
struct Channel {
  VolumeFieldInfo info;
  VolumeBytes background;
  std::vector<uint32_t> ids;  // Zero selects the field background.
  using Payload = std::shared_ptr<const VolumeBytes>;
  std::vector<Payload> blocks;
  std::function<Payload(uint32_t)> fetch;
  std::size_t blockLimit = 64u << 20;
  template <class T>
  T Background() const {
    if (info.type != ValueCodec<T>::Name() || info.version != ValueCodec<T>::Version)
      throw std::invalid_argument("VSG1 field type or version mismatch");
    ValueDecoder decoder(background);
    auto value = decoder.Get<T>();
    decoder.Finish();
    return value;
  }
  Payload Read(uint32_t id) const {
    if (!id || id > info.blockCount) throw std::out_of_range("VSG1 block ID");
    return fetch ? fetch(id - 1) : blocks.at(id - 1);
  }
};
template <class T>
Channel MakeChannel(const std::string& topology, const T& background, VolumeMetadata tags) {
  Channel field;
  field.info = {topology, ValueCodec<T>::Name(), ValueCodec<T>::Version, std::move(tags), 0};
  ValueEncoder encoder;
  encoder.Put(background);
  field.background = std::move(encoder.bytes);
  if (field.info.type.empty() || field.background.empty())
    throw std::invalid_argument("invalid VSG1 codec");
  return field;
}
}  // namespace volume_detail

template <class T, uint32_t Width = DefaultBlockSide>
class VolumeField3 {
 public:
  using Value = T;
  using Coordinate = Coord3i;
  using Block = LeafBlock<Width, T, 3>;
  using Halo = typename SparseGrid3<T, Width>::Halo;
  static constexpr unsigned Dim = 3;
  static constexpr int Side = Width;
  static Coord3i Origin(Coord3i key) { return SparseGrid3<T, Width>::Origin(key); }
  GridMetric<3> GetMetric() const { return GridMetric<3>({Spacing(), Spacing(), Spacing()}); }
  const VolumeTopology3& Topology() const { return *topology_; }
  const VolumeFieldInfo& Info() const { return field_->info; }
  T OutsideValue() const { return background_; }
  double Spacing() const { return topology_->spacing; }
  uint32_t BlockId(uint32_t leaf) const { return field_->ids.at(leaf); }
  void ReadBlock(uint32_t id, Block& block) const {
    if (!id) {
      block.Fill(background_);
      return;
    }
    volume_detail::DecodeRuns<T>(*field_->Read(id), field_->blockLimit, Block::TOTAL_CELLS,
                                 [&](uint32_t i, uint32_t n, const T& value) {
                                   std::fill_n(block.Data().begin() + i, n, value);
                                 });
  }
  Block ReadBlock(uint32_t id) const {
    Block block;
    ReadBlock(id, block);
    return block;
  }
  // The pointer is valid until the next lookup on this view.
  const Block* FindBlock(Coord3i key) const {
    const auto h = topology_->Find(key);
    if (!h.IsLeaf()) return nullptr;
    const auto id = BlockId(h.GetIndex());
    if (!id) return nullptr;
    if (cachedId_ != id) {
      auto next = std::make_shared<Block>();
      ReadBlock(id, *next);
      cache_ = std::move(next);
      cachedId_ = id;
    }
    return cache_.get();
  }
  T Sample(Coord3i p) const {
    const auto* block = FindBlock(SparseGrid3<T, Width>::Key(p));
    return block ? (*block)[SparseGrid3<T, Width>::Offset(p)] : background_;
  }
  void ReadHalo(Coord3i key, Halo& halo) const {
    Origin(key);
    AssembleBlockHaloInto<Side, 3, 1>(halo, background_, [&](std::size_t slot) {
      Coord3i neighbor = key;
      if (!HaloNeighbor3(neighbor, slot)) return static_cast<const T*>(nullptr);
      const auto* b = FindBlock(neighbor);
      return b ? b->Data().data() : nullptr;
    });
  }
  template <class Visit>
  void ForEachBlock(Visit visit, std::size_t maxBlocks = 1048576) const {
    auto block = std::make_unique<Block>();
    topology_->ForEachLeaf(
        [&](Coord3i key, uint32_t leaf) {
          const auto id = BlockId(leaf);
          if (id) {
            ReadBlock(id, *block);
            visit(key, std::as_const(*block));
          }
        },
        maxBlocks);
  }
  SparseGrid3<T, Width> ToGrid(std::size_t maxBlocks = 1048576) const {
    SparseGrid3<T, Width> result(background_, Spacing());
    ForEachBlock([&](Coord3i key, const Block& data) { result.SetBlock(key, data); }, maxBlocks);
    return result;
  }
  // Preserve all shared handles when converting to an editable tree.
  NaryTree<Block> ToTree(std::shared_ptr<TreeTopology<8>> target = {}) const {
    const auto& dag = topology_->dag;
    if (target) {
      if (target->GetRoot() != dag.GetRoot() || target->GetLeafCount() != dag.GetLeafCount() ||
          target->NodeStorage().Capacity() != dag.NodeStorage().Capacity())
        throw std::invalid_argument("incompatible destination topology");
      for (uint32_t i = 0; i < dag.NodeStorage().Capacity(); ++i) {
        const auto h = NodeHandle::Internal(i);
        const auto* node = target->LookupNode(h);
        if (!node || node->Children() != dag.LookupNode(h)->Children() ||
            target->GetNodeLevel(h) != dag.GetNodeLevel(h))
          throw std::invalid_argument("incompatible destination topology");
      }
    } else
      target = std::make_shared<TreeTopology<8>>(dag);
    NaryTree<Block> result(std::move(target));
    auto block = std::make_unique<Block>();
    for (uint32_t i = 0; i < field_->ids.size(); ++i) {
      ReadBlock(BlockId(i), *block);
      result.SetLeafBlock(NodeHandle::Leaf(i), *block);
    }
    return result;
  }

 private:
  friend class Volume3;
  VolumeField3(std::shared_ptr<const VolumeTopology3> topo,
               std::shared_ptr<const volume_detail::Channel> field)
      : topology_(std::move(topo)), field_(std::move(field)) {
    if (topology_->blockSide != Width) throw std::invalid_argument("VSG1 leaf side mismatch");
    background_ = field_->Background<T>();
  }
  std::shared_ptr<const VolumeTopology3> topology_;
  std::shared_ptr<const volume_detail::Channel> field_;
  T background_{};
  mutable std::shared_ptr<const Block> cache_;
  mutable uint32_t cachedId_ = 0;
};

class Volume3 {
 public:
  VolumeMetadata metadata;
  const VolumeTopology3& Topology(const std::string& name) const { return *topologies_.at(name); }
  const VolumeFieldInfo& Info(const std::string& name) const { return fields_.at(name)->info; }
  const std::string& SingleFieldName() const {
    if (fields_.size() != 1) throw std::invalid_argument("expected exactly one volume field");
    return fields_.begin()->first;
  }
  std::vector<std::string> FieldNames() const { return Names(fields_); }
  std::vector<std::string> TopologyNames() const { return Names(topologies_); }
  template <class T, uint32_t Width = DefaultBlockSide>
  VolumeField3<T, Width> GetField(const std::string& name) const {
    const auto& field = fields_.at(name);
    return VolumeField3<T, Width>(topologies_.at(field->info.topology), field);
  }

  // Runtime consumers can sample or re-tile a field without instantiating every file side.
  template <class T>
  T Sample(const std::string& name, Coord3i p) const {
    const auto& field = *fields_.at(name);
    auto result = field.Background<T>();
    const auto& layout = Topology(field.info.topology);
    const auto side = layout.blockSide;
    const auto h = layout.Find(BlockKey3(p, static_cast<int>(side)));
    if (!h.IsLeaf()) return result;
    const auto id = field.ids.at(h.GetIndex());
    if (!id) return result;
    const auto offset = BlockOffset3(p, side);
    volume_detail::DecodeRuns<T>(*field.Read(id), field.blockLimit, side * side * side,
                                 [&](uint32_t i, uint32_t n, const T& v) {
                                   if (offset >= i && offset < i + n) result = v;
                                 });
    return result;
  }

  template <class T, class Output, class Project>
  Output ProjectGrid(const std::string& name, Project project,
                     std::size_t maxBlocks = 1048576) const {
    const auto& field = *fields_.at(name);
    const auto& layout = Topology(field.info.topology);
    const auto side = layout.blockSide;
    Output result(project(field.Background<T>()), layout.spacing);
    layout.ForEachLeaf(
        [&](Coord3i key, uint32_t leaf) {
          const auto id = field.ids.at(leaf);
          if (!id) return;
          const auto origin = BlockOrigin3(key, side);
          volume_detail::DecodeRuns<T>(
              *field.Read(id), field.blockLimit, side * side * side,
              [&](uint32_t i, uint32_t n, const T& value) {
                const auto v = project(value);
                if (v == result.OutsideValue()) return;
                for (uint32_t j = i; j < i + n; ++j)
                  result.Set(BlockPoint3(origin, static_cast<int>(j), static_cast<int>(side)), v);
                if (result.BlockCount() > maxBlocks) throw std::length_error("grid expansion limit");
              });
        },
        maxBlocks);
    return result;
  }
  template <class T, uint32_t Width = DefaultBlockSide>
  SparseGrid3<T, Width> LoadGrid(const std::string& name, std::size_t maxBlocks = 1048576) const {
    if (Topology(Info(name).topology).blockSide == Width)
      return GetField<T, Width>(name).ToGrid(maxBlocks);
    return ProjectGrid<T, SparseGrid3<T, Width>>(name, [](const T& v) { return v; }, maxBlocks);
  }

 private:
  friend class VolumeBuilder3;
  friend struct volume_detail::Archive;
  template <class M>
  static std::vector<std::string> Names(const M& items) {
    std::vector<std::string> names;
    for (const auto& item : items) names.push_back(item.first);
    return names;
  }
  std::map<std::string, std::shared_ptr<const VolumeTopology3>> topologies_;
  std::map<std::string, std::shared_ptr<const volume_detail::Channel>> fields_;
};

// Build a snapshot from grids or from an existing DAG, independently per group.
class VolumeBuilder3 {
 public:
  VolumeMetadata metadata;
  void SetTransform(const std::string& topology, const Affine3& transform) {
    groups_[topology].layout.transform = transform;
  }
  void SetTopologyMetadata(const std::string& topology, VolumeMetadata data) {
    groups_[topology].layout.metadata = std::move(data);
  }
  template <class T, uint32_t Width = DefaultBlockSide>
  void AddGrid(const std::string& topology, const std::string& name,
               const SparseGrid3<T, Width>& grid, VolumeMetadata tags = {},
               VolumeCompression compression = VolumeCompression::Adaptive) {
    auto& group = GroupFor(topology, name, grid.Spacing(), Width);
    if (group.source) throw std::invalid_argument("cannot mix native DAG and grid bindings");
    auto field = volume_detail::MakeChannel(topology, grid.OutsideValue(), std::move(tags));
    Dictionary dictionary{field, compression};
    std::map<Coord3i, uint32_t> keys;
    grid.ForEachBlock(
        [&](Coord3i key, const auto& block) { keys.emplace(key, dictionary.Insert(block)); });
    group.keys.emplace(name, std::move(keys));
    group.fields.emplace(name, std::move(field));
  }

  // Re-tile runtime inputs (e.g. Python) using the same codec and joint deduplication.
  template <class T, uint32_t Width>
  void AddReblockedGrid(const std::string& topology, const std::string& name,
                        const SparseGrid3<T, Width>& grid, uint32_t side, VolumeMetadata tags = {},
                        VolumeCompression compression = VolumeCompression::Adaptive) {
    if (side == Width) return AddGrid(topology, name, grid, std::move(tags), compression);
    if (!ValidBlockSide3(side) || side * side * side >= (64u << 20))
      throw std::invalid_argument("invalid or oversized VSG1 block");
    auto& group = GroupFor(topology, name, grid.Spacing(), side);
    if (group.source) throw std::invalid_argument("cannot mix native DAG and grid bindings");
    auto field = volume_detail::MakeChannel(topology, grid.OutsideValue(), std::move(tags));
    Dictionary dictionary{field, compression};
    std::map<Coord3i, uint32_t> keys;
    grid.ForEachActive(
        [&](Coord3i p, const T&) { keys.emplace(BlockKey3(p, static_cast<int>(side)), 0); });
    for (auto& entry : keys) {
      const auto origin = BlockOrigin3(entry.first, side);
      entry.second = dictionary.Intern(volume_detail::PackCells(
          side * side * side,
          [&](uint32_t i) {
            return grid.Sample(BlockPoint3(origin, static_cast<int>(i), static_cast<int>(side)));
          },
          compression));
    }
    group.keys.emplace(name, std::move(keys));
    group.fields.emplace(name, std::move(field));
  }
  // Visit each reachable source handle once, even for exponentially repeated subtrees.
  template <class T, uint32_t Width = DefaultBlockSide>
  void AddTree(const std::string& topology, const std::string& name,
               const NaryTree<LeafBlock<Width, T, 3>>& tree, const T& background,
               Coord3i blockOrigin = {}, double spacing = 1, VolumeMetadata tags = {},
               VolumeCompression compression = VolumeCompression::Adaptive) {
    auto& group = GroupFor(topology, name, spacing, Width);
    if (!group.keys.empty()) throw std::invalid_argument("cannot mix grid and native DAG bindings");
    if (!group.source) {
      auto layout = group.layout;
      layout.blockOrigin = blockOrigin;
      auto leaves = Import(layout, *tree.topology());
      group.layout = std::move(layout);
      group.leaves = std::move(leaves);
      group.source = tree.topology();
    } else if (group.source != tree.topology() || group.layout.blockOrigin != blockOrigin ||
               group.sourceRoot != tree.GetRoot()) {
      throw std::invalid_argument("expected one stable native topology");
    }
    group.sourceRoot = tree.GetRoot();
    auto field = volume_detail::MakeChannel(topology, background, std::move(tags));
    Dictionary dictionary{field, compression};
    for (auto leaf : group.leaves) {
      const auto* block = tree.GetLeafBlock(leaf);
      field.ids.push_back(block ? dictionary.Insert(*block) : 0);
    }
    group.fields.emplace(name, std::move(field));
  }

  Volume3 Build() const {
    Volume3 result;
    result.metadata = metadata;
    for (const auto& pair : groups_) {
      const auto& group = pair.second;
      if (group.fields.empty()) throw std::invalid_argument("topology has no fields");
      auto layout = std::make_shared<VolumeTopology3>(group.layout);
      auto fields = group.fields;
      if (!group.source) Join(*layout, group.keys, fields);
      volume_detail::Validate(*layout);
      result.topologies_.emplace(pair.first, std::move(layout));
      for (auto& field : fields)
        result.fields_.emplace(field.first,
                               std::make_shared<volume_detail::Channel>(std::move(field.second)));
    }
    return result;
  }

 private:
  using Fields = std::map<std::string, volume_detail::Channel>;
  using Keys = std::map<std::string, std::map<Coord3i, uint32_t>>;
  struct Group {
    VolumeTopology3 layout;
    Keys keys;
    Fields fields;
    std::shared_ptr<const TreeTopology<8>> source;
    NodeHandle sourceRoot;
    std::vector<NodeHandle> leaves;
  };
  std::map<std::string, Group> groups_;

  struct Dictionary {
    volume_detail::Channel& field;
    VolumeCompression compression;
    std::unordered_multimap<uint32_t, uint32_t> hashes{};
    template <class Block>
    uint32_t Insert(const Block& block) {
      return Intern(volume_detail::Pack(block, compression));
    }
    uint32_t Intern(VolumeBytes bytes) {
      if (bytes.size() > field.blockLimit) throw std::length_error("VSG1 block too large");
      const auto hash = volume_detail::Checksum(bytes);
      const auto range = hashes.equal_range(hash);
      for (auto it = range.first; it != range.second; ++it)
        if (*field.blocks[it->second - 1] == bytes) return it->second;
      if (field.blocks.size() >= UINT32_MAX) throw std::length_error("too many VSG1 blocks");
      field.blocks.push_back(std::make_shared<const VolumeBytes>(std::move(bytes)));
      const auto id = ++field.info.blockCount;
      hashes.emplace(hash, id);
      return id;
    }
  };
  Group& GroupFor(const std::string& topology, const std::string& name, double spacing,
                  uint32_t side) {
    if (topology.empty() || name.empty()) throw std::invalid_argument("empty volume name");
    for (const auto& entry : groups_)
      if (entry.second.fields.count(name)) throw std::invalid_argument("duplicate volume field");
    auto& group = groups_[topology];
    if (!group.fields.empty() && group.layout.spacing != spacing)
      throw std::invalid_argument("shared fields require matching spacing");
    if (!group.fields.empty() && group.layout.blockSide != side)
      throw std::invalid_argument("shared fields require matching leaf sides");
    group.layout.blockSide = side;
    group.layout.spacing = spacing;
    return group;
  }
  static void Join(VolumeTopology3& layout, const Keys& keys, Fields& fields) {
    std::map<Coord3i, std::vector<uint32_t>> rows;
    std::size_t column = 0;
    for (const auto& field : keys) {
      for (const auto& entry : field.second) {
        auto& row = rows[entry.first];
        if (row.empty()) row.resize(fields.size());
        row[column] = entry.second;
      }
      ++column;
    }
    std::map<std::vector<uint32_t>, NodeHandle> signatures;
    std::map<Coord3i, NodeHandle> leaves;
    for (const auto& row : rows) {
      auto& h = signatures[row.second];
      if (!h.IsValid()) {
        h = layout.dag.CreateLeaf();
        column = 0;
        for (auto& field : fields) field.second.ids.push_back(row.second[column++]);
      }
      leaves.emplace(row.first, h);
    }
    volume_detail::BuildLevels(layout, std::move(leaves));
  }
  static std::vector<NodeHandle> Import(VolumeTopology3& layout, const TreeTopology<8>& source) {
    std::map<NodeHandle, NodeHandle> mapped;
    std::vector<NodeHandle> leaves;
    const auto copy = [&](auto&& self, NodeHandle h, unsigned depth) -> NodeHandle {
      if (!h.IsValid()) return {};
      if (depth > BlockDepth3(layout.blockSide))
        throw std::invalid_argument("native DAG too deep or cyclic");
      auto pair = mapped.emplace(h, NodeHandle{});
      auto& out = pair.first->second;
      if (!pair.second) {
        if (!out.IsValid()) throw std::invalid_argument("cyclic native DAG");
        return out;
      }
      if (h.IsLeaf()) {
        if (h.GetIndex() >= source.GetLeafCount()) throw std::invalid_argument("missing native leaf");
        leaves.push_back(h);
        return out = layout.dag.CreateLeaf();
      }
      const auto* node = source.LookupNode(h);
      if (!node) throw std::invalid_argument("missing native node");
      auto children = node->Children();
      bool any = false;
      for (auto& child : children) {
        child = self(self, child, depth + 1);
        any |= child.IsValid();
      }
      if (!any && !depth) return {};
      return out = layout.dag.BuildInternal(children);
    };
    layout.dag.SetRootDirect(copy(copy, source.GetRoot(), 0));
    volume_detail::Validate(layout);
    return leaves;
  }
};

}  // namespace veng
