#pragma once

#include <cstdint>
#include <istream>
#include <memory>
#include <ostream>
#include <stdexcept>

#include "voxengine/io/volume.h"

namespace veng {

struct VolumeLimits {
  std::size_t indexBytes = 256u << 20;
  std::size_t blockBytes = 64u << 20;
  std::size_t nodes = 4194304;
  uint64_t totalBytes = uint64_t{8} << 30;
};

namespace volume_detail {

inline uint32_t Size32(std::size_t n) {
  if (n > UINT32_MAX) throw std::length_error("VSG1 section too large");
  return static_cast<uint32_t>(n);
}
inline void Tags(ValueEncoder& out, const VolumeMetadata& tags) {
  out.Put(Size32(tags.size()));
  for (const auto& item : tags) {
    out.Put(item.first);
    out.Put(item.second);
  }
}
inline VolumeMetadata Tags(ValueDecoder& in) {
  VolumeMetadata result;
  for (auto n = in.Count(8); n; --n) {
    auto key = in.Get<std::string>();
    if (!result.emplace(key, in.Get<std::string>()).second)
      throw std::runtime_error("duplicate VSG1 metadata");
  }
  return result;
}
inline void WriteTopology(ValueEncoder& out, const VolumeTopology3& layout) {
  out.Put(layout.blockSide);
  out.Put(layout.blockOrigin);
  out.Put(layout.spacing);
  out.Put(layout.transform.Data());
  Tags(out, layout.metadata);
  const auto& dag = layout.dag;
  out.Put(dag.GetLeafCount());
  out.Put(Size32(dag.NodeStorage().Capacity()));
  for (uint32_t i = 0; i < dag.NodeStorage().Capacity(); ++i)
    for (auto child : dag.LookupNode(NodeHandle::Internal(i))->Children()) out.Put(child.GetRaw());
  out.Put(dag.GetRoot().GetRaw());
}
inline NodeHandle Handle(ValueDecoder& in, uint32_t leaves, uint32_t internals) {
  const auto raw = in.Get<uint32_t>();
  if (raw == NodeHandle::INVALID_VAL) return {};
  if (raw & NodeHandle::LEAF_BIT) {
    const auto id = raw & ~NodeHandle::LEAF_BIT;
    if (id < leaves) return NodeHandle::Leaf(id);
  } else if (raw < internals)
    return NodeHandle::Internal(raw);
  throw std::runtime_error("invalid VSG1 reference");
}
inline std::shared_ptr<VolumeTopology3> ReadTopology(ValueDecoder& in, std::size_t& budget) {
  auto layout = std::make_shared<VolumeTopology3>();
  layout->blockSide = in.Get<uint32_t>();
  if (!ValidBlockSide3(layout->blockSide)) throw std::runtime_error("invalid VSG1 leaf side");
  layout->blockOrigin = in.Get<Coord3i>();
  layout->spacing = in.Get<double>();
  layout->transform = Affine3(in.Get<Affine3::Matrix>());
  layout->metadata = Tags(in);
  auto& dag = layout->dag;
  const auto leaves = in.Count(4);
  const auto nodes = in.Count(32);
  if (uint64_t(leaves) + nodes > budget || leaves >= NodeHandle::LEAF_BIT ||
      nodes >= NodeHandle::LEAF_BIT)
    throw std::length_error("VSG1 node limit");
  budget -= std::size_t(leaves) + nodes;
  for (uint32_t i = 0; i < leaves; ++i) dag.CreateLeaf();
  for (uint32_t i = 0; i < nodes; ++i) {
    Children children;
    for (auto& child : children) child = Handle(in, leaves, i);
    if (dag.BuildInternal(children) != NodeHandle::Internal(i))
      throw std::runtime_error("duplicate VSG1 node");
  }
  dag.SetRootDirect(Handle(in, leaves, nodes));
  Validate(*layout);
  return layout;
}

struct Location {
  uint64_t offset;
  uint32_t size, checksum;
};

inline VolumeBytes ReadAt(std::istream& in, uint64_t offset, uint32_t size) {
  VolumeBytes data(size);
  if (!in.seekg(static_cast<std::streamoff>(offset)) ||
      !in.read(reinterpret_cast<char*>(data.data()), size))
    throw std::runtime_error("truncated VSG1 file");
  return data;
}
inline Channel::Payload ReadPayload(std::istream& in, Location loc) {
  auto bytes = ReadAt(in, loc.offset, loc.size);
  if (Checksum(bytes) != loc.checksum) throw std::runtime_error("damaged VSG1 block");
  return std::make_shared<const VolumeBytes>(std::move(bytes));
}
inline void WriteBytes(std::ostream& out, const VolumeBytes& bytes) {
  if (!out.write(reinterpret_cast<const char*>(bytes.data()), Size32(bytes.size())))
    throw std::runtime_error("VSG1 write failure");
}

struct Archive {
  static void Write(std::ostream& out, const Volume3& volume) {
    WriteBytes(out, {'V', 'S', 'G', '1'});
    uint64_t offset = 4;
    ValueEncoder index;
    Tags(index, volume.metadata);
    index.Put(Size32(volume.topologies_.size()));
    for (const auto& entry : volume.topologies_) {
      index.Put(entry.first);
      WriteTopology(index, *entry.second);
    }
    index.Put(Size32(volume.fields_.size()));
    for (const auto& entry : volume.fields_) {
      const auto& field = *entry.second;
      index.Put(entry.first);
      index.Put(field.info.topology);
      index.Put(field.info.type);
      index.Put(field.info.version);
      Tags(index, field.info.metadata);
      index.Blob(field.background);
      for (auto id : field.ids) index.Put(id);
      index.Put(field.info.blockCount);
      for (uint32_t i = 0; i < field.info.blockCount; ++i) {
        const auto block = field.Read(i + 1);
        index.Put(offset);
        index.Put(Size32(block->size()));
        index.Put(Checksum(*block));
        WriteBytes(out, *block);
        offset += block->size();
      }
    }
    WriteBytes(out, index.bytes);
    ValueEncoder tail;
    tail.Put(Size32(index.bytes.size()));
    tail.Put(Checksum(index.bytes));
    WriteBytes(out, tail.bytes);
    WriteBytes(out, {'I', 'D', 'X', '1'});
  }

  static Volume3 Read(std::istream& in, VolumeLimits limits,
                      const std::shared_ptr<std::istream>& lazy = {}) {
    in.seekg(0, std::ios::end);
    const std::streamoff length = in.tellg();
    if (length < 16 || static_cast<uint64_t>(length) > limits.totalBytes ||
        ReadAt(in, 0, 4) != VolumeBytes{'V', 'S', 'G', '1'})
      throw std::runtime_error("invalid VSG1 size or signature");
    const auto tail = ReadAt(in, length - 12, 12);
    ValueDecoder footer(tail);
    const auto size = footer.Get<uint32_t>();
    const auto checksum = footer.Get<uint32_t>();
    if (size > limits.indexBytes || size > length - 16 ||
        footer.Get<std::array<uint8_t, 4>>() != std::array<uint8_t, 4>{'I', 'D', 'X', '1'})
      throw std::runtime_error("invalid VSG1 index footer");
    const uint64_t start = length - 12 - size;
    const auto bytes = ReadAt(in, start, size);
    if (Checksum(bytes) != checksum) throw std::runtime_error("damaged VSG1 index");
    ValueDecoder index(bytes);
    Volume3 result;
    result.metadata = Tags(index);
    std::map<std::string, bool> used;
    for (auto n = index.Count(140); n; --n) {
      const auto name = index.Get<std::string>();
      if (name.empty() || !used.emplace(name, false).second)
        throw std::runtime_error("empty or duplicate VSG1 topology");
      result.topologies_.emplace(name, ReadTopology(index, limits.nodes));
    }
    uint64_t next = 4;
    for (auto n = index.Count(28); n; --n) {
      const auto name = index.Get<std::string>();
      auto field = std::make_shared<Channel>();
      auto& info = field->info;
      info.topology = index.Get<std::string>();
      info.type = index.Get<std::string>();
      info.version = index.Get<uint32_t>();
      info.metadata = Tags(index);
      field->background = index.Blob();
      if (name.empty() || info.type.empty() || !used.count(info.topology) ||
          field->background.empty() || field->background.size() > limits.blockBytes ||
          !result.fields_.emplace(name, field).second)
        throw std::runtime_error("invalid VSG1 field");
      used[info.topology] = true;
      const auto leaves = result.Topology(info.topology).dag.GetLeafCount();
      if (leaves > index.Remaining() / 4) throw std::runtime_error("short VSG1 leaf map");
      field->ids.resize(leaves);
      for (auto& id : field->ids) id = index.Get<uint32_t>();
      info.blockCount = index.Count(16);
      if (info.blockCount > leaves) throw std::runtime_error("excess VSG1 blocks");
      std::vector<bool> referenced(info.blockCount);
      for (auto id : field->ids) {
        if (id > info.blockCount) throw std::runtime_error("invalid VSG1 payload reference");
        if (id) referenced[id - 1] = true;
      }
      if (std::find(referenced.begin(), referenced.end(), false) != referenced.end())
        throw std::runtime_error("unreferenced VSG1 payload");
      field->blockLimit = limits.blockBytes;
      std::vector<Location> locations;
      for (uint32_t i = 0; i < info.blockCount; ++i) {
        const Location loc{index.Get<uint64_t>(), index.Get<uint32_t>(), index.Get<uint32_t>()};
        if (loc.offset != next || !loc.size || loc.size > limits.blockBytes ||
            loc.size > start - next)
          throw std::runtime_error("invalid VSG1 block range");
        next += loc.size;
        if (lazy)
          locations.push_back(loc);
        else
          field->blocks.push_back(ReadPayload(in, loc));
      }
      if (lazy)
        field->fetch = [lazy, locations = std::move(locations)](uint32_t id) {
          return ReadPayload(*lazy, locations.at(id));
        };
    }
    index.Finish();
    for (const auto& entry : used)
      if (!entry.second) throw std::runtime_error("unused VSG1 topology");
    if (next != start) throw std::runtime_error("unexpected VSG1 payload bytes");
    return result;
  }
};
}  // namespace volume_detail

inline void WriteVolume(std::ostream& out, const Volume3& volume) {
  volume_detail::Archive::Write(out, volume);
}
inline Volume3 ReadVolume(std::istream& input, VolumeLimits limits = {}) {
  return volume_detail::Archive::Read(input, limits);
}
// The volume and its field views retain this seekable stream. Serialize reads.
inline Volume3 OpenVolume(std::shared_ptr<std::istream> input, VolumeLimits limits = {}) {
  if (!input) throw std::invalid_argument("missing VSG1 stream");
  return volume_detail::Archive::Read(*input, limits, input);
}

}  // namespace veng
