#include "sparse_check.hpp"
#include "voxengine/io/vsg1.h"
#include "voxengine/field/ops/mesh.h"
#include <sstream>

struct Sensor {
  int32_t code = 0;
  std::string unit;
  bool operator==(const Sensor& b) const { return code == b.code && unit == b.unit; }
};

template <>
struct veng::ValueCodec<Sensor> {
  static std::string Name() { return "example.sensor"; }
  static constexpr uint32_t Version = 3;
  static void Encode(veng::ValueEncoder& out, const Sensor& x) {
    out.Put(x.code);
    out.Put(x.unit);
  }
  static Sensor Decode(veng::ValueDecoder& in) { return {in.Get<int32_t>(), in.Get<std::string>()}; }
};

namespace {
using namespace veng;
void Joint() {
  Grid shape(1, 0.5), temperature(0, 0.5);
  SparseGrid3<Coord3f> velocity({}, 0.5);
  SparseGrid3<Sensor> sensor({}, 0.5);
  const P a{-8, 0, 0}, b{0, 0, 0}, c{8, 0, 0}, d{16, 0, 0};
  for (const auto p : {a, b, c, d}) {
    shape.Set(p, -1);
    temperature.Set(p, p == a || p == c ? 300.f : 800.f);
    velocity.Set(p, {1, 2, 3});
    sensor.Set(p, {42, "m/s"});
  }
  VolumeBuilder3 builder;
  builder.metadata["author"] = "test";
  builder.SetTopologyMetadata("shared", {{"units", "mm"}});
  builder.SetTransform("shared", Affine3({0, -2, 0, 7, 3, 0, 0, -1, 0, 0, 4, 2}));
  builder.AddGrid("shared", "distance", shape, {{"role", "levelset"}});
  builder.AddGrid("shared", "temperature", temperature);
  builder.AddGrid("shared", "velocity", velocity);
  builder.AddGrid("shared", "sensor", sensor);
  builder.AddGrid("other", "independent", shape);
  Reject<std::invalid_argument>([&] { builder.AddGrid("other", "distance", shape); });
  Reject<std::invalid_argument>([&] { builder.AddGrid("other", "bad", Grid{}); });
  Reject<std::invalid_argument>([] {
    Affine3 bad(Affine3::Matrix{});
    (void)bad;
  });
  auto volume = builder.Build();
  shape.Set(a, 0);
  std::stringstream stream;
  WriteVolume(stream, volume);
  auto copy = ReadVolume(stream);
  auto phi = copy.GetField<float>("distance");
  auto heat = copy.GetField<float>("temperature");
  const auto& layout = phi.Topology();
  const auto& dag = layout.dag;
  Check(&layout == &heat.Topology() && &layout != &copy.Topology("other"), "topology sharing");
  Check(dag.GetLeafCount() == 2 && dag.NodeStorage().Size() == 2, "joint interning");
  const auto root = dag.LookupNode(dag.GetRoot());
  Check(root->GetChild(0) == root->GetChild(4), "subtree sharing");
  Check(phi.Info().blockCount == 1 && heat.Info().blockCount == 2, "payload sharing");
  Check(copy.Topology("other").dag.GetLeafCount() == 1, "independent interning");
  Check(phi.Sample(a) == -1 && phi.Sample(d) == -1 && heat.Sample(a) == 300 && heat.Sample(b) == 800,
        "divergent temperature");
  Check(heat.ToGrid().Sample(c) == 300 && heat.ToGrid().Sample(d) == 800, "materialization");
  const auto mesh = ExtractSurface(phi);
  CheckClosedMesh(mesh);
  Check(mesh.vertices == ExtractSurface(phi.ToGrid()).vertices, "field surface");
  Check(copy.GetField<Coord3f>("velocity").Sample(c) == Coord3f{1, 2, 3}, "vector");
  Check(copy.GetField<Sensor>("sensor").ToGrid().Sample(b) == Sensor{42, "m/s"}, "custom type");
  Check(copy.metadata == builder.metadata && layout.metadata.at("units") == "mm" &&
            phi.Info().metadata.at("role") == "levelset",
        "tags");
  const Coord3d q{2, 4, 8};
  Check(layout.IndexToWorld(q) == Coord3d{3, 2, 18} && layout.WorldToIndex({3, 2, 18}) == q,
        "affine");
  Reject<std::invalid_argument>([&] { copy.GetField<int32_t>("sensor"); });
  std::stringstream again;
  WriteVolume(again, copy);
  Check(again.str() == stream.str(), "stable output");
}
void Native() {
  using Tree = NaryTree<Grid::Block>;
  Tree tree(EmptyTreeTopologyTag{});
  Grid::Block block;
  block.Fill(7);
  auto leaf = tree.CreateLeaf(block);
  auto h = leaf;
  for (int i = 0; i < 16; ++i) {
    std::array<NodeHandle, 8> children;
    children.fill(h);
    h = tree.BuildInternal(children);
  }
  tree.topology()->SetRootDirect(h);
  tree.CreateLeaf();  // unreachable
  NaryTree<LeafBlock<8, int32_t, 3>> labels(tree.topology());
  LeafBlock<8, int32_t, 3> ids;
  ids.Fill(41);
  labels.SetLeafBlock(leaf, ids);
  VolumeBuilder3 builder;
  builder.AddTree("native", "x", tree, 0.f);
  builder.AddTree("native", "label", labels, 0);
  std::stringstream stream;
  WriteVolume(stream, builder.Build());
  Check(stream.str().size() < 2048, "DAG expanded on disk");
  auto volume = ReadVolume(stream);
  const auto field = volume.GetField<float>("x");
  Check(field.Sample({524287, 0, 0}) == 7 && field.Sample({524288, 0, 0}) == 0, "native sampling");
  Check(volume.GetField<int32_t>("label").Sample({42, 82, 134}) == 41, "native shared field");
  auto restored = field.ToTree();
  auto restoredLabels = volume.GetField<int32_t>("label").ToTree(restored.topology());
  Check(restoredLabels.topology() == restored.topology() &&
            (*restoredLabels.GetLeafBlock(NodeHandle::Leaf(0)))[0] == 41,
        "shared native restore");
  Reject<std::invalid_argument>([&] { field.ToTree(std::make_shared<TreeTopology<8>>()); });
  Check(restored.GetDepth() == 16 && restored.topology()->GetLeafCount() == 1 &&
            restored.topology()->NodeStorage().Size() == 16,
        "native graph size");
  Check(restored.GetLeafBlock(NodeHandle::Leaf(0))->Data() == block.Data(), "native payload");
  Reject<std::length_error>([&] { field.ToGrid(5); });
}
void SparseUnion() {
  Grid left(-1), right(1);
  left.Set({INT32_MIN, -17, 0}, 7);
  right.Set({INT32_MAX, 0, 0}, 8);
  VolumeBuilder3 builder;
  builder.AddGrid("t", "a", left);
  builder.AddGrid("t", "b", right);
  builder.AddGrid("t", "empty", Grid(2));
  builder.AddGrid("empty", "also_empty", Grid(3));
  auto volume = builder.Build();
  auto a = volume.GetField<float>("a");
  Check(a.Sample({INT32_MIN, -17, 0}) == 7 && a.Sample({INT32_MAX, 0, 0}) == -1, "sparse union");
  Check(a.ToGrid().ActiveCount() == 1 && volume.GetField<float>("b").ToGrid().ActiveCount() == 1,
        "grid support");
  Check(volume.GetField<float>("empty").ToGrid().BlockCount() == 0 &&
            volume.GetField<float>("also_empty").Sample({}) == 3,
        "empty field");
}
}  // namespace
int main() {
  Joint();
  Native();
  SparseUnion();
}
