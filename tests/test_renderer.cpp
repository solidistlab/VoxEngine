#include "../src/renderer/geometry.h"
#include "../src/renderer/vsg.h"
#include <voxengine/renderer/show.h>
#include <voxengine/io/sparse_grid.h>

#include <sstream>
#include <stdexcept>

namespace {
using namespace veng::renderer::detail;

void Check(bool value) {
  if (!value) throw std::runtime_error("Renderer geometry mismatch");
}

template <class T>
DisplayGrid RoundTrip(T outside, T inside, Selection selection) {
  veng::SparseGrid3<T> grid(outside, 0.5);
  grid.Set({-1, 0, 0}, inside);
  grid.Set({0, 0, 0}, inside);
  std::stringstream file;
  veng::WriteSparseGrid(file, grid);
  const auto volume = veng::ReadVolume(file);
  return ReadDisplayGrid(volume, volume.SingleFieldName(), selection);
}
}  // namespace

int main() {
  const auto iso = RoundTrip(2.f, -1.f, {Selection::Iso, 0.5});
  Check(iso.OutsideValue() == 1.5f && iso.Sample({0, 0, 0}) == -1.5f);
  Check(RoundTrip(6., 1., {Selection::Iso, 2}).Sample({0, 0, 0}) == -1);
  const auto mask = RoundTrip<uint8_t>(0, 1, {Selection::Mask});
  Check(mask.ActiveCount() == 2 && mask.Spacing() == 0.5);
  const auto labels = RoundTrip<int32_t>(16777216, 16777217, {Selection::Label, 16777217});
  Check(labels.Sample({0, 0, 0}) == -1 && labels.OutsideValue() == 1);
  const auto quads = Voxels(mask);
  Check(quads.size() == 40);  // Two adjacent voxels share a hidden face.
  for (const auto& vertex : quads) {
    Check(vertex.position[0] >= -0.75 && vertex.position[0] <= 0.25);
    Check(std::abs(vertex.position[1]) == 0.25 && std::abs(vertex.position[2]) == 0.25);
  }
  veng::SparseGrid3<uint8_t> painted;
  painted.Set({0, 0, 0}, 1);
  painted.Set({1, 0, 0}, 2);
  Colors colors;
  const auto palette = ParsePalette("FF0000 00ff00");
  const auto faces = LabelFaces(painted, palette, colors);
  Check(faces.size() == 40 && colors.size() == faces.size());
  Check(colors.front() == Color{255, 0, 0} && colors.back() == Color{0, 255, 0});
  for (const auto* invalid : {"", "000000 bad", "ff22xz", "0x1234"}) {
    try {
      ParsePalette(invalid);
      throw std::runtime_error("Accepted a malformed palette");
    } catch (const std::invalid_argument&) {
    }
  }
  try {
    LabelFaces(painted, ParsePalette("aaaaaa"), colors);
    throw std::runtime_error("Accepted an unmapped label");
  } catch (const std::invalid_argument&) {
  }
  try {
    LabelFaces(veng::SparseGrid3<uint8_t>(1), palette, colors);
    throw std::runtime_error("Accepted a solid label background");
  } catch (const std::invalid_argument&) {
  }
  try {
    veng::renderer::ShowLabels(veng::SparseGrid3<uint8_t, 4>{}, "FFFFFF");
    throw std::runtime_error("Accepted an empty label grid");
  } catch (const std::invalid_argument&) {
  }
  auto edited = painted;
  edited.Set({0, 0, 0}, 0);
  edited.Set({1, 0, 0}, 1);
  edited.Set({-1, 0, 0}, 2);
  const auto delta = Changes(painted, edited);
  Check(delta.ActiveCount() == 3 && delta.Sample({0, 0, 0}) == 1 && delta.Sample({-1, 0, 0}) == 2 &&
        delta.Sample({1, 0, 0}) == 3);
  Check(Changes(Occupancy(mask), Occupancy(iso)).ActiveCount() == 0);
  try {
    Changes(painted, Labels(0, 2));
    throw std::runtime_error("Compared incompatible spacings");
  } catch (const std::invalid_argument&) {
  }
  try {
    veng::renderer::Compare(veng::SparseGrid3<float, 4>(1, 2), mask);
    throw std::runtime_error("Accepted different scalar spacings");
  } catch (const std::invalid_argument&) {
  }
  try {
    veng::renderer::CompareLabels(veng::SparseGrid3<uint8_t, 4>(0, 2), painted, "ff0000 00ff00");
    throw std::runtime_error("Accepted different label spacings");
  } catch (const std::invalid_argument&) {
  }
  for (double fps : {0., -1.}) {
    veng::renderer::LiveView live;
    live.framesPerSecond = fps;
    live.update = [] { return true; };
    try {
      veng::renderer::ShowLiveLabels(painted, "ff0000 00ff00", live);
      throw std::runtime_error("Accepted an invalid live view frame rate");
    } catch (const std::invalid_argument&) {
    }
  }
  const auto tri = Surface({{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}, {{0, 1, 2}}});
  Check(tri.size() == 3 && tri[2].normal == Point{0, 0, 1});
  veng::VolumeBuilder3 builder;
  builder.AddReblockedGrid("main", "surface", iso, 4);
  builder.AddReblockedGrid("main", "mask", mask, 4);
  builder.SetTransform("main", veng::Affine3({2, 0, 0, 1, 0, 3, 0, 2, 0, 0, 4, 3}));
  auto file = std::make_shared<std::stringstream>();
  veng::WriteVolume(*file, builder.Build());
  const auto volume = veng::OpenVolume(file);
  auto display = ReadDisplayGrid(volume, "surface", {Selection::Iso, 0});
  Check(display.Sample({-1, 0, 0}) == -1.5f && display.Spacing() == 0.5);
  veng::SparseGrid3<int32_t, 16> large;
  large.Set({-17, 0, 0}, 3);
  std::stringstream labelsFile;
  veng::WriteSparseGrid(labelsFile, large);
  const auto labelsVolume = veng::ReadVolume(labelsFile);
  Check(ReadDisplayGrid(labelsVolume, labelsVolume.SingleFieldName(), {Selection::Label, 3})
            .Sample({-17, 0, 0}) == -1);
  CheckAlignment(volume.Topology("main"), volume.Topology("main"));
  try {
    CheckAlignment(volume.Topology("main"),
                   labelsVolume.Topology(labelsVolume.Info(labelsVolume.SingleFieldName()).topology));
    throw std::runtime_error("Compared incompatible layouts");
  } catch (const std::invalid_argument&) {
  }
  auto world = tri;
  ToWorld(world, volume.Topology("main").transform);
  Check(world[1].position == Point{3, 2, 3} && world[1].normal == Point{0, 0, 0.25});
  try {
    RoundTrip(0.f, 1.f, {Selection::Iso, 0});
    throw std::runtime_error("Accepted a solid background");
  } catch (const std::invalid_argument&) {
  }
  try {
    veng::renderer::Show(veng::TriangleMesh3{});
    throw std::runtime_error("Accepted an empty mesh");
  } catch (const std::invalid_argument&) {
  }
}
