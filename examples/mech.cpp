#include "demo.h"
#include "voxel_parts.h"

#include <algorithm>
#include <array>

namespace {
using namespace parts;
enum Paint : uint8_t { Carbon = 1, Steel, Piston, Orange, Amber, Ivory, Glass, Cyan };
constexpr auto Palette = "192736 40576B 97B3C2 E96523 FFB437 FFEAC0 103B51 51F4EB";

// The knees sit above the hull. Splay the front and rear legs away from the middle pair.
void Leg(Layer& frame, Layer& panels, double side, double row) {
  const Point hip{side * 21, row * 25, 34};
  const Point knee{side * (row == 0 ? 54 : 46), row * 41, 46};
  const Point foot{side * (row == 0 ? 73 : 61), row * 57, 7};
  frame.Cylinder(Steel, hip, knee, 5);
  frame.Cylinder(Carbon, knee, foot, 4);
  for (double dy : {-5., 5.}) {
    frame.Cylinder(Piston, {knee[0], knee[1] + dy, 45}, {foot[0], foot[1] + dy, 7}, 1.5);
  }
  frame.Ellipsoid(Steel, foot, {6, 6, 6});
  frame.Box(Carbon, foot[0], foot[1], 3, 18, 16, 6, 4);
  panels.Box(Amber, foot[0], foot[1], 6, 16, 14, 2, 4);
  panels.Loft(Orange, {19, .3 * knee[0] + .7 * foot[0], .3 * knee[1] + .7 * foot[1], 10, 15},
              {42, knee[0] + side * 2, knee[1] + row * 2, 16, 18}, 3);
  for (Point joint : {hip, knee}) {
    auto axle = [&](Paint color, double length, double radius) {
      frame.Cylinder(color, {joint[0], joint[1] - length, joint[2]},
                     {joint[0], joint[1] + length, joint[2]}, radius);
    };
    axle(Carbon, 10, 8);
    axle(Piston, 11, 5);
    axle(Steel, 12, 3);
  }
  panels.Cylinder(Amber, hip, knee, 7);
}

veng::Volume3 Build() {
  Layer frame, panels, sensors;
  frame.Box(Steel, 0, 0, 32, 38, 72, 15, 7);
  for (double x : {-12., 12.}) {
    frame.Cylinder(Carbon, {x, -29, 41}, {x, 29, 41}, 6);
    for (int y = -24; y <= 24; y += 8) frame.Cylinder(Piston, {x, y - 1., 41}, {x, y + 1., 41}, 7);
  }
  for (double side : {-1., 1.})
    for (double row : {-1., 0., 1.}) Leg(frame, panels, side, row);

  panels.Loft(Orange, {29, 0, 0, 44, 74}, {45, 0, 0, 50, 82}, 8);
  panels.Loft(Amber, {45, 0, 0, 50, 82}, {53, 0, 2, 38, 66}, 8);
  for (int y = 14; y <= 28; y += 3) panels.Box(Carbon, 0, y, 53, 24, 1, 1);
  for (double x : {-15., 15.}) panels.Box(Ivory, x, 0, 53, 2, 50, 1);
  sensors.Box(Glass, 0, -40, 41, 32, 6, 9, 2);
  for (double x : {-10., 0., 10.}) sensors.Cylinder(Cyan, {x, -43, 41}, {x, -44, 41}, 2);
  sensors.Cylinder(Steel, {0, -10, 53}, {0, -10, 60}, 6);
  sensors.Cylinder(Carbon, {0, -10, 60}, {0, -10, 69}, 13);
  sensors.Cylinder(Cyan, {0, -10, 63}, {0, -10, 66}, 14);
  sensors.Cylinder(Ivory, {0, -10, 69}, {0, -10, 71}, 14);

  const auto paint = [](uint8_t base, uint8_t top) { return top ? top : base; };
  const auto shell = veng::CombineSparse(panels.grid, sensors.grid, paint);
  const auto surface = veng::CombineSparse(frame.grid, shell, paint);
  auto cutaway = surface;
  shell.ForEachActive([&](veng::Coord3i p, uint8_t) {
    if (p[0] > 0) cutaway.Set(p, frame.grid.Sample(p));
  });

  veng::VolumeBuilder3 builder;
  builder.metadata["name"] = "Inspection crawler";
  builder.metadata["palette.rgb8"] = Palette;
  builder.AddGrid("crawler", "surface", surface);
  builder.AddGrid("crawler", "cutaway", cutaway);
  builder.AddGrid("crawler", "frame", frame.grid);
  builder.AddGrid("crawler", "panels", panels.grid);
  builder.AddGrid("crawler", "sensors", sensors.grid);
  return builder.Build();
}

void Verify(const veng::Volume3& volume) {
  using demo::Require;
  const auto surface = volume.GetField<uint8_t>("surface");
  const auto cut = volume.GetField<uint8_t>("cutaway");
  const auto frame = volume.GetField<uint8_t>("frame");
  const auto panels = volume.GetField<uint8_t>("panels");
  const auto sensors = volume.GetField<uint8_t>("sensors");
  const auto& topology = surface.Topology();
  Require(&topology == &frame.Topology() && &topology == &panels.Topology() &&
              &topology == &sensors.Topology() && &topology == &cut.Topology(),
          "expected shared topology");
  Require(volume.metadata.at("palette.rgb8") == Palette && surface.Sample({20, -88, 82}) == Cyan &&
              cut.Sample({20, -88, 82}) == 0 && cut.Sample({-20, -88, 82}) == Cyan &&
              surface.Sample({24, 0, 82}) == Orange && cut.Sample({24, 0, 82}) == Piston,
          "cutaway or palette mismatch");

  std::array<bool, Cyan + 1> seen{};
  for (uint32_t i = 0; i < topology.dag.GetLeafCount(); ++i) {
    const auto m = surface.ReadBlock(surface.BlockId(i));
    const auto f = frame.ReadBlock(frame.BlockId(i));
    const auto p = panels.ReadBlock(panels.BlockId(i));
    const auto s = sensors.ReadBlock(sensors.BlockId(i));
    for (size_t k = 0; k < m.Data().size(); ++k) {
      const auto label = s.Data()[k] ? s.Data()[k] : (p.Data()[k] ? p.Data()[k] : f.Data()[k]);
      Require(m.Data()[k] == label && std::max({s.Data()[k], p.Data()[k], f.Data()[k]}) <= Cyan,
              "layer mismatch");
      seen[label] = true;
    }
  }
  Require(std::all_of(seen.begin() + 1, seen.end(), [](bool used) { return used; }), "missing paint");
}
}  // namespace

int main(int argc, char** argv) {
  return demo::Run(argc, argv, "VoxEngine / Inspection crawler", Build, Verify,
                   {"surface", "cutaway", "Expose frame"});
}
