#include "demo.h"

namespace {
using namespace demo;

// The two tube banks mirror each other. Fold the top and bottom runs about z = 0.
double Tube(double x, double y, double z) {
  y = std::abs(y) - 12;
  z = std::abs(z);
  const auto straight = [&](double end, double height) {
    return std::hypot(std::max({-48 - x, 0., x - end}), z - height);
  };
  const auto bend = [](double u, double v) {
    // A half circle with its endpoints on u = 0.
    return std::hypot(std::min(0., u), std::hypot(std::max(0., u), v) - 12);
  };
  const double track =
      std::min({straight(72, 36), straight(48, 12), bend(-48 - x, z - 24), bend(x - 48, z)});
  const double radius = std::hypot(track, y);
  const double tube = std::max(radius - 4.8, x - 72);
  const double v = std::abs(z - 36);
  const double bolts = std::min(std::hypot(std::abs(y) - 7, v), std::hypot(y, v - 7));
  const double flange = std::max({std::hypot(y, v) - 10, std::abs(x - 66) - 2.2, 1.45 - bolts});
  return std::max(std::min(tube, flange), 2.4 - radius);
}

double Fin(double x, double y, double z) {
  y = std::abs(y);
  z = std::abs(z);
  const double edge = std::hypot(std::max(0., y - 18), std::max(0., z - 42)) - 6;
  const double plate = std::max({edge, std::abs(std::remainder(x - 4, 8.)) - 1.15, std::abs(x) - 46});
  const double vent = std::hypot(std::max(0., y - 15), std::min(z, std::abs(z - 24)));
  const double port = std::hypot(y - 12, std::abs(z - 24) - 12);
  return std::max({plate, 2.6 - vent, 3.4 - port});
}

veng::Volume3 Build() {
  Grid tubes(Outside), fins(Outside);
  for (int x = -68; x < 76; ++x)
    for (int y = -27; y < 27; ++y)
      for (int z = -51; z < 51; ++z) {
        const veng::Coord3i p{x, y, z};
        tubes.Set(p, Band(Tube(x + .5, y + .5, z + .5)));
        fins.Set(p, Band(Fin(x + .5, y + .5, z + .5)));
      }
  const auto assembly = veng::BooleanSdf(tubes, fins, veng::SparseBoolean::Union);
  veng::VolumeBuilder3 builder;
  builder.metadata["name"] = "Serpentine heat exchanger";
  builder.AddGrid("assembly", "surface", assembly);
  builder.AddGrid("assembly", "tubes", tubes);
  builder.AddGrid("assembly", "fins", fins);
  return builder.Build();
}

void Verify(const veng::Volume3& volume) {
  const auto all = volume.GetField<float>("surface");
  const auto tubes = volume.GetField<float>("tubes");
  const auto fins = volume.GetField<float>("fins");
  Require(&all.Topology() == &tubes.Topology() && &all.Topology() == &fins.Topology(),
          "expected a shared assembly topology");
  // Sample both centerlines along all straight runs and the six return bends.
  const auto open = [&](double x, int y, double z) {
    const veng::Coord3i p{int(std::floor(x)), y, int(std::floor(z))};
    Require(tubes.Sample(p) > 0 && all.Sample(p) > 0, "blocked tube");
  };
  for (int y : {-12, 12}) {
    for (int z : {-36, -12, 12, 36})
      for (int x = -48; x < (std::abs(z) == 36 ? 72 : 48); ++x) open(x, y, z);
    for (int i = 0; i <= 64; ++i) {
      const double angle = std::acos(-1.) * i / 64;
      const double x = 48 + 12 * std::sin(angle), z = 12 * std::cos(angle);
      open(x, y, z);
      open(-x, y, z + 24);
      open(-x, y, z - 24);
    }
  }
  Require(tubes.Sample({4, 15, 36}) < 0 && tubes.Sample({-60, 15, 24}) < 0, "missing tube wall");
  Require(fins.Sample({4, 0, 10}) < 0 && tubes.Sample({4, 0, 10}) > 0 && all.Sample({4, 0, 10}) < 0 &&
              all.Sample({4, 0, 0}) > 0,
          "fin or vent");
}
}  // namespace

int main(int argc, char** argv) {
  return demo::Run(argc, argv, "VoxEngine / Heat exchanger", Build, Verify,
                   {"tubes", "surface", "Union with fins"});
}
