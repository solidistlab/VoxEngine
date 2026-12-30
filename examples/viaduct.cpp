#include "demo.h"

namespace {
using namespace demo;

// Fold the row around the nearest opening, with solid piers at both ends.
double Opening(double x, double z, double span, double radius, double spring) {
  const double u = std::abs(std::remainder(std::clamp(x, 0., 192.) - span / 2, span));
  return std::hypot(u, std::max(0., z - spring)) - radius;
}

double Arcade(double x, double y, double z, double span, double radius, double depth, double base,
              double spring, double top) {
  const double arch = Opening(x, z, span, radius, spring);
  const double bounds = std::max({base - z, z - top, std::abs(x - 96) - 102});
  const double wall = std::max(bounds, y - depth);
  // Projecting masonry around each opening and capitals on the piers.
  const double ring = std::max({bounds, y - depth - 1.8, -arch, arch - 2.8, spring - z});
  const double capital =
      std::max({bounds, y - depth - 2.3, -Opening(x, spring, span, radius, spring) - 1.6,
                std::abs(z - spring) - 1.6});
  return std::min({wall, ring, capital});
}

double Masonry(double x, double y, double z) {
  y = std::abs(y);
  const auto slab = [&](double height, double thickness, double width) {
    return std::max({std::abs(z - height) - thickness, y - width, std::abs(x - 96) - 104});
  };
  const double pier = std::max(std::abs(std::remainder(x, 48.)), std::abs(x - 96) - 105);
  const double foot = std::max({pier - 9, y - 13, std::abs(z - 2) - 2});
  const double buttress = std::max({pier - 6.6 + z * 0.068, y - 11 + z * 0.12, 3 - z, z - 25});
  const double lower = Arcade(x, y, z, 48, 18, 7, 3, 25, 49);
  const double upper = Arcade(x, y, z, 24, 8.7, 5, 51, 67, 81);
  const double parapet = std::max(slab(87, 4, 7), 4 - y);
  const double coping = std::max(slab(92, 1.2, 8), 3.2 - y);
  return std::min({foot, buttress, lower, upper, slab(50, 2, 10), slab(82, 2, 8.7), parapet, coping});
}

veng::Volume3 Build() {
  Grid blank(Outside), openings(Outside);
  for (int x = -12; x < 204; ++x)
    for (int y = -16; y < 16; ++y)
      for (int z = -3; z < 96; ++z) {
        const double u = x + .5, v = z + .5;
        blank.Set({x, y, z}, Band(Masonry(u, y + .5, v)));
        const auto lower = Opening(u, v, 48, 18, 25);
        const auto upper = std::max(Opening(u, v, 24, 8.7, 67), 52. - v);
        openings.Set({x, y, z}, Band(std::min(lower, upper)));
      }
  const auto grid = veng::BooleanSdf(blank, openings, veng::SparseBoolean::Difference);
  veng::VolumeBuilder3 builder;
  builder.metadata["name"] = "Two-tier viaduct";
  builder.AddGrid("masonry", "blank", blank);
  builder.AddGrid("masonry", "surface", grid);
  return builder.Build();
}

void Verify(const veng::Volume3& volume) {
  const auto field = volume.GetField<float>("surface");
  const auto blank = volume.GetField<float>("blank");
  for (int x = 24; x < 192; x += 48)
    Require(blank.Sample({x, 0, 20}) < 0 && field.Sample({x, 0, 20}) > 0, "lower opening");
  for (int x = 12; x < 192; x += 24)
    Require(blank.Sample({x, 0, 62}) < 0 && field.Sample({x, 0, 62}) > 0, "upper opening");
  Require(field.Sample({48, 0, 20}) < 0, "lower pier");
  Require(field.Sample({24, 0, 62}) < 0, "upper pier");
  Require(field.Sample({48, 0, 87}) > 0 && field.Sample({48, 5, 87}) < 0, "parapets");
  const auto& t = field.Topology();
  const auto a = t.Find(Grid::Key({48, 0, 20}));
  Require(a.IsLeaf() && a == t.Find(Grid::Key({96, 0, 20})), "repeated piers did not share a leaf");
}
}  // namespace

int main(int argc, char** argv) {
  return demo::Run(argc, argv, "VoxEngine / Viaduct", Build, Verify,
                   {"blank", "surface", "Subtract arches"});
}
