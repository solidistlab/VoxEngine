#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>
#include "voxengine/geom/marching_cubes.h"
#include "voxengine/geom/polygon2.h"
#include "voxengine/geom/signed_distance2.h"
#include "voxengine/math/weighted_eikonal.h"

namespace {
void Check(bool condition) {
  if (!condition)
    throw std::runtime_error("contour geometry check failed");
}

void Distance() {
  const auto step = [](int x, int) { return x >= 0 ? 1.0f : 0.0f; };
  Check(veng::InitialSignedDistance2(step, -1, 0, 0.5f, 9) == 0.5f);
  Check(veng::InitialSignedDistance2(step, 0, 0, 0.5f, 9, {2, 1}) == -0.25f);
  Check(veng::InitialSignedDistance2(step, 0, 0, 0.75f, 9) == -0.25f);
  Check(veng::InitialSignedDistance2(step, 4, 0, 0.5f, 9) == -9);
  Check(veng::SquareContourCase(5, 0.5f, 0.5f) == 5);
  Check(veng::SquareContourCase(5, 0.4f, 0.5f) == 16);
  Check(veng::SquareContourCase(10, 0.4f, 0.5f) == 17);
  Check(veng::PointSegmentDistance2(3, 4, {{0, 0}, {0, 0}}, {1, 1}) == 5);
  Check(veng::SolveWeightedEikonal2({1, 4}, {2, 1}) == 1.5f);
  Check(veng::SolveWeightedEikonal2({4, 1}, {1, 2}) == 1.5f);
  Check(std::abs(veng::SolveWeightedEikonal2({0, 0}, {2, 1}) - 1.0 / std::sqrt(5.0)) < 1e-7);
}

void Polygon() {
  const std::vector<std::array<double, 2>> square{{0, 0}, {2, 0}, {2, 2}, {0, 2}};
  Check(veng::PointInPolygon(square, 0, 0));
  Check(!veng::PointInPolygon(square, 2, 1));
  Check(!veng::PointInPolygon({}, 0, 0));
  Check(veng::SegmentIntersectsBoxInterior({-1, 1}, {3, 1}, 0, 0, 2, 2));
  Check(!veng::SegmentIntersectsBoxInterior({-1, 2}, {3, 2}, 0, 0, 2, 2));
  Check(!veng::SegmentIntersectsBoxInterior({-1, 1}, {1, -1}, 0, 0, 2, 2));
  Check(veng::PolygonBoxIntersectionArea(square, -1, 1, 1.5, 5) == 1.5);
  Check(veng::PolygonBoxIntersectionArea(square, 2, 0, 4, 2) == 0);
}

void Normals() {
  const std::array<float, 45> triangles{0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0};
  const auto area = veng::MeanTriangleAreaVector(triangles, 2);
  Check(area.first[2] == 0.5f && area.mean[2] == 0);
  Check(veng::MeanTriangleAreaVector(triangles, 0).first[2] == 0);
}
}  // namespace

int main() {
  Distance();
  Polygon();
  Normals();
}
