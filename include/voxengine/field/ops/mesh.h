#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

#include "voxengine/core/block_layout.h"
#include "voxengine/field/ops/sparse.h"
#include "voxengine/geom/triangle_mesh.h"

namespace veng {

// Six conforming tetrahedra per cube, with shared vertices across block boundaries.
template<class Grid>
TriangleMesh3 ExtractSurface(const Grid& field, double iso = 0) {
  using namespace mesh_detail;
  using Layout = BlockLayout3<Grid::Side>;
  if (!std::isfinite(iso) || !(field.OutsideValue() > iso))
    throw std::invalid_argument("expected exterior above isovalue");
  TriangleMesh3 mesh;
  std::set<Coord3i> keys;
  field.ForEachBlock([&](Coord3i key, const auto&) {
    for (int i = 0; i < 8; ++i)
      keys.insert({ShiftGridKey(key[0],-i/4), ShiftGridKey(key[1],-(i/2%2)), ShiftGridKey(key[2],-(i%2))});
  });
  std::map<std::pair<Coord3i, Coord3i>, uint32_t> edges;
  constexpr int tets[6][4] = {{0,1,3,7}, {0,3,2,7}, {0,2,6,7},
                              {0,6,4,7}, {0,4,5,7}, {0,5,1,7}};
  auto storage = std::make_unique<typename Grid::Halo>();
  auto& halo = *storage;
  for (const auto& key : keys) {
    field.ReadHalo(key, halo);
    const auto origin = Grid::Origin(key);
    for (int cell = 0; cell < Layout::Cells; ++cell) {
      const int x = cell / Layout::Plane, y = cell / Layout::Side % Layout::Side, z = cell % Layout::Side;
      const int base = Layout::HaloOffset(x,y,z);
      std::array<double, 8> values{};
      unsigned inside = 0;
      for (int i = 0; i < 8; ++i) {
        values[i] = halo[base + Layout::Slice*(i/4) + Layout::Pitch*(i/2%2) + i%2] - iso;
        inside += values[i] < 0;
      }
      if (!inside || inside == 8) continue;
      std::array<Coord3i, 8> p{};
      for (int i = 0; i < 8; ++i)
        p[i] = {detail::LatticeIndex(double(origin[0]) + x + i/4),
                detail::LatticeIndex(double(origin[1]) + y + i/2%2),
                detail::LatticeIndex(double(origin[2]) + z + i%2)};
      const auto edge = [&](int a, int b) {
        auto pair = std::make_pair(p[a], p[b]);
        if (values[b] == 0) pair.first = pair.second;
        if (pair.second < pair.first) std::swap(pair.first, pair.second);
        const auto existing = edges.find(pair);
        if (existing != edges.end()) return existing->second;
        if (mesh.vertices.size() >= (std::numeric_limits<uint32_t>::max)())
          throw std::length_error("too many surface vertices");
        const auto index = static_cast<uint32_t>(mesh.vertices.size());
        const double t = -values[a] / (values[b] - values[a]);
        Coord3d point{};
        for (int d = 0; d < 3; ++d)
          point[d] = (p[a][d] + t * (p[b][d] - p[a][d])) * field.Spacing();
        mesh.vertices.push_back(point);
        edges.emplace(pair, index);
        return index;
      };
      for (const auto& tet : tets) {
        int in[4]{}, out[4]{}, ni = 0, no = 0;
        for (int i : tet) {
          if (values[i] < 0) in[ni++] = i;
          else out[no++] = i;
        }
        if (!ni || !no) continue;
        const auto emit = [&](uint32_t i, uint32_t j, uint32_t k) {
          if (i == j || j == k || k == i) return;
          const auto& v = mesh.vertices;
          const auto normal = Cross(Sub(v[j],v[i]), Sub(v[k],v[i]));
          Coord3d outward{};
          for (int d = 0; d < 3; ++d) outward[d] = p[out[0]][d] - p[in[0]][d];
          if (Dot(normal, outward) < 0) std::swap(j,k);
          mesh.faces.push_back({i,j,k});
        };
        const auto a = edge(in[0],out[0]);
        if (ni == 1) {
          const auto b = edge(in[0],out[1]);
          emit(a,b,edge(in[0],out[2]));
        } else if (no == 1) {
          const auto b = edge(in[1],out[0]);
          emit(a,b,edge(in[2],out[0]));
        } else {
          const auto b = edge(in[0],out[1]);
          const auto c = edge(in[1],out[1]);
          emit(a,b,c);
          emit(a,c,edge(in[1],out[0]));
        }
      }
    }
  }
  return mesh;
}

namespace mesh_detail {
// The half-open edge rule assigns a shared projected boundary to one triangle.
inline double EdgeXY(Coord3d a, Coord3d b, double x, double y) {
  if (b < a) return -EdgeXY(b, a, x, y);
  return (b[0]-a[0])*(y-a[1]) - (b[1]-a[1])*(x-a[0]);
}
inline bool Includes(double w, Coord3d a, Coord3d b) {
  return w > 0 || (w == 0 && (b[1] > a[1] || (b[1] == a[1] && b[0] < a[0])));
}
}  // namespace mesh_detail

// Exact triangle distances within the band. Fill the interior by even/odd Z crossings.
template<class Grid>
Grid MeshToSdf(const TriangleMesh3& mesh, double spacing, double band,
               std::size_t maxVisits = 256u * 1024u * 1024u) {
  using namespace mesh_detail;
  using T = typename Grid::Value;
  static_assert(std::is_floating_point_v<T>);
  CheckClosedMesh(mesh);
  if (!(band > 0 && band <= (std::numeric_limits<T>::max)()))
    throw std::invalid_argument("invalid distance band");
  Grid grid(static_cast<T>(band), spacing);
  if (!(grid.OutsideValue() > 0)) throw std::invalid_argument("band too small");
  std::map<std::array<int32_t, 2>, std::vector<double>> rays;
  for (const auto& f : mesh.faces) {
    auto a = mesh.vertices[f[0]], b = mesh.vertices[f[1]], c = mesh.vertices[f[2]];
    Coord3i lo{}, hi{};
    const auto bounds = [&](int d, double pad) {
      lo[d] = detail::LatticeIndex(std::ceil(((std::min)({a[d],b[d],c[d]}) - pad) / spacing));
      hi[d] = detail::LatticeIndex(std::floor(((std::max)({a[d],b[d],c[d]}) + pad) / spacing));
    };
    for (int d = 0; d < 3; ++d) bounds(d, band);
    detail::VisitBox3(lo, hi, maxVisits, [&](Coord3i p) {
      const Coord3d q{p[0]*spacing, p[1]*spacing, p[2]*spacing};
      const double dist = TriangleDistance(q,a,b,c);
      if (dist < grid.Sample(p)) grid.Set(p, static_cast<T>(dist));
    });
    double area = EdgeXY(a,b,c[0],c[1]);
    if (area == 0) continue;
    if (area < 0) { std::swap(b,c); area = -area; }
    bounds(0, 0);
    bounds(1, 0);
    lo[2] = hi[2] = 0;
    detail::VisitBox3(lo, hi, maxVisits, [&](Coord3i p) {
      const double x = p[0]*spacing, y = p[1]*spacing;
      const auto u = EdgeXY(b,c,x,y), v = EdgeXY(c,a,x,y), w = EdgeXY(a,b,x,y);
      if (Includes(u,b,c) && Includes(v,c,a) && Includes(w,a,b))
        rays[{p[0],p[1]}].push_back((u*a[2]+v*b[2]+w*c[2]) / area);
    });
  }
  for (auto& ray : rays) {
    auto& z = ray.second;
    if (z.size() % 2) throw std::domain_error("unpaired surface crossing");
    std::sort(z.begin(), z.end());
    const auto x = ray.first[0], y = ray.first[1];
    for (std::size_t i = 0; i < z.size(); i += 2) {
      const auto begin = detail::LatticeIndex(std::ceil(z[i] / spacing));
      const auto end = detail::LatticeIndex(std::ceil(z[i+1] / spacing));
      for (int32_t k = begin; k < end; ++k) {
        if (!maxVisits) throw std::length_error("grid work limit exceeded");
        --maxVisits;
        const Coord3i p{x,y,k};
        grid.Set(p, -grid.Sample(p));
      }
    }
  }
  return grid;
}

}  // namespace veng
