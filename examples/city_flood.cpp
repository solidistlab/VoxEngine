#include "simulation.h"
#include "city_model.h"
#include <voxengine/solver/shallow_water.h>

namespace {
using namespace lab;
struct Flood : Experiment {
  static constexpr int lot = metropolis::Lot, bank = lot;
  Grid g{6 * lot, bank + 4 * lot, 1};
  std::vector<veng::WaterColumn> water = std::vector<veng::WaterColumn>(g.count);
  std::vector<unsigned char> solid = std::vector<unsigned char>(g.count);
  std::vector<unsigned char> terrain = solid;
  veng::ShallowWater2 solver;
  double initial = 0, drift = 0, depth = 0, velocity = 0, dt = 0;
  int wetted = 0, land = 0;
  // Central district (0,0) in Metropolis. Keep the actual voxel footprint.
  static metropolis::Parcel Lot(int x, int y) {
    return metropolis::DistrictLot(metropolis::Core, 64, x / lot * lot, (y - bank) / lot * lot);
  }
  Flood()
      : Experiment("CITY FLOOD", "MUSCL RK2", "TOGGLE GATE", {{95, 78, 7}, 220, -18, 54}, 1050, 5) {
    for (int i = 0; i < g.count; ++i) {
      const int x = i % g.nx, y = i / g.nx;
      if (y < bank) {
        water[i].depth = 3;
        initial += 3;
      } else {
        const auto parcel = Lot(x, y);
        terrain[i] = parcel(x % lot, y % lot, 6);
        solid[i] = parcel.height && parcel(x % lot, y % lot, 7) != metropolis::Air;
        land += !solid[i];
      }
    }
    depth = 3;
  }
  bool Open() const { return step >= 12 && !alt; }
  bool Wall(int i, int j) const {
    if (solid[i] || solid[j]) return true;
    if (i / g.nx != bank - 1 || j / g.nx != bank) return false;
    const int x = i % g.nx;
    return !Open() || x < 88 || x >= 136;
  }
  void Step() {
    dt = solver.Advance(g, water, 9.81, .06, [this](int i, int j) { return Wall(i, j); });
    time += dt;
    double mass = 0;
    depth = velocity = 0;
    wetted = 0;
    for (int i = 0; i < g.count; ++i) {
      const auto u = water[i];
      mass += u.depth;
      depth = std::max(depth, u.depth);
      if (u.depth > .01) {
        velocity = std::max(velocity, std::hypot(u.qx, u.qy) / u.depth);
        if (i >= bank * g.nx) ++wetted;
      }
    }
    drift = std::abs(mass - initial) / initial;
    if ((step + 1) % batch == 0) Record(history, 100. * wetted / land);
  }
  void Draw() const {
    Floor(g.nx, g.ny, -.05);
    glBegin(GL_QUADS);
    for (int i = 0; i < g.count; ++i) {
      const double x = i % g.nx, y = i / g.nx, d = water[i].depth;
      const auto m = terrain[i];
      P paint = m == metropolis::Grass    ? P{.22, .44, .32}
                : m == metropolis::Road   ? P{.12, .18, .23}
                : m == metropolis::Stripe ? P{.81, .65, .36}
                                          : P{.36, .41, .43};
      if (d > .01) paint = Mix({.14, .94, .89}, {.045, .27, .78}, std::sqrt(d * .39));
      Color(paint);
      const double z = 1.45 * d;
      Vertex({x - .5, y - .5, z});
      Vertex({x + .5, y - .5, z});
      Vertex({x + .5, y + .5, z});
      Vertex({x - .5, y + .5, z});
    }
    glEnd();
    for (int row = bank; row < g.ny; row += lot)
      for (int col = 0; col < g.nx; col += lot) {
        const auto p = Lot(col, row);
        const double x = col + 16, y = row + 16;
        if (!p.height) {
          if (p.style == 0)
            for (double u : {-7., 7.})
              for (double v : {-7., 7.})
                Box({x + u - 2, y + v - 2, .2}, {x + u + 2, y + v + 2, 5.3}, {.24, .58, .37});
          continue;
        }
        Box({x - 12.5, y - 12.5, 0}, {x + 12.5, y + 12.5, 2.2}, {.6, .63, .64});
        const double h = p.height * .22, w = 8 + p.seed % 4, d = 8 + p.seed / 4 % 4;
        for (double z = 2.2; z < h; z += 2.4) {
          const double k = 1 - (p.style == 2 || p.style == 4 ? .3 * z / h : 0.);
          Box({x - w * k, y - d * k, z}, {x + w * k, y + d * k, z + 2.2}, {.39, .52, .63});
          Box({x - w * k, y - d * k, z + 2.2}, {x + w * k, y + d * k, z + 2.4}, {.89, .85, .72});
        }
      }
    const P wall{.96, .39, .13};
    Box({-.5, bank - 1., 0}, {87.5, bank, 6}, wall);
    Box({135.5, bank - 1., 0}, {191.5, bank, 6}, wall);
    if (!Open()) Box({87.5, bank - 1., 0}, {135.5, bank, 6}, {1, .78, .29});
    Color({.89, 1., 1.});
    glBegin(GL_LINES);
    for (int y = 2; y < g.ny; y += 5)
      for (int x = 2; x < g.nx; x += 5) {
        const auto u = water[g.Index(x, y)];
        if (u.depth < .025) continue;
        const double s = .8 / u.depth, z = 1.45 * u.depth + .16;
        Vertex({double(x), double(y), z});
        Vertex({x + s * u.qx, y + s * u.qy, z});
      }
    glEnd();
  }
  void Info() const {
    Panel::Row(192, "WET STREETS", Display(100. * wetted / land, 2) + "%", Panel::Accent);
    Panel::Row(222, "MAX DEPTH", Display(depth, 3));
    Panel::Row(252, "MAX SPEED", Display(velocity, 3));
    Panel::Row(282, "MASS ERROR", Display(drift, 1, true));
    Panel::Row(312, "DT", Display(dt, 4));
    Panel::Row(342, "GRID", "192 X 160");
    Plot("FLOODED LAND / %", 100., Open() ? "BREACH" : "CLOSED");
  }
  void Check() {
    // Hold the levee closed beyond the programmed opening time.
    alt = true;
    Advance(*this, 20);
    Require(wetted == 0 && velocity == 0 && drift == 0, "closed gate leakage");
    alt = false;
    // Restart from the same initial state to test the full default sequence.
    step = 0;
    time = 0;
    history.clear();
    double worst = 0;
    while (step < end) {
      Advance(*this, 1);
      worst = std::max(drift, worst);
      for (int i = 0; i < g.count; ++i) {
        const auto q = water[i];
        Require(
            q.depth >= 0 && (!solid[i] || q.depth == 0) && std::isfinite(q.qx) && std::isfinite(q.qy),
            "wall or dry bed");
      }
    }
    std::cout << "wet cells " << wetted << "/" << land << " mass drift " << worst << " peak speed "
              << velocity << std::endl;
    Require(worst < 1.e-10 && wetted > land / 4, "breach or volume budget");
  }
};
}  // namespace
int main(int argc, char** argv) {
  return lab::Run<Flood>(argc, argv);
}
