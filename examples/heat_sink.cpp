#include "live_view.h"

#include <voxengine/field/adapt/sparse_grid.h>
#include <voxengine/renderer/show.h>
#include <voxengine/solver/multigrid.h>
#include <voxengine/solver/pcg.h>

#include <array>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <utility>

namespace {
using namespace demo;
constexpr int Nx = 64, Ny = 40, Nz = 24;
constexpr double Dt = .25, Diffusivity = 16, Air = .02, Contact = 20;
constexpr double Ambient = 20, Hot = 100;
constexpr double Tolerance = 1e-7;
enum class Power { Auto, Off, Left, Right };

bool Metal(int x, int y, int z) {
  const int u = std::min(x, Nx - 1 - x), v = std::min(y, Ny - 1 - y);
  if (u + v < 3 || (u - 4) * (u - 4) + (v - 4) * (v - 4) <= 4) return false;
  if (z < 4) return true;
  if (u < 3 || (u - 3) % 7 >= 2 || v < 2 || (u < 6 && v < 8)) return false;
  if (v == 12 || v == 13) return z < 11;
  return z < 18 + v;
}

// PCG calls Apply once per iteration with the current residual.
struct Trace {
  veng::Multigrid3& matrix;
  std::vector<double>& samples;
  double norm0 = 0;

  void Apply(const std::vector<double>& r, std::vector<double>& z) {
    double norm = 0;
    for (double value : r) norm += value * value;
    if (samples.empty()) norm0 = norm;
    samples.push_back(std::sqrt(norm / norm0));
    matrix.Apply(r, z);
  }

  double Multiply(const std::vector<double>& x, std::vector<double>& y) {
    return matrix.Multiply(x, y);
  }
};

struct HeatSink {
  using Labels = veng::SparseGrid3<uint8_t>;
  Labels view;
  std::vector<veng::Coord3i> cells;
  std::vector<Power> pad;
  std::vector<double> t, residuals;
  std::unique_ptr<veng::Multigrid3> system;
  Power mode = Power::Auto, active = Power::Left;
  int step = 0, iterations = 0;
  double residual = 0, peak = 0, mean = 0;

  // Unit cells. Backward Euler for conduction with ambient loss on exposed
  // faces and a fixed-temperature reservoir under each contact pad.
  HeatSink() {
    const auto offset = [](int x, int y, int z) { return x + Nx * (y + Ny * z); };
    std::vector<int> index(Nx * Ny * Nz, -1);
    for (int z = 0; z < Nz; ++z)
      for (int y = 0; y < Ny; ++y)
        for (int x = 0; x < Nx; ++x) {
          if (!Metal(x, y, z)) continue;
          index[offset(x, y, z)] = int(cells.size());
          cells.push_back({x, y, z});
          const bool contact = z == 0 && y >= 6 && y < Ny - 6;
          const int u = std::min(x, Nx - 1 - x);
          pad.push_back(contact && u >= 8 && u < 24 ? (x < Nx / 2 ? Power::Left : Power::Right)
                                                    : Power::Off);
        }

    constexpr std::array<int, 3> shape{Nx, Ny, Nz};
    std::vector<veng::GridStencil3> rows(cells.size());
    for (size_t i = 0; i < cells.size(); ++i) {
      auto& row = rows[i];
      row.diagonal = 1 + (pad[i] == Power::Off ? 0 : Dt * Contact);
      for (int axis = 0; axis < 3; ++axis)
        for (int dir : {-1, 1}) {
          auto p = cells[i];
          p[axis] += dir;
          const bool inside =
              p[axis] >= 0 && p[axis] < shape[axis] && index[offset(p[0], p[1], p[2])] >= 0;
          if (inside) {
            row.diagonal += Dt * Diffusivity;
            if (dir > 0) row.positive[axis] = Dt * Diffusivity;
          } else if (!(axis == 2 && dir < 0 && pad[i] != Power::Off)) {
            row.diagonal += Dt * Air;
          }
        }
    }
    system =
        std::make_unique<veng::Multigrid3>(std::array<size_t, 3>{Nx, Ny, Nz}, index, std::move(rows));
    Reset();
  }

  void Reset() {
    t.assign(cells.size(), 0.);
    for (auto p : cells) view.Set(p, 1);
    step = iterations = 0;
    residual = peak = mean = 0;
    residuals.clear();
    mode = Power::Auto;
    active = Power::Left;
  }

  void Advance() {
    const int phase = step % 210;
    active = mode != Power::Auto ? mode
             : phase < 75        ? Power::Left
             : phase < 150       ? Power::Right
                                 : Power::Off;
    auto rhs = t;
    for (size_t i = 0; i < cells.size(); ++i)
      if (active != Power::Off && pad[i] == active) rhs[i] += Dt * Contact;
    residuals.clear();
    Trace trace{*system, residuals};
    auto result = veng::SolvePcg(trace, rhs, 80, Tolerance);
    if (result.status != veng::PcgStatus::Converged)
      throw std::runtime_error("Heat solve did not converge");

    // Check the actual linear residual with another matrix application.
    std::vector<double> applied(cells.size());
    system->Multiply(result.solution, applied);
    double squared = 0, scale = 0;
    peak = mean = 0;
    for (size_t i = 0; i < cells.size(); ++i) {
      const double error = applied[i] - rhs[i];
      squared += error * error;
      scale += rhs[i] * rhs[i];
      const auto value = result.solution[i];
      if (!(value >= -1e-5 && value <= 1.00001))
        throw std::runtime_error("Temperature outside bounds");
      peak = std::max(peak, value);
      mean += value / cells.size();
      view.Set(cells[i], uint8_t(1 + std::lround(std::clamp(value, 0., 1.) * 127)));
    }
    residual = scale ? std::sqrt(squared / scale) : std::sqrt(squared);
    if (!(residual <= Tolerance * 1.01)) throw std::runtime_error("Heat residual check failed");
    t = std::move(result.solution);
    iterations = result.iterations;
    ++step;
    residuals.push_back(residual);
  }
};

unsigned Color(double t) {
  constexpr unsigned stops[] = {0x235ADA, 0x009FFF, 0x12DAD2, 0x7CE490,
                                0xFFDD42, 0xFF8525, 0xFC3322, 0xFFE6AD};
  const double f = t * 7;
  const int i = std::min(6, int(f));
  unsigned rgb = 0;
  for (int shift : {0, 8, 16}) {
    const double a = (stops[i] >> shift) & 255, b = (stops[i + 1] >> shift) & 255;
    rgb |= unsigned(std::lround(a + (b - a) * (f - i))) << shift;
  }
  return rgb;
}

std::string Palette() {
  std::ostringstream out;
  for (int i = 0; i < 128; ++i)
    out << std::hex << std::setw(6) << std::setfill('0') << Color(i / 127.) << " ";
  return out.str();
}

void Convergence(const std::vector<double>& residuals) {
  Panel::Write(22, 382, "PCG RESIDUAL / LOG10", 2, Panel::Dim);
  for (int k = 0; k <= 8; k += 2) Panel::Rect(64, 416 + 10 * k, 232, 1, Panel::Rule);
  Panel::Write(22, 410, "0", 2, Panel::Dim);
  Panel::Write(22, 480, "-7", 2, 0xFFBF53);
  if (residuals.empty()) return;
  const double dx = 232. / residuals.size();
  for (size_t i = 0; i < residuals.size(); ++i) {
    const double h = 10 * std::clamp(-std::log10(std::max(1e-8, residuals[i])), 0., 8.);
    Panel::Rect(64 + dx * i, 416 + h, dx - 1, 80 - h, 0x206D65);
    Panel::Rect(64 + dx * i, 415 + h, dx - 1, 3, Panel::Accent);
  }
  Panel::Rect(64, 486, 232, 1, 0xFFBF53);
}

void Run(HeatSink& heat) {
  Playback play;
  veng::renderer::LiveView live;
  live.panelFraction = 2. / 7;
  live.key = [&](int key) {
    play.Key(key);
    if (key == GLFW_KEY_H) heat.mode = Power((int(heat.mode) + 1) % 4);
  };
  live.update = [&] {
    if (play.reset) {
      heat.Reset();
      play.reset = false;
      return true;
    }
    if (!play.Advance()) return false;
    heat.Advance();
    return true;
  };
  live.overlay = [&](int w, int h) {
    Panel panel(w, h, "HEAT DIFFUSION", play, heat.step, heat.step * Dt);
    const auto pad = heat.mode == Power::Auto ? heat.active : heat.mode;
    const auto source = pad == Power::Left ? "LEFT" : pad == Power::Right ? "RIGHT" : "OFF";
    Panel::Row(192, "HEATER", heat.mode == Power::Auto ? std::string("AUTO / ") + source : source,
               Panel::Accent);
    Panel::Row(222, "PEAK", Display(Ambient + heat.peak * (Hot - Ambient)) + " C");
    Panel::Row(252, "MEAN", Display(Ambient + heat.mean * (Hot - Ambient)) + " C");
    Panel::Row(282, "PCG ITERS", std::to_string(heat.iterations));
    Panel::Row(312, "REL RESID", heat.step ? Display(heat.residual, 2, true) : "-", Panel::Accent);
    Panel::Row(342, "TOLERANCE", Display(Tolerance, 0, true));
    Convergence(heat.residuals);
    for (int i = 0; i < 276; ++i) Panel::Rect(22 + i, 528, 1, 9, Color(i / 275.));
    Panel::Row(550, "20 C", "100 C");
    Panel::Controls("H", "HEATER MODE");
  };
  veng::renderer::ShowLiveLabels(heat.view, Palette(), live,
                                 {"VoxEngine / Transient heat / Multigrid PCG"});
}

void Check(HeatSink& heat) {
  heat.mode = Power::Off;
  heat.Advance();
  if (heat.peak != 0 || heat.iterations) throw std::runtime_error("Ambient state drifted");
  heat.mode = Power::Left;
  for (int i = 0; i < 10; ++i) heat.Advance();
  if (heat.view.Sample({12, 18, 0}) <= heat.view.Sample({51, 18, 0}) || heat.peak < .5)
    throw std::runtime_error("Heater failed to warm the left contact");
  const auto warm = heat.view;
  const auto mean = heat.mean;
  heat.mode = Power::Off;
  for (int i = 0; i < 5; ++i) heat.Advance();
  if (!(heat.mean < mean)) throw std::runtime_error("Cooling did not reduce energy");
  heat.Reset();
  heat.mode = Power::Right;
  for (int i = 0; i < 10; ++i) heat.Advance();
  for (auto p : heat.cells) {
    const int a = warm.Sample(p);
    p[0] = Nx - 1 - p[0];
    if (std::abs(a - int(heat.view.Sample(p))) > 1) throw std::runtime_error("Asymmetric heat field");
  }
  if (heat.iterations == 0 || heat.residual > Tolerance || heat.residuals.front() != 1 ||
      heat.residuals.size() != size_t(heat.iterations + 1))
    throw std::runtime_error("Missing solver diagnostics");
  std::cout << heat.cells.size() << " unknowns, " << heat.iterations << " iterations, residual "
            << heat.residual << ", peak " << Ambient + heat.peak * (Hot - Ambient) << " C\n";
}
}  // namespace

int main(int argc, char** argv) try {
  HeatSink heat;
  if (argc == 2 && std::string(argv[1]) == "--check")
    Check(heat);
  else if (argc == 1 || (argc == 2 && std::string(argv[1]) == "--live"))
    Run(heat);
  else {
    std::cerr << "Usage: voxengine_heat_sink [--live | --check]\n";
    return 2;
  }
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
