#include "live_view.h"
#include "demo.h"

#include <voxengine/field/ops/pyramid.h>
#include <voxengine/levelset/motion.h>
#include <voxengine/levelset/redistance.h>

namespace {
using namespace demo;

Grid Gyroid() {
  // Intersect a periodic sheet with a sphere. Negative samples are solid.
  const auto ball = veng::SphereSdf<Grid>({0, 0, 0}, 24.5, 1, 3);
  Grid field(ball.OutsideValue(), ball.Spacing());
  ball.ForEachActive([&](veng::Coord3i p, float distance) {
    const double x = p[0] * 0.21, y = p[1] * 0.21, z = p[2] * 0.21;
    const double wave =
        std::sin(x) * std::cos(y) + std::sin(y) * std::cos(z) + std::sin(z) * std::cos(x);
    const float sheet = static_cast<float>((std::abs(wave) - 0.38) * 3.5);
    field.Set(p, std::clamp(sheet, distance, field.OutsideValue()));
  });
  return field;
}
veng::Volume3 Build() {
  const auto field = Gyroid();
  // The implicit wave is not a distance field. Reinitialize before normal motion.
  const auto distance = veng::ReinitializeSdf(field, 3);
  const auto grown = veng::EvolveSdf(distance, 1., 1.25);
  const auto mask =
      veng::MapSparse<veng::SparseGrid3<uint8_t>>(field, [](float v) { return uint8_t(v < 0); });
  veng::VolumeBuilder3 builder;
  builder.metadata["name"] = "Gyroid";
  builder.AddGrid("main", "surface", field, {{"role", "levelset"}});
  builder.AddGrid("main", "grown", grown);
  builder.AddGrid("main", "mask", mask, {{"role", "mask"}});
  builder.AddReblockedGrid("coarse", "preview", veng::CoarsenGrid3(field, veng::CellAverage3{}), 4,
                           {{"level", "1"}, {"source", "surface"}});
  builder.SetTransform("coarse", veng::Affine3({1, 0, 0, .5, 0, 1, 0, .5, 0, 0, 1, .5}));
  return builder.Build();
}

void Verify(const veng::Volume3& volume) {
  const auto field = volume.GetField<float>("surface");
  const auto grown = volume.GetField<float>("grown");
  const auto mask = volume.GetField<uint8_t>("mask");
  Require(&field.Topology() == &grown.Topology() && &field.Topology() == &mask.Topology(),
          "gyroid fields lost shared topology");
  Require(volume.Topology("coarse").spacing == 2 * field.Spacing() &&
              volume.Topology("coarse").transform.Apply({0, 0, 0}) == veng::Coord3d{.5, .5, .5},
          "coarse voxel centers are misaligned");
  for (uint32_t i = 0; i < field.Topology().dag.GetLeafCount(); ++i) {
    const auto before = field.ReadBlock(field.BlockId(i));
    const auto after = grown.ReadBlock(grown.BlockId(i));
    const auto occupied = mask.ReadBlock(mask.BlockId(i));
    for (size_t j = 0; j < before.Data().size(); ++j) {
      Require(occupied.Data()[j] == (before.Data()[j] < 0), "mask mismatch");
      Require(before.Data()[j] >= 0 || after.Data()[j] < 0, "growth removed an interior sample");
    }
  }
}

struct Motion {
  static constexpr double Dt = .05;
  static constexpr int Turn = 60, Steps = 2 * Turn;
  // A complete run travels at most six grid spacings. Keep a wider distance band.
  const Grid start = veng::ReinitializeSdf(Gyroid(), 7);
  Grid field = start;
  int step = 0, speed = 1, offset = 0;
  size_t occupied = Count(start), initial = occupied;
  std::vector<double> history{double(initial)};

  static size_t Count(const Grid& grid) {
    size_t n = 0;
    grid.ForEachActive([&](auto, float v) { n += v < 0; });
    return n;
  }
  void Reset() {
    step = offset = 0;
    speed = 1;
    field = start;
    occupied = initial;
    history = {double(initial)};
  }

  bool Advance() {
    if (step >= Steps) return false;
    if (offset >= Turn) speed = -1;
    if (offset <= -4) speed = 1;
    auto next = veng::EvolveSdf(field, speed, Dt);
    const auto cells = Count(next);
    if (!cells) return false;
    if (speed > 0 ? cells < occupied : cells > occupied)
      throw std::runtime_error("Unexpected direction of interface motion");
    occupied = cells;
    field = std::move(next);
    ++step;
    offset += speed;
    Record(history, double(occupied));
    return true;
  }
};

void RunGyroid() {
  Motion motion;
  Playback play;
  veng::renderer::LiveView live;
  live.framesPerSecond = 10;
  live.panelFraction = 2. / 7;
  live.key = [&](int key) {
    play.Key(key);
    if (key == GLFW_KEY_SPACE && motion.step == Motion::Steps) play.reset = true;
    if (key == GLFW_KEY_B) motion.speed = -motion.speed;
  };
  live.update = [&] {
    if (play.reset) {
      motion.Reset();
      play.reset = false;
      return true;
    }
    if (!play.Advance()) return false;
    const bool changed = motion.Advance();
    if (!changed || motion.step >= Motion::Steps) play.paused = true;
    return changed;
  };
  live.overlay = [&](int w, int h) {
    Panel panel(w, h, "GYROID MOTION", play, motion.step, motion.step * Motion::Dt);
    Panel::Row(192, "PHASE", motion.speed > 0 ? "GROW" : "SHRINK", Panel::Accent);
    Panel::Row(222, "SPEED", Display(motion.speed, 2));
    Panel::Row(252, "TIME STEP", Display(Motion::Dt, 2));
    Panel::Row(282, "COURANT", Display(Motion::Dt / motion.field.Spacing(), 2));
    Panel::Row(312, "OCCUPIED", std::to_string(motion.occupied), Panel::Accent);
    Panel::Row(342, "VOLUME", Display(100. * motion.occupied / motion.initial) + "%");
    Panel::Chart("OCCUPIED VOXELS / 60K", motion.history, 60000);
    Panel::Row(528, "METHOD", "GODUNOV");
    Panel::Row(554, "STEPS", std::to_string(motion.step) + " / " + std::to_string(Motion::Steps));
    Panel::Controls("B", "REVERSE SPEED");
  };
  veng::renderer::ShowLive(motion.field, live, {"VoxEngine / Gyroid / Level set"});
}

void CheckMotion() {
  Motion motion;
  for (int i = 0; i < Motion::Turn; ++i) Require(motion.Advance(), "growth stopped early");
  const auto peak = motion.occupied;
  Require(peak > motion.initial, "no growth");
  for (int i = Motion::Turn; i < Motion::Steps; ++i)
    Require(motion.Advance(), "motion stopped early");
  Require(!motion.Advance() && motion.occupied < peak, "no shrinkage");
  std::cout << "Gyroid: " << motion.initial << " -> " << peak << " -> " << motion.occupied
            << " occupied voxels\n";
  motion.Reset();
  Require(motion.step == 0 && motion.occupied == motion.initial && motion.speed == 1, "reset");
  motion.speed = -1;
  Require(motion.Advance() && motion.occupied < motion.initial, "manual reversal");
}
}  // namespace

int main(int argc, char** argv) try {
  if (argc == 2 && std::string(argv[1]) == "--live") {
    RunGyroid();
    return 0;
  }
  if (argc == 2 && std::string(argv[1]) == "--check-live") {
    CheckMotion();
    return 0;
  }
  if (argc == 2 && std::string(argv[1]) == "--help")
    std::cout << "--live to solve level set motion, --check-live for headless validation\n";
  return demo::Run(argc, argv, "VoxEngine / Gyroid", Build, Verify,
                   {"surface", "grown", "Level set growth"});
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
