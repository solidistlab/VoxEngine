#pragma once
#include "live_view.h"

#include <voxengine/solver/cartesian.h>
#include <array>
#include <iostream>
#include <memory>
#include <numeric>
#include <stdexcept>

namespace lab {
using namespace demo;
using Grid = veng::CartesianGrid;
using P = std::array<double, 3>;
using Field = std::vector<double>;
constexpr double Pi = 3.141592653589793;
inline void Require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}
inline double Sq(double x) {
  return x * x;
}
inline double Clamp(double x) {
  return std::clamp(x, 0., 1.);
}
inline double Sum(const Field& v) {
  return std::accumulate(v.begin(), v.end(), 0.);
}
inline P Mix(P a, P b, double t) {
  for (int i = 0; i < 3; ++i) a[i] += (b[i] - a[i]) * Clamp(t);
  return a;
}
inline void Color(P rgb, double k = 1) {
  glColor3d(k * rgb[0], k * rgb[1], k * rgb[2]);
}
inline void Vertex(P p) {
  glVertex3dv(p.data());
}
inline void Box(P a, P b, P rgb) {
  const double brightness[] = {.75, .51, .60, .86, .43, 1.05};
  glBegin(GL_QUADS);
  for (int side = 0; side < 6; ++side) {
    Color(rgb, brightness[side]);
    const int axis = side / 2;
    for (int i : {0, 1, 3, 2}) {
      P p = a;
      if (side % 2) p[axis] = b[axis];
      if (i & 1) p[(axis + 1) % 3] = b[(axis + 1) % 3];
      if (i & 2) p[(axis + 2) % 3] = b[(axis + 2) % 3];
      Vertex(p);
    }
  }
  glEnd();
}
inline void Floor(double w, double d, double z) {
  Box({-.5, -.5, z - .9}, {w - .5, d - .5, z}, {.10, .19, .25});
  glBegin(GL_LINES);
  Color({.15, .25, .31});
  for (int i = 1; i < 12; ++i) {
    Vertex({i * w / 12, 0, z + .02});
    Vertex({i * w / 12, d - .5, z + .02});
    Vertex({0, i * d / 12, z + .02});
    Vertex({w - .5, i * d / 12, z + .02});
  }
  glEnd();
}
struct Camera {
  P center;
  double span, yaw, elevation, zoom = 1;
  double lastX = 0, lastY = 0;
  void Apply(int w, int h) const {
    glViewport(0, 0, w, h);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    const double s = .5 * span / zoom, aspect = double(w) / h;
    glOrtho(-s * aspect, s * aspect, -s, s, -3 * span, 3 * span);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glRotated(elevation - 90., 1, 0, 0);
    glRotated(yaw, 0, 0, 1);
    glTranslated(-center[0], -center[1], -center[2]);
  }
};

struct Experiment {
  const std::string title, method, action;
  const Camera camera;
  const int end, batch;
  int step = 0;
  double time = 0;
  bool alt = false;
  Field history;
  Experiment(const char* name, const char* scheme, const char* control, Camera pose, int limit,
             int stride)
      : title(name), method(scheme), action(control), camera(pose), end(limit), batch(stride) {}
  void Plot(const char* label, double range, const std::string& value) const {
    Panel::Chart(label, history, range);
    Panel::Row(528, "METHOD", method);
    Panel::Row(554, "MODE", value, Panel::Accent);
    Panel::Controls("B", action);
  }
};

template <class Model>
void Draw(const Model& model, Camera camera, Playback play, int w, int h) {
  if (w < 8 || h < 8) return;
  glClearColor(.027f, .065f, .102f, 1);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LEQUAL);
  camera.Apply(w * 5 / 7, h);
  model.Draw();
  Panel panel(w, h, model.title, play, model.step, model.time);
  model.Info();
}
template <class Model>
void Advance(Model& model, int steps) {
  while (steps-- > 0 && model.step < model.end) {
    model.Step();
    ++model.step;
    Require(std::isfinite(model.time), "invalid simulation time");
  }
}

struct Input {
  Camera camera;
  Playback play;
  bool toggle = false, resetView = false;
  static Input& Get(GLFWwindow* w) { return *static_cast<Input*>(glfwGetWindowUserPointer(w)); }
  void Bind(GLFWwindow* w) {
    glfwSetWindowUserPointer(w, this);
    glfwSetKeyCallback(w, [](GLFWwindow* win, int key, int, int event, int) {
      if (event != GLFW_PRESS) return;
      auto& in = Get(win);
      if (key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(win, GLFW_TRUE);
      if (key == GLFW_KEY_R) in.resetView = true;
      if (key == GLFW_KEY_B) in.toggle = !in.toggle;
      if (key == GLFW_KEY_T) {
        in.camera.elevation = 90;
        in.camera.yaw = 0;
      }
      in.play.Key(key);
    });
    glfwSetMouseButtonCallback(w, [](GLFWwindow* win, int, int, int) {
      auto& c = Get(win).camera;
      glfwGetCursorPos(win, &c.lastX, &c.lastY);
    });
    glfwSetCursorPosCallback(w, [](GLFWwindow* win, double x, double y) {
      auto& c = Get(win).camera;
      if (glfwGetMouseButton(win, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS) {
        c.yaw += (x - c.lastX) * .35;
        c.elevation = std::clamp(c.elevation + (y - c.lastY) * .35, 4., 90.);
      }
      c.lastX = x;
      c.lastY = y;
    });
    glfwSetScrollCallback(w, [](GLFWwindow* win, double, double v) {
      auto& c = Get(win).camera;
      c.zoom = std::clamp(c.zoom * std::pow(1.12, v), .45, 6.);
    });
  }
};

template <class Model>
int Run(int argc, char** argv) try {
  const std::string arg = argc == 2 ? argv[1] : "";
  if (argc == 2 && arg == "--check") {
    Model model;
    model.Check();
    std::cout << model.title << " verified at step " << model.step << " t=" << model.time
              << std::endl;
    return 0;
  }
  if (argc != 1 && (argc != 2 || arg != "--live")) {
    std::cout << "Usage: " << argv[0] << " [--live | --check]\n";
    return arg == "--help" ? 0 : 2;
  }
  auto model = std::make_unique<Model>();
  Require(glfwInit() != 0, "GLFW unavailable");
  struct Session {
    ~Session() { glfwTerminate(); }
  } session;
  glfwWindowHint(GLFW_SAMPLES, 4);
  const auto title = "VoxEngine / " + model->title +
                     "    Drag to orbit    Scroll to zoom    T Top    R Reset view    Esc Close";
  auto* window = glfwCreateWindow(1120, 720, title.c_str(), nullptr, nullptr);
  Require(window != nullptr, "OpenGL unavailable");
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);
  Input in{model->camera, {}};
  in.Bind(window);
  while (!glfwWindowShouldClose(window)) {
    const double start = glfwGetTime();
    if (in.play.reset) {
      model = std::make_unique<Model>();
      in.play.reset = false;
    }
    if (in.resetView) {
      in.camera = model->camera;
      in.resetView = false;
    }
    if (in.toggle) {
      model->alt = !model->alt;
      in.toggle = false;
    }
    int w, h;
    glfwGetFramebufferSize(window, &w, &h);
    Draw(*model, in.camera, in.play, w, h);
    glfwSwapBuffers(window);
    if (in.play.paused && !in.play.pending) {
      glfwWaitEvents();
      continue;
    }
    if (in.play.Advance()) Advance(*model, in.play.paused ? 1 : model->batch);
    if (model->step >= model->end) {
      in.play.paused = true;
      in.play.pending = 0;
    }
    const double left = 1. / 24 - (glfwGetTime() - start);
    if (left > 0)
      glfwWaitEventsTimeout(left);
    else
      glfwPollEvents();
  }
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
}  // namespace lab
