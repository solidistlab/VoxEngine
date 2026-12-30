#ifndef NOMINMAX
#define NOMINMAX
#endif
#define GL_SILENCE_DEPRECATION
#include "voxengine/renderer/show.h"
#include "voxengine/field/ops/mesh.h"
#include "geometry.h"
#include <GLFW/glfw3.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace veng::renderer {
namespace {
using detail::Batch;
using detail::Point;
using detail::Vertex;

struct Camera {
  double yaw = 28, pitch = 24, zoom = 1, panX = 0, panY = 0;
};

struct Scene {
  Batch surface, voxels;
  detail::Colors colors;

  bool Empty() const { return surface.empty() && voxels.empty(); }
  void Transform(const Affine3& transform) {
    detail::ToWorld(surface, transform);
    detail::ToWorld(voxels, transform);
  }
};

struct Viewer {
  Camera camera, initial;
  double lastX = 0, lastY = 0;
  bool wire = false, blocks = false, hasBlocks = false, difference = false;
  bool paired = false;
  const LiveView* live = nullptr;
  std::vector<int> keys;
  Point center{};
  double radius = 0;
  std::string caption, deltaCaption;

  Viewer(const Scene& first, const Scene& second)
      : blocks(first.surface.empty()), hasBlocks(!blocks && !first.voxels.empty()) {
    paired = !second.Empty();
    if (blocks) camera = initial = Camera{16, 10, 1.12};
    // One world-space frame prevents a cut or growth from moving either camera.
    const auto& bounds = blocks ? first.voxels : first.surface;
    Point lo = bounds.front().position, hi = lo;
    for (const auto* scene : {&first, &second}) {
      for (const auto& v : blocks ? scene->voxels : scene->surface) {
        for (int i = 0; i < 3; ++i) {
          lo[i] = std::min(lo[i], v.position[i]);
          hi[i] = std::max(hi[i], v.position[i]);
        }
      }
    }
    for (int i = 0; i < 3; ++i) center[i] = (lo[i] + hi[i]) * 0.5;
    for (const auto* batch : {&first.surface, &first.voxels, &second.surface, &second.voxels})
      for (const auto& v : *batch) {
        const auto& p = v.position;
        radius = std::max(radius, std::hypot(p[0] - center[0], p[1] - center[1], p[2] - center[2]));
      }
    if (!(radius > 0) || !std::isfinite(radius)) throw std::invalid_argument("Degenerate surface");
  }

  void Draw(const Scene& scene, int left, int width, int height) const {
    if (width <= 0 || height <= 0) return;
    const bool quads = blocks || difference;
    const auto& geometry = quads ? scene.voxels : scene.surface;
    const auto& colors = scene.colors;
    if (geometry.size() > static_cast<std::size_t>(std::numeric_limits<GLsizei>::max()))
      throw std::length_error("Too many vertices for the renderer");
    glViewport(left, 0, width, height);
    glEnable(GL_DEPTH_TEST);
    const double scale = radius * 1.16 / (std::min(width, height) * camera.zoom);
    const double x = width * scale, y = height * scale;
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(-x, x, -y, y, -3 * radius, 3 * radius);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    const GLfloat key[] = {-0.45f, 0.8f, 0.65f, 0};
    const GLfloat rim[] = {0.9f, 0.45f, -0.7f, 0};
    const GLfloat blue[] = {0.45f, 0.72f, 0.95f, 1};
    glLightfv(GL_LIGHT0, GL_POSITION, key);
    glLightfv(GL_LIGHT1, GL_POSITION, rim);
    glLightfv(GL_LIGHT1, GL_DIFFUSE, blue);
    glEnable(GL_LIGHT0);
    glEnable(GL_LIGHT1);
    glEnable(GL_NORMALIZE);
    glEnable(GL_COLOR_MATERIAL);
    glEnable(GL_LIGHTING);
    glTranslated(2 * x * camera.panX, 2 * y * camera.panY, 0);
    glRotated(camera.pitch - 90, 1, 0, 0);
    glRotated(camera.yaw, 0, 0, 1);
    glTranslated(-center[0], -center[1], -center[2]);

    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_NORMAL_ARRAY);
    glVertexPointer(3, GL_DOUBLE, sizeof(Vertex), geometry.front().position.data());
    glNormalPointer(GL_DOUBLE, sizeof(Vertex), geometry.front().normal.data());
    const GLenum mode = quads ? GL_QUADS : GL_TRIANGLES;
    const auto count = static_cast<GLsizei>(geometry.size());
    const GLfloat light = colors.empty() ? 0.2f : 0.39f;
    const GLfloat ambient[] = {light, light, light, 1};
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, ambient);
    if (colors.empty()) {
      glColor3f(0.22f, 0.81f, 0.73f);
    } else {
      glEnableClientState(GL_COLOR_ARRAY);
      glColorPointer(3, GL_UNSIGNED_BYTE, sizeof(detail::Color), colors.data());
    }
    if (wire) {
      glEnable(GL_POLYGON_OFFSET_FILL);
      glPolygonOffset(1, 1);
    }
    glDrawArrays(mode, 0, count);
    if (!colors.empty()) glDisableClientState(GL_COLOR_ARRAY);
    if (wire) {
      glDisable(GL_POLYGON_OFFSET_FILL);
      glDisable(GL_LIGHTING);
      glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
      glColor3f(0.035f, 0.15f, 0.19f);
      glDrawArrays(mode, 0, count);
      glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    }
  }
};

Viewer& State(GLFWwindow* window) {
  return *static_cast<Viewer*>(glfwGetWindowUserPointer(window));
}

void BindInputs(GLFWwindow* window, Viewer& view) {
  glfwSetWindowUserPointer(window, &view);
  glfwSetKeyCallback(window, [](GLFWwindow* w, int key, int, int action, int) {
    if (action != GLFW_PRESS) return;
    auto& v = State(w);
    if (v.live && v.live->key) v.keys.push_back(key);
    if (key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(w, GLFW_TRUE);
    if (key == GLFW_KEY_R) v.camera = v.initial;
    if (key == GLFW_KEY_W) v.wire = !v.wire;
    if (key == GLFW_KEY_V && v.hasBlocks && !v.difference) v.blocks = !v.blocks;
    if (key == GLFW_KEY_D && !v.deltaCaption.empty()) {
      v.difference = !v.difference;
      glfwSetWindowTitle(w, (v.difference ? v.deltaCaption : v.caption).c_str());
    }
  });
  glfwSetScrollCallback(window, [](GLFWwindow* w, double, double delta) {
    auto& zoom = State(w).camera.zoom;
    zoom = std::clamp(zoom * std::pow(1.12, delta), 0.1, 25.0);
  });
  glfwSetMouseButtonCallback(window, [](GLFWwindow* w, int, int, int) {
    glfwGetCursorPos(w, &State(w).lastX, &State(w).lastY);
  });
  glfwSetCursorPosCallback(window, [](GLFWwindow* w, double x, double y) {
    auto& v = State(w);
    const double dx = x - v.lastX, dy = y - v.lastY;
    v.lastX = x;
    v.lastY = y;
    auto& c = v.camera;
    if (glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_LEFT)) {
      c.yaw += dx * 0.35;
      c.pitch = std::clamp(c.pitch + dy * 0.35, -90.0, 90.0);
    }
    if (glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_RIGHT)) {
      int width, height;
      glfwGetWindowSize(w, &width, &height);
      if (v.paired && !v.difference) width /= 2;
      if (v.live) width = int(width * (1 - v.live->panelFraction));
      if (width && height) {
        c.panX += dx / width;
        c.panY -= dy / height;
      }
    }
  });
}

struct Session {
  bool owns;
  GLFWwindow* previous;
  GLFWwindow* window = nullptr;

  explicit Session(bool manage) : owns(manage) {
    if (owns && !glfwInit()) throw std::runtime_error("GLFW initialization failed");
    previous = glfwGetCurrentContext();
    if (previous) owns = false;
  }
  ~Session() {
    if (window) {
      glfwMakeContextCurrent(previous);
      glfwDestroyWindow(window);
    }
    if (owns) glfwTerminate();
  }
};

Scene ScalarScene(const SparseGrid3<float>& grid) {
  return {detail::Surface(ExtractSurface(grid)), detail::Voxels(grid), {}};
}

Scene LabelScene(const detail::Labels& grid, const detail::Colors& palette) {
  Scene scene;
  scene.voxels = detail::LabelFaces(grid, palette, scene.colors);
  return scene;
}

void Run(const Options& options, Scene first, Scene second = {}, Scene delta = {},
         const LiveView* live = nullptr, const std::function<Scene()>& rebuild = {}) {
  if (live && (!live->update || !std::isfinite(live->framesPerSecond) ||
               !(live->framesPerSecond > 0 && live->panelFraction >= 0 && live->panelFraction < 1)))
    throw std::invalid_argument("Invalid live view settings");
  first.Transform(options.transform);
  second.Transform(options.transform);
  delta.Transform(options.transform);
  Viewer view(first, second);
  const bool paired = view.paired;
  view.live = live;
  if (live) {
    view.initial = view.camera = Camera{29, 27, .95};
  }
  Session session(options.manageGlfw);
  if (session.owns) {
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 2);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    glfwWindowHint(GLFW_SAMPLES, 4);
  }
  view.caption = options.title;
  if (paired) view.caption += "   [Left] Before   [Right] After";
  if (!delta.Empty()) {
    view.deltaCaption =
        options.title + "   Red: removed   Gold: added   Blue: relabeled   [D] Compare";
    view.caption += "   [D] Changes";
  } else if (paired) {
    view.caption += "   No changed voxels";
  }
  if (view.hasBlocks) view.caption += "   [V] Mesh / Voxels";
  view.caption += "   [W] Wireframe   [R] Reset   [Esc] Close";
  GLFWwindow* window = glfwCreateWindow(live     ? 1120
                                        : paired ? 1280
                                                 : 1000,
                                        live     ? 720
                                        : paired ? 700
                                                 : 760,
                                        view.caption.c_str(), nullptr, nullptr);
  if (!window) throw std::runtime_error("Could not open the GLFW viewer");
  session.window = window;
  if (glfwGetWindowAttrib(window, GLFW_CLIENT_API) != GLFW_OPENGL_API ||
      glfwGetWindowAttrib(window, GLFW_OPENGL_PROFILE) == GLFW_OPENGL_CORE_PROFILE)
    throw std::runtime_error("The viewer requires desktop OpenGL 2.1 compatibility");
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);
  BindInputs(window, view);
  double next = live ? glfwGetTime() + 1 / live->framesPerSecond : 0;
  while (!glfwWindowShouldClose(window)) {
    if (live) {
      for (int key : view.keys) live->key(key);
      view.keys.clear();
      if (glfwGetTime() >= next) {
        // Skip missed display deadlines without skipping numerical steps.
        next = glfwGetTime() + 1 / live->framesPerSecond;
        if (live->update()) {
          first = rebuild();
          first.Transform(options.transform);
        }
      }
    }
    int width, height;
    glfwGetFramebufferSize(window, &width, &height);
    glClearColor(0.045f, 0.095f, 0.125f, 1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    if (paired && !view.difference) {
      const int half = width / 2;
      view.Draw(first, 0, half, height);
      view.Draw(second, width - half, half, height);
      glEnable(GL_SCISSOR_TEST);
      glScissor(half, 0, 1, height);
      glClearColor(0.2f, 0.31f, 0.37f, 1);
      glClear(GL_COLOR_BUFFER_BIT);
      glDisable(GL_SCISSOR_TEST);
    } else {
      const int viewWidth = live ? int(width * (1 - live->panelFraction)) : width;
      view.Draw(view.difference ? delta : first, 0, viewWidth, height);
      if (live && live->overlay && width > 0 && height > 0) {
        glViewport(0, 0, width, height);
        live->overlay(width, height);
      }
    }
    glfwSwapBuffers(window);
    if (!live) {
      glfwWaitEvents();
    } else {
      const double remaining = next - glfwGetTime();
      if (remaining > 0)
        glfwWaitEventsTimeout(remaining);
      else
        glfwPollEvents();
    }
  }
}

Scene Difference(const detail::Labels& before, const detail::Labels& after) {
  const auto cells = detail::Changes(before, after);
  if (!cells.ActiveCount()) return {};
  return LabelScene(cells, detail::ParsePalette("FF6251 FFC34F 58ADFF"));
}
}  // namespace

void Show(const TriangleMesh3& mesh, const Options& options) {
  Run(options, {detail::Surface(mesh), {}, {}});
}

void Show(const SparseGrid3<float>& field, const Options& options) {
  Run(options, ScalarScene(field));
}

void ShowLabels(const SparseGrid3<uint8_t>& labels, const std::string& palette,
                const Options& options) {
  Run(options, LabelScene(labels, detail::ParsePalette(palette)));
}

void ShowLive(const SparseGrid3<float>& field, const LiveView& live, const Options& options) {
  const auto rebuild = [&] { return ScalarScene(field); };
  Run(options, rebuild(), {}, {}, &live, rebuild);
}

void ShowLiveLabels(const SparseGrid3<uint8_t>& labels, const std::string& palette,
                    const LiveView& live, const Options& options) {
  const auto colors = detail::ParsePalette(palette);
  const auto rebuild = [&] { return LabelScene(labels, colors); };
  Run(options, rebuild(), {}, {}, &live, rebuild);
}

void Compare(const SparseGrid3<float>& before, const SparseGrid3<float>& after,
             const Options& options) {
  auto delta = Difference(detail::Occupancy(before), detail::Occupancy(after));
  Run(options, ScalarScene(before), ScalarScene(after), std::move(delta));
}

void CompareLabels(const SparseGrid3<uint8_t>& before, const SparseGrid3<uint8_t>& after,
                   const std::string& palette, const Options& options) {
  const auto colors = detail::ParsePalette(palette);
  auto delta = Difference(before, after);
  Run(options, LabelScene(before, colors), LabelScene(after, colors), std::move(delta));
}

}  // namespace veng::renderer
