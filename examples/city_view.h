#pragma once
#ifndef NOMINMAX
#define NOMINMAX
#endif
#define GL_SILENCE_DEPRECATION
#include <GLFW/glfw3.h>
#include "city_shader.h"
#include "city_model.h"

#include <cmath>
#include <stdexcept>
#include <string>

#ifndef APIENTRY
#define APIENTRY
#endif
namespace metropolis {
// Load only the post-1.1 entry points used by this standalone example.
template <class R = void, class... Args>
R GL(const char* name, Args... args) {
  const auto proc = glfwGetProcAddress(name);
  if (!proc) throw std::runtime_error(std::string("Missing OpenGL function ") + name);
  return reinterpret_cast<R(APIENTRY*)(Args...)>(proc)(args...);
}

inline GLuint Shader(GLenum type, const char* source) {
  const GLuint shader = GL<GLuint>("glCreateShader", type);
  GL("glShaderSource", shader, 1, &source, static_cast<const GLint*>(nullptr));
  GL("glCompileShader", shader);
  GLint ok;
  GL("glGetShaderiv", shader, 0x8B81u, &ok);
  if (!ok) {
    char info[4096]{};
    GL("glGetShaderInfoLog", shader, 4096, static_cast<GLsizei*>(nullptr), &info[0]);
    throw std::runtime_error(info);
  }
  return shader;
}

inline GLuint Program() {
  const auto program = GL<GLuint>("glCreateProgram");
  const char* vertex = R"(
#version 330 core
void main(){
  vec2 p=vec2((gl_VertexID<<1)&2,gl_VertexID&2);
  gl_Position=vec4(2.*p-1.,0,1);
}
)";
  const GLuint vs = Shader(0x8B31u, vertex), fs = Shader(0x8B30u, CityFragment);
  GL("glAttachShader", program, vs);
  GL("glAttachShader", program, fs);
  GL("glLinkProgram", program);
  GL("glDeleteShader", vs);
  GL("glDeleteShader", fs);
  GLint linked;
  GL("glGetProgramiv", program, 0x8B82u, &linked);
  if (!linked) {
    char info[4096]{};
    GL("glGetProgramInfoLog", program, 4096, static_cast<GLsizei*>(nullptr), &info[0]);
    throw std::runtime_error(info);
  }
  GL("glUseProgram", program);
  return program;
}

template <class T>
GLuint Upload(std::vector<T>& data, unsigned slot) {
  const int rows = int((data.size() + 4095) / 4096);
  GLint limit;
  glGetIntegerv(GL_MAX_TEXTURE_SIZE, &limit);
  if (rows > limit || limit < 4096) throw std::runtime_error("City exceeds the GPU texture limit");
  data.resize(size_t(rows) * 4096);
  GLuint tex;
  GL("glActiveTexture", 0x84C0u + slot);
  glGenTextures(1, &tex);
  glBindTexture(GL_TEXTURE_2D, tex);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glTexImage2D(GL_TEXTURE_2D, 0, sizeof(T) == 1 ? 0x8232 : 0x8236, 4096, rows, 0, 0x8D94,
               sizeof(T) == 1 ? GL_UNSIGNED_BYTE : GL_UNSIGNED_INT, data.data());
  if (glGetError() != GL_NO_ERROR) throw std::runtime_error("Cannot upload city DAG");
  return tex;
}

struct Camera {
  double x = 0, y = 0, z = 0, radius = 500, yaw = .4, tilt = .36;
  bool night = false, atlas = false;
  double mx = 0, my = 0, mapSpan = 1.08;
  double lastX = 0, lastY = 0;
  void Preset(int id) {
    atlas = id == 4;
    night = id == 2;
    if (id == 1) {
      x = 42;
      y = -10;
      z = 65;
      radius = 512;
      yaw = .68;
      tilt = .34;
    }
    if (id == 2) {
      x = 144;
      y = 112;
      z = 118;
      radius = 315;
      yaw = -.68;
      tilt = .36;
    }
    if (id == 3) {
      x = -40;
      y = 0;
      z = 0;
      radius = 2340;
      yaw = .48;
      tilt = 1.19;
    }
    if (id == 4) {
      mx = 0;
      my = 0;
      mapSpan = 1.08;
    }
  }
  void Pan(double dx, double dy) {
    if (atlas) {
      mx = std::clamp(mx + dx * mapSpan, -.5, .5);
      my = std::clamp(my + dy * mapSpan, -.5, .5);
    } else {
      x = std::clamp(x + radius * (dx * std::cos(yaw) - dy * std::sin(yaw)), -Extent * .5 + 2,
                     Extent * .5 - 2);
      y = std::clamp(y + radius * (dx * std::sin(yaw) + dy * std::cos(yaw)), -Extent * .5 + 2,
                     Extent * .5 - 2);
    }
  }
  void Key(int k) {
    if (k >= GLFW_KEY_1 && k <= GLFW_KEY_4) Preset(k - GLFW_KEY_0);
    if (k == GLFW_KEY_R) Preset(1);
    if (k == GLFW_KEY_L) night = !night;
    if (k == GLFW_KEY_M) {
      if (!atlas) {
        mx = x / Extent;
        my = y / Extent;
        atlas = true;
      } else
        EnterMap();
    }
    if (k == GLFW_KEY_ENTER && atlas) EnterMap();
    if (k == GLFW_KEY_W) Pan(0, .12);
    if (k == GLFW_KEY_S) Pan(0, -.12);
    if (k == GLFW_KEY_A) Pan(-.12, 0);
    if (k == GLFW_KEY_D) Pan(.12, 0);
  }
  void EnterMap() {
    x = mx * Extent;
    y = my * Extent;
    z = 26;
    radius = 620;
    tilt = .66;
    atlas = false;
  }
};

inline Camera& State(GLFWwindow* w) {
  return *static_cast<Camera*>(glfwGetWindowUserPointer(w));
}
inline void Controls(GLFWwindow* w, Camera& camera) {
  glfwSetWindowUserPointer(w, &camera);
  glfwSetKeyCallback(w, [](GLFWwindow* win, int key, int, int action, int) {
    if (action == GLFW_RELEASE) return;
    if (key == GLFW_KEY_ESCAPE)
      glfwSetWindowShouldClose(win, GLFW_TRUE);
    else
      State(win).Key(key);
  });
  glfwSetMouseButtonCallback(w, [](GLFWwindow* win, int, int, int) {
    auto& c = State(win);
    glfwGetCursorPos(win, &c.lastX, &c.lastY);
  });
  glfwSetCursorPosCallback(w, [](GLFWwindow* win, double x, double y) {
    auto& c = State(win);
    const auto dx = x - c.lastX, dy = y - c.lastY;
    c.lastX = x;
    c.lastY = y;
    const bool rotate = glfwGetMouseButton(win, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
    if (rotate && !c.atlas) {
      c.yaw += dx * .005;
      c.tilt = std::clamp(c.tilt + dy * .004, .09, 1.56);
    } else if (rotate || glfwGetMouseButton(win, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS) {
      int width, height;
      glfwGetWindowSize(win, &width, &height);
      if (height > 0) c.Pan(-dx / height, dy / height);
    }
  });
  glfwSetScrollCallback(w, [](GLFWwindow* win, double, double amount) {
    auto& c = State(win);
    const double scale = std::pow(1.15, -amount);
    if (c.atlas)
      c.mapSpan = std::clamp(c.mapSpan * scale, .008, 1.2);
    else
      c.radius = std::clamp(c.radius * scale, 80., 5300.);
  });
}

inline int Log2(int n) {
  int count = 0;
  while (n > 1) {
    ++count;
    n >>= 1;
  }
  return count;
}

class CityView {
  GLuint program, vao, tex[2];
  GLint eye, control, settings;

 public:
  explicit CityView(Packed& packed) {
    program = Program();
    const auto location = [&](const char* name) {
      return GL<GLint>("glGetUniformLocation", program, name);
    };
    tex[0] = Upload(packed.nodes, 0);
    tex[1] = Upload(packed.blocks, 1);
    GL("glUniform1i", location("nodes"), 0);
    GL("glUniform1i", location("bricks"), 1);
    GL("glUniform1i", location("densityOffset"), packed.densityOffset);
    GL("glUniform4i", location("grid"), int(packed.root), Log2(Extent), Log2(District),
       Log2(Grid::Side));
    eye = location("camera");
    control = location("controls");
    settings = location("settings");
    GL("glGenVertexArrays", 1, &vao);
    GL("glBindVertexArray", vao);
    std::cout << "GPU textures: " << packed.nodes.size() * sizeof(uint32_t) + packed.blocks.size()
              << " bytes on " << glGetString(GL_RENDERER) << std::endl;
  }
  void Draw(const Camera& c, int w, int h) const {
    if (w <= 0 || h <= 0) return;
    const double d = c.radius * std::cos(c.tilt);
    GL("glUniform4f", eye, float(c.x + d * std::sin(c.yaw)), float(c.y - d * std::cos(c.yaw)),
       float(c.z + c.radius * std::sin(c.tilt)), 1.0f);
    GL("glUniform4f", control, float(w), float(h), float(c.yaw), float(c.tilt));
    GL("glUniform4f", settings, float(c.night), float(c.atlas ? c.mapSpan : 0), float(c.mx),
       float(c.my));
    glViewport(0, 0, w, h);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    if (glGetError() != GL_NO_ERROR) throw std::runtime_error("City ray traversal failed");
  }
  ~CityView() {
    glDeleteTextures(2, tex);
    GL("glDeleteVertexArrays", 1, &vao);
    GL("glDeleteProgram", program);
  }
};

inline void ShowCity(Packed& packed) {
  if (!glfwInit()) throw std::runtime_error("GLFW initialization failed");
  struct Session {
    ~Session() { glfwTerminate(); }
  } session;
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
  glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
  glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
  auto* window = glfwCreateWindow(1280, 760,
                                  "VoxEngine / Metropolis   [1] Harbor  [2] Night  [3] Aerial  [4] "
                                  "Map   [Enter] Visit  [M] Map  [L] Light   [Esc] Close",
                                  nullptr, nullptr);
  if (!window) throw std::runtime_error("Metropolis requires OpenGL 3.3");
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);
  Camera camera;
  camera.Preset(1);
  Controls(window, camera);
  CityView view(packed);
  std::vector<uint32_t>().swap(packed.nodes);
  std::vector<uint8_t>().swap(packed.blocks);
  while (!glfwWindowShouldClose(window)) {
    int w, h;
    glfwGetFramebufferSize(window, &w, &h);
    view.Draw(camera, w, h);
    glfwSwapBuffers(window);
    glfwWaitEvents();
  }
}
}  // namespace metropolis
