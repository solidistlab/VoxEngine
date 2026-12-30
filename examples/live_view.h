#pragma once

#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef GL_SILENCE_DEPRECATION
#define GL_SILENCE_DEPRECATION
#endif
#include <GLFW/glfw3.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace demo {
inline std::string Display(double value, int precision = 1, bool scientific = false) {
  std::ostringstream text;
  text << std::uppercase << (scientific ? std::scientific : std::fixed)
       << std::setprecision(precision) << value;
  return text.str();
}

struct Playback {
  bool paused = false, reset = false;
  unsigned pending = 0;
  void Key(int key) {
    if (key == GLFW_KEY_SPACE) {
      paused = !paused;
      pending = 0;
    }
    if (key == GLFW_KEY_N) {
      paused = true;
      ++pending;
    }
    if (key == GLFW_KEY_HOME) {
      reset = true;
      paused = false;
      pending = 0;
    }
  }
  bool Advance() {
    if (!paused) return true;
    if (!pending) return false;
    --pending;
    return true;
  }
};

// Small fixed bitmap alphabet for the two solver panels. No system fonts required.
inline const char* Glyph(char c) {
  static constexpr const char* letters[] = {
      "0E11111F111111", "1E11111E11111E", "0F10101010100F", "1E11111111111E", "1F10101E10101F",
      "1F10101E101010", "0F10101311110F", "1111111F111111", "0E04040404040E", "0702020202120C",
      "11121418141211", "1010101010101F", "111B1515111111", "11191513111111", "0E11111111110E",
      "1E11111E101010", "0E11111115120D", "1E11111E141211", "0F10100E01011E", "1F040404040404",
      "1111111111110E", "11111111110A04", "1111111515150A", "11110A040A1111", "11110A04040404",
      "1F01020408101F"};
  static constexpr const char* digits[] = {
      "0E11131519110E", "040C040404040E", "0E11010204081F", "1E01010E01011E", "02060A121F0202",
      "1F10101E01011E", "0E10101E11110E", "1F010204080808", "0E11110E11110E", "0E11110F01010E"};
  if (c >= 'A' && c <= 'Z') return letters[c - 'A'];
  if (c >= '0' && c <= '9') return digits[c - '0'];
  switch (c) {
    case '.':
      return "00000000000606";
    case '-':
      return "0000001F000000";
    case '+':
      return "0004041F040400";
    case '/':
      return "01010204081010";
    case ':':
      return "00060600060600";
    case '%':
      return "19190204081313";
    default:
      return "00000000000000";
  }
}

struct Panel {
  static constexpr unsigned Text = 0xEFF6FA, Dim = 0x9CB7CB, Accent = 0x5AE2C0, Rule = 0x263C4C;
  static void Rect(double x, double y, double w, double h, unsigned color) {
    glColor3ub(uint8_t(color >> 16), uint8_t(color >> 8), uint8_t(color));
    glVertex2d(x, y);
    glVertex2d(x + w, y);
    glVertex2d(x + w, y + h);
    glVertex2d(x, y + h);
  }
  static void Write(double x, double y, const std::string& text, double size = 2,
                    unsigned color = Text) {
    const auto hex = [](char c) { return c <= '9' ? c - '0' : c - 'A' + 10; };
    for (char c : text) {
      const auto* g = Glyph(c);
      for (int j = 0; j < 7; ++j) {
        const int bits = 16 * hex(g[2 * j]) + hex(g[2 * j + 1]);
        for (int i = 0; i < 5; ++i)
          if (bits & (16 >> i)) Rect(x + size * i, y + size * j, size, size, color);
      }
      x += 6 * size;
    }
  }
  static void Row(int y, const std::string& key, const std::string& value, unsigned color = Text) {
    Write(22, y, key, 2, Dim);
    Write(300 - 12 * double(value.size()), y, value, 2, color);
  }
  static void Chart(const std::string& title, const std::vector<double>& history, double maximum) {
    Write(22, 382, title, 2, Dim);
    for (int i = 0; i <= 4; ++i) Rect(22, 418 + 20 * i, 276, 1, Rule);
    const size_t start = history.size() > 138 ? history.size() - 138 : 0;
    for (size_t i = start; i < history.size(); ++i) {
      const double h = std::clamp(80 * history[i] / maximum, 0., 80.);
      Rect(22 + 2 * double(i - start), 498 - h, 2, h, 0x1B675F);
      Rect(22 + 2 * double(i - start), 496 - h, 2, 3, Accent);
    }
  }
  Panel(int width, int height, const std::string& title, const Playback& play, int step,
        double time) {
    const int left = int(width * (1 - 2. / 7));
    glViewport(left, 0, width - left, height);
    glDisable(GL_LIGHTING);
    glDisable(GL_DEPTH_TEST);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0, 320, 720, 0, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glBegin(GL_QUADS);
    Rect(0, 0, 320, 720, 0x101F2C);
    Rect(0, 0, 1, 720, Rule);
    Write(22, 26, "VOXENGINE", 2, Accent);
    Write(226, 26, play.paused ? "PAUSED" : "SOLVE", 2, play.paused ? 0xFFBF53 : Accent);
    Write(22, 64, title, 3);
    Rect(22, 108, 276, 1, Rule);
    Row(132, "STEP", std::to_string(step));
    Row(162, "SIM TIME", Display(time, 2));
  }
  static void Controls(const std::string& key, const std::string& action) {
    Rect(22, 588, 276, 1, Rule);
    Row(608, "SPACE", "PAUSE / RUN");
    Row(634, "N", "SINGLE STEP");
    Row(660, key, action, Accent);
    Row(686, "HOME", "RESTART");
  }
  ~Panel() { glEnd(); }
};

inline void Record(std::vector<double>& values, double v) {
  if (values.size() >= 138) values.erase(values.begin());
  values.push_back(v);
}
}  // namespace demo
