#include "city_view.h"

#include <chrono>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <vector>

int main(int argc, char** argv) try {
  using namespace metropolis;
  const std::string action = argc > 1 ? argv[1] : "";
  const bool open = argc == 3 && action == "--open", save = argc == 3 && action == "--save";
  const bool check = argc == 2 && action == "--check";
  if (argc != 1 && !open && !save && !check) {
    std::cout << "Usage: voxengine_metropolis [--check | --save city.vsg | --open city.vsg]\n";
    return action == "--help" ? 0 : 2;
  }
  auto prepare = [&] {
    const auto start = std::chrono::steady_clock::now();
    std::stringstream file;
    if (!open) {
      veng::WriteVolume(file, City().Build());
      std::cout << "VSG1 " << file.tellp() << " bytes\n";
    }
    std::ifstream input;
    if (open) {
      input.open(argv[2], std::ios::binary);
      if (!input) throw std::runtime_error("Cannot open city file");
    }
    const auto volume = open ? veng::ReadVolume(input) : veng::ReadVolume(file);
    Packed packed(volume);
    packed.Verify(volume);
    std::cout << "Verified in "
              << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()
              << " s\n";
    if (save) {
      std::ofstream out(argv[2], std::ios::binary);
      out.exceptions(std::ios::badbit | std::ios::failbit);
      file.seekg(0);
      out << file.rdbuf();
      out.close();
    }
    return packed;
  };
  auto packed = prepare();
  if (!check && !save) ShowCity(packed);
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
