#include "vsg.h"
#include "voxengine/renderer/show.h"

#include <fstream>
#include <iostream>
#include <string>

namespace {
using veng::renderer::detail::Selection;
constexpr const char* usage =
    "Usage: voxengine_renderer FILE.vsg [--field NAME] (--iso LEVEL | --mask | --label ID | "
    "--palette)\n"
    "       voxengine_renderer FILE.vsg --compare BEFORE AFTER (--iso LEVEL | --mask | --label ID | "
    "--palette)\n"
    "       voxengine_renderer FILE.vsg --list\n"
    "  --iso LEVEL   Values below LEVEL are solid\n"
    "  --mask        Nonzero samples are solid\n"
    "  --palette     Color uint8 labels using palette.rgb8 metadata\n"
    "  --label ID    Select one integer label\n";

Selection Parse(int argc, char** argv) {
  if (argc == 3 && std::string(argv[2]) == "--mask") return {Selection::Mask};
  if (argc != 4) throw std::invalid_argument(usage);
  const std::string mode = argv[2], argument = argv[3];
  if (mode != "--iso" && mode != "--label") throw std::invalid_argument(usage);
  std::size_t end = 0;
  double value;
  try {
    value = std::stod(argument, &end);
  } catch (const std::logic_error&) {
    throw std::invalid_argument(usage);
  }
  if (end != argument.size() || !std::isfinite(value) ||
      (mode == "--label" && std::trunc(value) != value))
    throw std::invalid_argument(usage);
  return {mode == "--iso" ? Selection::Iso : Selection::Label, value};
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc == 2 && std::string(argv[1]) == "--help") {
      std::cout << usage;
      return 0;
    }
    if (argc < 3) throw std::invalid_argument(usage);
    auto input = std::make_shared<std::ifstream>(argv[1], std::ios::binary);
    if (!*input) throw std::runtime_error("Cannot open input file");
    const auto volume = veng::OpenVolume(input);
    const auto names = volume.FieldNames();
    if (argc == 3 && std::string(argv[2]) == "--list") {
      for (const auto& name : names) {
        const auto& info = volume.Info(name);
        std::cout << name << "\t" << info.type << "\t" << info.topology << "\t" << info.blockCount
                  << " blocks\t side " << volume.Topology(info.topology).blockSide << "\n";
      }
      return 0;
    }
    const std::string mode = argv[2];
    const bool compare = mode == "--compare";
    const int skip = compare ? 3 : mode == "--field" ? 2 : 0;
    if (argc < 3 + skip) throw std::invalid_argument(usage);
    if (!skip && names.size() != 1)
      throw std::invalid_argument("Select a field with --field NAME. Use --list to see fields.");
    const std::string name = skip ? argv[3] : names.front();
    const auto layoutOf = [&](const std::string& field) -> const veng::VolumeTopology3& {
      if (std::find(names.begin(), names.end(), field) == names.end())
        throw std::invalid_argument("Unknown VSG1 field: " + field);
      return volume.Topology(volume.Info(field).topology);
    };
    const auto& layout = layoutOf(name);
    std::string title = "VoxEngine / " + name;
    if (compare) {
      veng::renderer::detail::CheckAlignment(layout, layoutOf(argv[4]));
      title += std::string(" -> ") + argv[4];
    }
    const veng::renderer::Options options{title, true, layout.transform};
    if (argc == skip + 3 && std::string(argv[skip + 2]) == "--palette") {
      const auto colors = volume.metadata.find("palette.rgb8");
      if (colors == volume.metadata.end())
        throw std::invalid_argument("Missing palette.rgb8 metadata");
      const auto grid = volume.LoadGrid<uint8_t>(name);
      if (compare)
        veng::renderer::CompareLabels(grid, volume.LoadGrid<uint8_t>(argv[4]), colors->second,
                                      options);
      else
        veng::renderer::ShowLabels(grid, colors->second, options);
    } else {
      const auto selection = Parse(argc - skip, argv + skip);
      const auto read = [&](const std::string& field) {
        return veng::renderer::detail::ReadDisplayGrid(volume, field, selection);
      };
      const auto grid = read(name);
      if (compare)
        veng::renderer::Compare(grid, read(argv[4]), options);
      else
        veng::renderer::Show(grid, options);
    }
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
