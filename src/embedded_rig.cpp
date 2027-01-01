/** @file embedded_rig.cpp
 * @brief Apply Splatter360's generated rig calibration with COLMAP's scene API.
 * The upstream colmap_exe library excludes the database CLI translation unit.
 */
#include <colmap/scene/rig.h>
#include <iostream>
#include <string_view>

namespace s360 {
int configureEmbeddedRig(int argc, char **argv) {
  if (argc == 2 && std::string_view(argv[1]) == "--help") {
    std::cout << "rig_configurator --database_path FILE --rig_config_path FILE\n";
    return 0;
  }
  if (argc != 5 || std::string_view(argv[1]) != "--database_path" ||
      std::string_view(argv[3]) != "--rig_config_path")
    return 2;
  auto database = colmap::Database::Open(std::filesystem::u8path(argv[2]));
  if (!database) return 5;
  colmap::ApplyRigConfig(colmap::ReadRigConfig(std::filesystem::u8path(argv[4])),
                         *database);
  return 0;
}
} // namespace s360
