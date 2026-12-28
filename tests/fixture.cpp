#include <filesystem>
#include <fstream>
#include <string>
// Uniform synthetic RGB and validity images. Odd dimensions test edge tiles.
constexpr unsigned char color[] = {
    137, 80, 78,  71,  13, 10,  26, 10,  0,   0,   0,   13, 73,  72,  68,  82,
    0,   0,  0,   17,  0,  0,   0,  17,  8,   2,   0,   0,  0,   180, 15,  208,
    173, 0,  0,   0,   23, 73,  68, 65,  84,  120, 156, 99, 40,  112, 208, 32,
    21,  49, 140, 234, 25, 213, 51, 170, 135, 108, 61,  0,  112, 87,  243, 217,
    132, 97, 172, 240, 0,  0,   0,  0,   73,  69,  78,  68, 174, 66,  96,  130};
constexpr unsigned char mask[] = {
    137, 80,  78, 71, 13, 10,  26,  10, 0,  0,  0,   13,  73,  72,  68,
    82,  0,   0,  0,  17, 0,   0,   0,  17, 8,  0,   0,   0,   0,   30,
    6,   24,  38, 0,  0,  0,   17,  73, 68, 65, 84,  120, 156, 99,  248,
    143, 14,  24, 70, 69, 240, 138, 0,  0,  23, 141, 31,  239, 144, 144,
    178, 254, 0,  0,  0,  0,   73,  69, 78, 68, 174, 66,  96,  130};
int main() {
  namespace fs = std::filesystem;
  fs::create_directories("rig/sparse/0");
  fs::create_directories("rig/images/cam0");
  fs::create_directories("rig/masks/cam0");
  std::ofstream("rig/sparse/0/cameras.txt")
      << "1 PINHOLE 17 17 16 16 8.5 8.5\n";
  std::ofstream points("rig/sparse/0/points3D.txt");
  for (int i = 0; i < 25; i++)
    points << i + 1 << " " << (i % 5 - 2) * .45 << " " << (i / 5 - 2) * .45
           << " 2 120 120 120 0\n";
  std::ofstream imgs("rig/sparse/0/images.txt");
  for (int i = 0; i < 3; i++) {
    std::string name = std::string("cam0/") + (i == 2 ? "eval-" : "train-") +
                       "frame-" + std::to_string(i) + ".png";
    imgs << i + 1 << " 1 0 0 0 " << (i - 1) * .03 << " 0 0 1 " << name
         << "\n\n";
    std::ofstream("rig/images/" + name, std::ios::binary)
        .write((const char *)color, sizeof color);
    std::ofstream("rig/masks/" + name, std::ios::binary)
        .write((const char *)mask, sizeof mask);
  }
}
