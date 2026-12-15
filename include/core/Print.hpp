#pragma once
#include <string>
#include <string_view>

// Print -- exporting at a paper size: inches and DPI to pixels, and the PNG
// pHYs chunk that tells other programs (and printers) the image's DPI, so a
// 12 x 18 in export opens at 12 x 18 in. No GTK; tested headless.
namespace mannequin {

struct Paper {
    std::string_view name;
    double width_in, height_in;   // portrait: width <= height
};
// Art papers and boards first (Bristol pads come in 9x12 to 19x24), then office sizes.
constexpr Paper kPapers[] = {
    {"9 × 12 in", 9, 12},      {"11 × 14 in", 11, 14},          {"11 × 17 in", 11, 17},
    {"12 × 18 in", 12, 18},    {"14 × 17 in", 14, 17},          {"18 × 24 in", 18, 24},
    {"19 × 24 in", 19, 24},    {"Letter, 8.5 × 11 in", 8.5, 11}, {"Tabloid, 11 × 17 in", 11, 17},
    {"A4", 210 / 25.4, 297 / 25.4}, {"A3", 297 / 25.4, 420 / 25.4},
};
constexpr int kDefaultPaper = 3;   // 12 x 18 in
constexpr int kPrintDpis[] = {150, 200, 300, 400, 600};
constexpr int kDefaultDpi = 2;     // 300

struct PrintPixels {
    int width = 0, height = 0;
};
// Pixels for a paper at `dpi`, landscape swaps the sides. Rounded to the
// nearest pixel; 0 x 0 for a bad size or DPI.
PrintPixels print_pixels(const Paper& paper, bool landscape, int dpi);
// The paper's width / height as printed.
double paper_aspect(const Paper& paper, bool landscape);

// The CRC-32 PNG uses (ISO 3309 / zlib), over `data`.
unsigned crc32(std::string_view data);
// `png` with its pHYs chunk set to `dpi` (pixels per metre, as PNG stores
// it), inserted after IHDR or replacing one already there. Returns `png`
// unchanged when it isn't a PNG.
std::string png_with_dpi(std::string png, int dpi);
// The DPI a PNG's pHYs chunk records, 0 when it has none.
int png_dpi(std::string_view png);

}  // namespace mannequin
