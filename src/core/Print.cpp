#include "core/Print.hpp"

#include <array>
#include <cmath>
#include <cstdint>

namespace mannequin {

PrintPixels print_pixels(const Paper& paper, bool landscape, int dpi) {
    if (dpi <= 0 || !(paper.width_in > 0) || !(paper.height_in > 0)) return {};
    const double w = landscape ? paper.height_in : paper.width_in;
    const double h = landscape ? paper.width_in : paper.height_in;
    return {int(std::lround(w * dpi)), int(std::lround(h * dpi))};
}

double paper_aspect(const Paper& paper, bool landscape) {
    return landscape ? paper.height_in / paper.width_in : paper.width_in / paper.height_in;
}

namespace {

const std::array<std::uint32_t, 256>& crc_table() {
    static const std::array<std::uint32_t, 256> table = [] {
        std::array<std::uint32_t, 256> t{};
        for (std::uint32_t n = 0; n < 256; ++n) {
            std::uint32_t c = n;
            for (int k = 0; k < 8; ++k) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            t[n] = c;
        }
        return t;
    }();
    return table;
}

std::uint32_t be32(std::string_view s, std::size_t at) {
    return std::uint32_t(std::uint8_t(s[at])) << 24 | std::uint32_t(std::uint8_t(s[at + 1])) << 16 |
           std::uint32_t(std::uint8_t(s[at + 2])) << 8 | std::uint32_t(std::uint8_t(s[at + 3]));
}

void put32(std::string& s, std::uint32_t v) {
    for (int shift = 24; shift >= 0; shift -= 8) s.push_back(char((v >> shift) & 0xFF));
}

constexpr std::string_view kSignature{"\x89PNG\r\n\x1a\n", 8};

}  // namespace

unsigned crc32(std::string_view data) {
    std::uint32_t c = 0xFFFFFFFFu;
    for (char ch : data) c = crc_table()[(c ^ std::uint8_t(ch)) & 0xFF] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

std::string png_with_dpi(std::string png, int dpi) {
    if (dpi <= 0 || png.size() < 8 + 25 || std::string_view(png).substr(0, 8) != kSignature ||
        std::string_view(png).substr(12, 4) != "IHDR")
        return png;
    // The new chunk: 9 bytes of data, pixels per metre both ways, unit metre.
    const std::uint32_t ppm = std::uint32_t(std::lround(dpi / 0.0254));
    std::string body = "pHYs";
    put32(body, ppm);
    put32(body, ppm);
    body.push_back('\x01');
    std::string chunk;
    put32(chunk, 9);
    chunk += body;
    put32(chunk, crc32(body));

    // Drop any pHYs already there, then insert after IHDR.
    std::string out(png.substr(0, 8));
    std::size_t at = 8;
    bool inserted = false;
    while (at + 12 <= png.size()) {
        const std::uint32_t len = be32(png, at);
        if (at + 12 + std::size_t(len) > png.size()) return png;   // truncated: leave it alone
        const std::string_view type = std::string_view(png).substr(at + 4, 4);
        if (type != "pHYs") out.append(png, at, 12 + len);
        if (type == "IHDR" && !inserted) {
            out += chunk;
            inserted = true;
        }
        at += 12 + len;
    }
    out.append(png, at, std::string::npos);
    return out;
}

int png_dpi(std::string_view png) {
    if (png.size() < 8 || png.substr(0, 8) != kSignature) return 0;
    std::size_t at = 8;
    while (at + 12 <= png.size()) {
        const std::uint32_t len = be32(png, at);
        if (at + 12 + std::size_t(len) > png.size()) return 0;
        if (png.substr(at + 4, 4) == "pHYs" && len == 9) {
            if (png[at + 16] != 1) return 0;   // unit unknown: an aspect only
            return int(std::lround(be32(png, at + 8) * 0.0254));
        }
        at += 12 + len;
    }
    return 0;
}

}  // namespace mannequin
