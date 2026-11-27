#pragma once
#include <cstdint>

namespace sb {
// Returns 7 rows of a 5-pixel-wide glyph (bit 4 = leftmost pixel), or nullptr if unknown.
const uint8_t* fontGlyph(char c);
}
