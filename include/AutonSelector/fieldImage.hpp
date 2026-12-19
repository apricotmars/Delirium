#pragma once
#include <cstdint>

// The Override field picture for the brain screen (data in src/AutonSelector/fieldImage.cpp).
// Returns the field as size x size pixels (0xAARRGGBB, row by row from the top-left corner), or nullptr
// for a size it can't make. 232 is stored; smaller sizes are shrunk from it the first time they're asked for.
const uint32_t* fieldImagePixels(int size);
