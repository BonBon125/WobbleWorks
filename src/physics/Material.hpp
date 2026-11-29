#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace phys {

enum class MaterialType : std::uint8_t { Wood = 0,
    Rubber,
    Ice,
    Lead };
inline constexpr int kMaterialCount = 4;

struct MaterialInfo {
    const char* name;
    float density; // kg per m^2 (2D area density)
    float friction; // Coulomb coefficient
    float restitution; // bounciness 0..1
};

inline constexpr std::array<MaterialInfo, kMaterialCount> kMaterials { {
    { "Wood", 1.0f, 0.60f, 0.15f }, // standard weight, barely bounces
    { "Rubber", 1.1f, 0.90f, 0.85f }, // super bouncy
    { "Ice", 0.9f, 0.02f, 0.05f }, // nearly frictionless
    { "Lead", 11.3f, 0.50f, 0.02f }, // really heavy (real lead/water ratio)
} };

constexpr const MaterialInfo& materialInfo(MaterialType t)
{
    return kMaterials[static_cast<std::size_t>(t)];
}

// "min" friction makes ice obviously slippery on anything; "max" restitution
// makes rubber bouncy on anything. Both are kid-obvious rules.
inline float mixFriction(float a, float b) { return std::min(a, b); }
inline float mixRestitution(float a, float b) { return std::max(a, b); }

} // namespace phys
