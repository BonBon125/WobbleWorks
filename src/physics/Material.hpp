#pragma once
#include "core/Math.hpp"

namespace sb {

enum class MaterialType : int { Wood = 0,
    Rubber,
    Ice,
    Lead,
    Count };

struct Material {
    MaterialType type;
    const char* name;
    float density; // kg per m^2 (2D)
    float restitution; // bounciness 0..1
    float friction;
    Color color;
    Color accent;
};

inline const Material& getMaterial(MaterialType t)
{
    static const Material table[] = {
        { MaterialType::Wood, "WOOD", 0.6f, 0.20f, 0.50f, Color(200, 142, 72), Color(150, 100, 45) },
        { MaterialType::Rubber, "RUBBER", 1.1f, 0.85f, 0.80f, Color(235, 70, 110), Color(255, 160, 190) },
        { MaterialType::Ice, "ICE", 0.9f, 0.05f, 0.02f, Color(170, 225, 250), Color(255, 255, 255) },
        { MaterialType::Lead, "LEAD", 11.0f, 0.05f, 0.40f, Color(95, 100, 115), Color(55, 58, 70) },
    };
    return table[static_cast<int>(t)];
}

} // namespace sb
