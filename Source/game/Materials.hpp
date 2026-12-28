#pragma once
#include "raylib.h"

// Block material registry
//
// Every destructible structure is built from one of these. The table drives the
// physics (density, restitution, friction), the gameplay (toughness = hp per area)
// and the visuals (colour) from a single place - which also makes it the palette
// data source for the future level editor.

enum class MaterialType {
    WOOD,
    STONE,
    ICE,
    GLASS
};

struct MaterialDef {
    float densityFactor;  // scales the base block density (mass = BASE_BLOCK_DENSITY * factor * w * h)
    float restitution;    // bounciness of the contacts
    float friction;       // surface grip
    float hpPerArea;      // toughness: health = hpPerArea * w * h
    Color color;          // draw colour
    const char* name;     // label for HUD / editor palette
};

// base mass per pixel of block area, before the material density multiplier
static constexpr float BASE_BLOCK_DENSITY = 0.012f;

inline const MaterialDef& GetMaterial(MaterialType type) {
    static const MaterialDef table[] = {
        // density  rest.  frict. hp/area  colour                     name
        { 1.0f,    0.10f, 0.50f, 0.100f,  BROWN,                    "Wood"  }, // WOOD
        { 2.5f,    0.05f, 0.70f, 0.350f,  GRAY,                     "Stone" }, // STONE
        { 0.9f,    0.20f, 0.08f, 0.040f,  SKYBLUE,                  "Ice"   }, // ICE
        { 0.8f,    0.15f, 0.40f, 0.015f,  Fade(RAYWHITE, 0.45f),    "Glass" }, // GLASS
    };
    return table[static_cast<int>(type)];
}