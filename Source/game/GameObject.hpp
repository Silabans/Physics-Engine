#pragma once
#include "rigidbody.hpp"
#include "Materials.hpp"
#include "raylib.h"


struct GameObject {
    RigidBody* body;
    Color color;
    MaterialType material; // WOOD for pigs/birds (they are not material-built blocks)
    float health;

    GameObject(RigidBody* b, Color c, MaterialType m, float hp)
        : body(b), color(c), material(m), health(hp) {}
};