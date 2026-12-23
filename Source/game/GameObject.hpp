#pragma once
#include "rigidbody.hpp"
#include "raylib.h"


struct GameObject {
    RigidBody* body;
    Color color;
    float health;

    GameObject(RigidBody* b, Color c, float hp) 
        : body(b), color(c), health(hp) {}
}; 