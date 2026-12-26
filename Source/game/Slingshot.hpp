#pragma once
#include "PhysicsWorld.hpp"
#include <functional>

// State Machine for the Drag-and-Launch mechanics of the slingshot
enum class SlingshotState {
    IDLE,
    DRAGGING,
    LAUNCHED,
    COOLDOWN
};


class Slingshot {
private:
    Vector2D anchor; // centre coordinates of the slingshot
    float startRadius;
    float maxRadius; // max stretch distance of the slingshot
    float launchForceScalar; // The scalar multiplier mapping distance of stretch to initial physics impulse
    Vector2D gravity; // world gravity, used by the trajectory preview (must match PhysicsWorld's)

    SlingshotState state;
    Vector2D birdPos;
    RigidBody* activeBirdBody;

    float cooldownMax;
    float cooldownTimer;

    // hooks provided by the game layer so spawned birds are owned/tracked by Game
    std::function<RigidBody*(Vector2D pos, Vector2D vel)> spawnBird;
    std::function<void(RigidBody* bird)> birdRetired;

public:
    Slingshot(Vector2D anchor_pos, float force_scalar, float max_radius = 80.0f,
              Vector2D world_gravity = {0.0f, 1600.0f});

    SlingshotState GetState() { return state; }

    void SetSpawnCallback(std::function<RigidBody*(Vector2D pos, Vector2D vel)> cb) { spawnBird = std::move(cb); }
    void SetBirdRetiredCallback(std::function<void(RigidBody* bird)> cb) { birdRetired = std::move(cb); }

    void Reset(); // back to IDLE with no active bird (used by Game::Reset)

    void Update(PhysicsWorld& world, float dt);
    void Draw(); // Renders the bands and the Bird
};