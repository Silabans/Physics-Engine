#pragma once
#include "rigidbody.hpp"
#include "Collision.hpp"
#include <vector>
#include <memory>

// A class that handles all physics interactions (impulse collisions, etc)
class PhysicsWorld {
private:
    // inside logic
    std::vector<std::shared_ptr<RigidBody>> m_bodies;
    std::vector<CollisionEvent> m_collisionEvents; // contacts from the last Step (read by the game layer)
    Vector2D m_gravity{0.0f, 900.0f};
    int m_impulseIterations{10};

    // erases bodies flagged with markForDestruction (called at the end of Step)
    void PurgeMarkedBodies();

public:
    PhysicsWorld(Vector2D gravity = {0.0f, 900.0f});
    ~PhysicsWorld() = default;

    // Game management
    RigidBody* CreateCircle(Vector2D position, Vector2D vel, float radius, float mass);
    RigidBody* CreateBox(Vector2D position, Vector2D vel, float width, float height, float mass, float angle);

    void DestroyBody(RigidBody* body);
    void Clear();

    // Advances the simulation every time increment dt, displaying it with the stated fps
    void Step(float dt = 0.01, int fps = 120);

    // Read-only access for the renderer or other game logic loops
    const std::vector<std::shared_ptr<RigidBody>>& GetBodies() const { return m_bodies; }
    const std::vector<CollisionEvent>& GetCollisionEvents() const { return m_collisionEvents; }
    const Vector2D GetGravity() const { return m_gravity; }
};