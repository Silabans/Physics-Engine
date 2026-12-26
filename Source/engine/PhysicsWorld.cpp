#include "PhysicsWorld.hpp"
#include "Collision.hpp"
#include <algorithm>

PhysicsWorld::PhysicsWorld(Vector2D gravity) : m_gravity(gravity) {}

RigidBody* PhysicsWorld::CreateBox(Vector2D position, Vector2D vel, float width, float height, float mass, float angle) {
    auto shape = std::make_unique<Box>(width, height, angle);
    auto body = std::make_unique<RigidBody>(position.x, position.y, mass, std::move(shape));
    body->setVelocity(vel);

    RigidBody* rawPtr = body.get(); // get the raw pointer to the body
    m_bodies.push_back(std::move(body));
    return rawPtr;
}

RigidBody* PhysicsWorld::CreateCircle(Vector2D position, Vector2D vel, float radius, float mass) {
    auto shape = std::make_unique<Circle>(radius);
    auto body = std::make_unique<RigidBody>(position.x, position.y, mass, std::move(shape));
    body->setVelocity(vel);

    RigidBody* rawPtr = body.get();
    m_bodies.push_back(std::move(body));
    return rawPtr;
}

// Flags a body for destruction; it is actually erased at the end of the next Step.
// This keeps the raw pointers held by the game layer (GameObject::body) valid while a step runs,
// and guarantees no dangling pointer can be dereferenced by an in-progress collision resolution.
void PhysicsWorld::DestroyBody(RigidBody* body) {
    if (body != nullptr) body->markForDestruction();
}

void PhysicsWorld::Clear() {
    m_bodies.clear();
}

// Erases every body flagged with markForDestruction
void PhysicsWorld::PurgeMarkedBodies() {
    m_bodies.erase(
        std::remove_if(m_bodies.begin(), m_bodies.end(),
            [](const std::shared_ptr<RigidBody>& body) { return body->isMarkedForDestruction(); }),
        m_bodies.end()
    );
}

void PhysicsWorld::Step(float dt, int fps) {
    m_collisionEvents.clear(); // fresh contact report for this step

    // apply gravity as an external force on every dynamic body
    for (auto& body : m_bodies) {
        if (body->getInverseMass() > 0.0f) {
            body->add_forces(m_gravity * body->getMass());
        }
    }

    // Pairwise collision resolution.
    // Brute force with a bounding-radius early-out: correct for MVP body counts (< 100) and,
    // unlike the point-based QuadTree query used previously, it cannot miss long bodies.
    // (A QuadTree storing AABBs instead of points can replace this once body counts grow.)
    const int count = static_cast<int>(m_bodies.size());
    for (int iter = 0; iter < m_impulseIterations; ++iter) {
        for (int i = 0; i < count; ++i) {
            for (int j = i + 1; j < count; ++j) {
                RigidBody& a = *m_bodies[i];
                RigidBody& b = *m_bodies[j];

                if (a.isMarkedForDestruction() || b.isMarkedForDestruction()) continue;
                if (a.getIsSleeping() && b.getIsSleeping()) continue; // resting islands stay frozen

                // cheap early-out: skip pairs whose bounding circles cannot possibly touch
                Vector2D delta = a.getPosition() - b.getPosition();
                float boundSum = a.getBoundingRadius() + b.getBoundingRadius();
                if (dot(delta, delta) > Vector2D::squaring(boundSum)) continue;

                Collision::ResolvePair(a, b, m_collisionEvents);
            }
        }
    }

    // integrate forces into velocities, then velocities into positions
    for (auto& body : m_bodies) {
        body->calculate_velocity(dt);
        body->integrate_pos(dt, fps);
        body->reset_forces();
    }

    // bodies flagged for destruction are removed only after the step is fully resolved
    PurgeMarkedBodies();
}
