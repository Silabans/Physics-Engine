#pragma once
#include "rigidbody.hpp"
#include <vector>

// One collision contact processed during a Step, reported to the game layer so it can
// apply damage. Events are consolidated to one per body pair per Step by PhysicsWorld.
struct CollisionEvent {
    RigidBody* a;
    RigidBody* b;
    float impulse;      // summed normal impulse magnitude for the contact ("hit strength")
    float impactSpeed;  // closing speed at the contact (px/s) - lets the game layer apply
                        // speed-based rules (e.g. pigs die from hard falls regardless of mass)
};

// Static dispatcher + impulse resolvers for every shape-pair combination.
// All resolvers expect the SAT/contact data to be up to date for the current step.
// dt is required by the Baumgarte stabilization term of the contact impulses.
class Collision {
private:
    static Vector2D CalculateVrel(const RigidBody& a, const RigidBody& b);
    static void ResolveCircleCollision(RigidBody& a, RigidBody& b, std::vector<CollisionEvent>& events, float dt);
    static void ResolveBoxCollision(RigidBody& a, RigidBody& b, SATresult sat, std::vector<CollisionEvent>& events, float dt);
    static void ResolveBoxCircleCollision(RigidBody& a, RigidBody& b, std::vector<CollisionEvent>& events, float dt);
public:
    static void ResolvePair(RigidBody& a, RigidBody& b, std::vector<CollisionEvent>& events, float dt);
};