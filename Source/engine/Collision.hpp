#pragma once
#include "rigidbody.hpp"

// Static dispatcher + impulse resolvers for every shape-pair combination.
// All resolvers expect the SAT/contact data to be up to date for the current step.
class Collision {
private:
    static Vector2D CalculateVrel(const RigidBody& a, const RigidBody& b);
    static void ResolveCircleCollision(RigidBody& a, RigidBody& b);
    static void ResolveBoxCollision(RigidBody& a, RigidBody& b, SATresult sat);
    static void ResolveBoxCircleCollision(RigidBody& a, RigidBody& b);
public:
    static void ResolvePair(RigidBody& a, RigidBody& b);
};