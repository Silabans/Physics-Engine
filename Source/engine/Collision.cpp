#include "rigidbody.hpp"
#include "Collision.hpp"
#include "Vector2D.hpp"
#include <vector>
#include <algorithm>
#include <cmath>

// shared solver tuning
static constexpr float CORRECTION_SLOP = 0.5f; // penetrations below this are ignored by corrections
static constexpr float BAUMGARTE = 0.2f;       // fraction of penetration baked into the velocity solve


Vector2D Collision::CalculateVrel(const RigidBody& a, const RigidBody& b) {
    Vector2D va = a.getVelocity();
    Vector2D vb = b.getVelocity();

    return va - vb;
}


// true if a world-space point lies inside an oriented box (with a small tolerance),
// used to build the two-point contact manifold for box-box pairs
static bool PointInBox(const Vector2D& p, const Box& box, const Vector2D& centre) {
    std::array<Vector2D, 2> axes = box.get_axes();
    Vector2D d = p - centre;
    float localX = dot(d, axes[0]);
    float localY = dot(d, axes[1]);
    return std::abs(localX) <= box.halfExtents.x + 0.5f && std::abs(localY) <= box.halfExtents.y + 0.5f;
}


void Collision::ResolveCircleCollision(RigidBody& a, RigidBody& b, std::vector<CollisionEvent>& events, float dt) {
    const Circle* circleA = static_cast<const Circle*>(a.getShape());
    const Circle* circleB = static_cast<const Circle*>(b.getShape());

    float ra = circleA->radius;
    float rb = circleB->radius;
    float total_radius = ra + rb;

    float invMassSum = a.getInverseMass() + b.getInverseMass();
    Vector2D a_pos = a.getPosition();
    Vector2D b_pos = b.getPosition();

    Vector2D delta = a_pos - b_pos;
    float square_dist = dot(delta, delta);
    float dist = std::sqrt(square_dist);

    if (square_dist >= Vector2D::squaring(total_radius) || square_dist == 0.0f) return;

    a.markContact(&b);
    b.markContact(&a);

    Vector2D va = a.getVelocity();
    Vector2D vb = b.getVelocity();
    Vector2D vrel = CalculateVrel(a, b);

    Vector2D inverseDist = {(1.0f / dist), (1.0f / dist)};
    Vector2D normal = delta * inverseDist;
    float projectedVel = dot(vrel, normal);

    // if A and B are moving away , skip the impulse resolution 
    if (projectedVel < 0.0f) { 
        // per-body restitution (the bouncier body wins); slow resting contacts don't bounce (prevents jitter)
        float e = std::max(a.getRestitution(), b.getRestitution());
        if (-projectedVel < 30.0f) e = 0.0f;

        // Baumgarte stabilization: bake a fraction of the penetration into the velocity
        // solve so overlapping bodies are actively pushed apart instead of sinking
        float overlap = total_radius - dist;
        float bias = (BAUMGARTE / dt) * std::max(overlap - CORRECTION_SLOP, 0.0f);

        float j = (-(1.0f + e) * projectedVel + bias) / invMassSum; // magnitude of impulse
        Vector2D impulse = normal * j;

        a.setVelocity(va + impulse*a.getInverseMass());
        b.setVelocity(vb - impulse*b.getInverseMass());

        events.push_back({ &a, &b, std::abs(j), -projectedVel }); // impulse + closing speed
    }

    // resolve overlapping circles
    float overlap = total_radius - dist;
    float percent = 0.7f;

    // inverse mass is included to ensure that the distance corrected is inversely 
    // proportional to mass (the larger ball is displaced by a smaller amount)
    Vector2D correction = normal * (overlap / invMassSum) * percent; 
    a.setPosition(a.getPosition() + correction * a.getInverseMass()); // divide back by its mass
    b.setPosition(b.getPosition() - correction * b.getInverseMass());
}

void Collision::ResolveBoxCollision(RigidBody& a, RigidBody& b, SATresult sat, std::vector<CollisionEvent>& events, float dt) {
    if (!sat.collision) return;

    a.markContact(&b);
    b.markContact(&a);

    // cast the shape (box) into actual box instances
    const Box* box_a = static_cast<const Box*>(a.getShape());
    const Box* box_b = static_cast<const Box*>(b.getShape());


    // Find the vertex p of BOTH BOXES (deepest in the box -> lowest dot product value)
    std::array<Vector2D, 4> verts_a = box_a->get_vertices(a.getPosition());
    std::array<Vector2D, 4> verts_b = box_b->get_vertices(b.getPosition());

    Vector2D p = verts_a[0];
    float min_overlap = dot(sat.normal, p);

    for (int i = 1; i < 4; ++i) {
        float overlap = dot(sat.normal, verts_a[i]);
        if (overlap < min_overlap) {
            min_overlap = overlap;
            p = verts_a[i];
        }
    }

    for (int i = 0; i < 4; ++i) {
        float overlap = dot(sat.normal * -1.0f, verts_b[i]); // negative to reverse the direction from BA to AB
        if (overlap < min_overlap) {
            min_overlap = overlap;
            p = verts_b[i];
        }
    }
    

    float totalInverseMass = a.getInverseMass() + b.getInverseMass();

    // early-out using the deepest contact point: if even that point is separating, skip the pair
    {
        Vector2D ra0 = p - a.getPosition();
        Vector2D rb0 = p - b.getPosition();
        Vector2D v_ra0 = cross(ra0, a.getAngularVel()) + a.getVelocity();
        Vector2D v_rb0 = cross(rb0, b.getAngularVel()) + b.getVelocity();
        if (dot(v_ra0 - v_rb0, sat.normal) > 0.0f) return; // moving apart already
    }

    // --- mini contact manifold (up to 4 points) ---
    // Resolving at a single vertex made boxes seesaw around one corner, which is what kept
    // collapsing the towers. Collecting vertices from each box that lie inside the other
    // gives a stable multi-point base (e.g. both plank tops under the beam). With Baumgarte
    // stabilization active, extra points also distribute the push-out across the contact
    // patch, which reduces the chance of a rotating corner tunnelling through thin planks.
    Vector2D contacts[4];
    int contactCount = 0;

    for (const Vector2D& v : verts_a) {
        if (contactCount >= 4) break;
        if (PointInBox(v, *box_b, b.getPosition())) contacts[contactCount++] = v;
    }
    for (const Vector2D& v : verts_b) {
        if (contactCount >= 4) break;
        if (PointInBox(v, *box_a, a.getPosition())) contacts[contactCount++] = v;
    }
    if (contactCount == 0) {
        contacts[0] = p; // fallback: the deepest vertex found by the SAT pass
        contactCount = 1;
    }

    float impulseMagSum = 0.0f;
    float maxImpactSpeed = 0.0f; // fastest closing speed across the contact points

    for (int ci = 0; ci < contactCount; ++ci) {
        const Vector2D& c = contacts[ci];

        // Lever from the body centres to this contact point
        Vector2D ra = c - a.getPosition();
        Vector2D rb = c - b.getPosition();

        // contact point velocity = linear + rotational contribution (v = w x r)
        Vector2D v_ra = cross(ra, a.getAngularVel()) + a.getVelocity();
        Vector2D v_rb = cross(rb, b.getAngularVel()) + b.getVelocity();
        Vector2D vrel = v_ra - v_rb;

        float projected_speed = dot(vrel, sat.normal);
        if (projected_speed >= 0.0f) continue; // this contact is already separating

        float ra_cross_normal = cross(ra, sat.normal);
        float rb_cross_normal = cross(rb, sat.normal);
        float inverseMassSum = totalInverseMass
            + Vector2D::squaring(ra_cross_normal) * a.getInverseInertia()
            + Vector2D::squaring(rb_cross_normal) * b.getInverseInertia();
        if (inverseMassSum <= 0.0001f) continue; // prevents Zero Division Error

        // restitution from the bodies' materials; slow resting contacts don't bounce (keeps stacks stable)
        float e = std::max(a.getRestitution(), b.getRestitution());
        if (-projected_speed < 40.0f) e = 0.0f;

        // Baumgarte stabilization: bake a fraction of the penetration into the velocity
        // solve so rotating/tipping bodies are actively pushed out instead of clipping
        // through thin planks (the saw-tooth "beam clips through pillar" failure mode)
        float bias = (BAUMGARTE / dt) * std::max(sat.overlap_depth - CORRECTION_SLOP, 0.0f);

        // split the impulse across the contact points so two-point contacts do not over-correct
        float j = (-(1.0f + e) * projected_speed + bias) / inverseMassSum / contactCount;
        Vector2D impulse = sat.normal * j; // j in the direction of the normal
        impulseMagSum += std::abs(j);
        maxImpactSpeed = std::max(maxImpactSpeed, -projected_speed);

        // updating velocity and angular velocity
        a.setVelocity(a.getVelocity() + impulse * a.getInverseMass());
        a.setAngularVel(a.getAngularVel() + cross(ra, impulse) * a.getInverseInertia());

        b.setVelocity(b.getVelocity() - impulse * b.getInverseMass());
        b.setAngularVel(b.getAngularVel() - cross(rb, impulse) * b.getInverseInertia());

        // --- Friction impulse (along the tangent), clamped by Coulomb's law: |jt| <= mu * |j| ---
        // Without this, boxes slide like ice and towers cannot stack stably.
        Vector2D tangent = vrel - sat.normal * projected_speed; // vrel minus its normal component
        float tangentLen = std::sqrt(dot(tangent, tangent));
        if (tangentLen > 0.01f) {
            tangent = tangent / tangentLen;

            float ra_cross_t = cross(ra, tangent);
            float rb_cross_t = cross(rb, tangent);
            float inverseMassSumT = totalInverseMass
                + Vector2D::squaring(ra_cross_t) * a.getInverseInertia()
                + Vector2D::squaring(rb_cross_t) * b.getInverseInertia();

            float jt = -dot(vrel, tangent) / inverseMassSumT / contactCount;
            float mu = (a.getFriction() + b.getFriction()) * 0.5f;
            float maxFriction = mu * std::abs(j);
            jt = std::clamp(jt, -maxFriction, maxFriction);

            Vector2D frictionImpulse = tangent * jt;

            a.setVelocity(a.getVelocity() + frictionImpulse * a.getInverseMass());
            a.setAngularVel(a.getAngularVel() + cross(ra, frictionImpulse) * a.getInverseInertia());

            b.setVelocity(b.getVelocity() - frictionImpulse * b.getInverseMass());
            b.setAngularVel(b.getAngularVel() - cross(rb, frictionImpulse) * b.getInverseInertia());
        }
    }

    if (impulseMagSum > 0.0f) {
        events.push_back({ &a, &b, impulseMagSum, maxImpactSpeed }); // impulse + closing speed
    }

    // positional correction pass (with slop) - kept gentle because Baumgarte already
    // actively pushes penetrations out during the velocity solve (jitter/float fix)
    float max_correction = 6.0f; // preventing weird teleportation
    float corrected_depth = std::min(std::max(sat.overlap_depth - CORRECTION_SLOP, 0.0f), max_correction);

    float percentage_change = 0.2f;
    if (totalInverseMass > 0.0f && corrected_depth > 0.0f) {
        // large total mass and overlap depth -> larger correction,
        Vector2D correction = sat.normal * ((corrected_depth / totalInverseMass) * percentage_change);

        // the heavier object will be displaced less (more inertia)
        a.setPosition(a.getPosition() + correction * a.getInverseMass());
        b.setPosition(b.getPosition() - correction * b.getInverseMass());
    }

}

void Collision::ResolveBoxCircleCollision(RigidBody& a, RigidBody& b, std::vector<CollisionEvent>& events, float dt) {
    const Box* box = static_cast<const Box*>(a.getShape());
    const Circle* circle = static_cast<const Circle*>(b.getShape());

    // we need to transform into the box local space/xy graph (from the world space)
    // => This is to ensure that the relative position between the box and the circle when the box is "unrotated" to be made upright
    // why do we need the box to be upright? It is so that we can use halfExtents x and y to gauge whether the circle is overlapping
    // with the box or not, and to find the point where the circle and box are overlapping

    Vector2D d_world = b.getPosition() - a.getPosition();
    // Vector AB => first step: translation (taking the centre of the box A as the local origin)

    std::array<Vector2D, 2> axes = box->get_axes();
    float localX = dot(d_world, axes[0]);
    float localY = dot(d_world, axes[1]);
    //2nd step: x_local = dx*cos(t) + dysin(t) || y_local = -dx*sin(t) + dy*cos(t)

    Vector2D halfExtents = box->halfExtents;

    // Let p be the point of contact between the two bodies
    // if the localX is within the horizontal length of the box, the contact is on a horizontal surface
    // if localX lies beyond, the contact is on a corner (which is halfExtent.x distance away from the box's centre)
    float px = std::clamp(localX, -halfExtents.x, halfExtents.x);
    float py = std::clamp(localY, -halfExtents.y, halfExtents.y);

    // if the bodies aren't colliding, skip
    float dx = localX - px; // x distance from contact point to circle's centre
    float dy = localY - py;
    if (dy*dy + dx*dx > Vector2D::squaring(circle->radius)) return;

    a.markContact(&b);
    b.markContact(&a);
    
    // transforming these coordinates back to the world space
    Vector2D world_p = a.getPosition() + axes[0]*px + axes[1]*py;
    Vector2D delta = b.getPosition() - world_p;

    float squaredist = dot(delta, delta);
    float dist = std::sqrt(squaredist); // distance from circle centre to point of contact

    Vector2D normal;
    if (dist > 0.0001f) {
        normal = delta*(1.0f / dist);
    } else {
        normal = axes[1]; // axis to default to when circle centre penetrates deep (near box's centre)
        dist = 0.0001f;
    }


    Vector2D local_contact = world_p - a.getPosition(); // vector from box centre to contact point
    Vector2D va = a.getVelocity() + cross(local_contact, a.getAngularVel());
    Vector2D vb = b.getVelocity();
    Vector2D vrel = vb - va; 
    float projected_speed = dot(vrel, normal);

    if (projected_speed >= 0.0f) return; // already moving apart

    float normal_cross_product = cross(local_contact, normal);
    float rotational_inertia_a = a.getInverseInertia() * Vector2D::squaring(normal_cross_product);
    float inverseMassSum = b.getInverseMass() + a.getInverseMass() + rotational_inertia_a;

    if (inverseMassSum <= 0.0001f) return; // two static objects

    // restitution from the bodies' materials; slow resting contacts don't bounce (keeps stacks stable)
    float e = std::max(a.getRestitution(), b.getRestitution());
    if (-projected_speed < 40.0f) e = 0.0f;

    // calculating impulse (Baumgarte stabilization pushes penetrations out during the solve)
    float penetration = circle->radius - dist;
    float bias = (BAUMGARTE / dt) * std::max(penetration - CORRECTION_SLOP, 0.0f);
    float j = (-(1.0f + e) * projected_speed + bias) / inverseMassSum;
    Vector2D impulse = normal * j; // gives direction (along the normal)

    a.setVelocity(a.getVelocity() - impulse * a.getInverseMass());
    a.setAngularVel(a.getAngularVel() - cross(local_contact, impulse) * a.getInverseInertia());

    b.setVelocity(b.getVelocity() + impulse * b.getInverseMass());

    events.push_back({ &a, &b, std::abs(j), -projected_speed }); // impulse + closing speed

    // --- Friction impulse (along the tangent), clamped by Coulomb's law: |jt| <= mu * |j| ---
    Vector2D tangent = vrel - normal * projected_speed;
    float tangentLen = std::sqrt(dot(tangent, tangent));
    if (tangentLen > 0.01f) {
        tangent = tangent / tangentLen;

        float contact_cross_t = cross(local_contact, tangent);
        float inverseMassSumT = b.getInverseMass() + a.getInverseMass() + a.getInverseInertia() * Vector2D::squaring(contact_cross_t);

        float jt = -dot(vrel, tangent) / inverseMassSumT;
        float mu = (a.getFriction() + b.getFriction()) * 0.5f;
        float maxFriction = mu * std::abs(j);
        jt = std::clamp(jt, -maxFriction, maxFriction);

        Vector2D frictionImpulse = tangent * jt;

        a.setVelocity(a.getVelocity() - frictionImpulse * a.getInverseMass());
        a.setAngularVel(a.getAngularVel() - cross(local_contact, frictionImpulse) * a.getInverseInertia());

        b.setVelocity(b.getVelocity() + frictionImpulse * b.getInverseMass());
    }

    // spatial/overlap correction (with slop - see ResolveBoxCollision)
    float percentage_change = 0.2f;
    float totalInverseMass = a.getInverseMass() + b.getInverseMass();

    if (penetration > CORRECTION_SLOP && totalInverseMass > 0.0f) {
        // large total mass and overlap depth -> larger correction,
        Vector2D correction = normal * (((penetration - CORRECTION_SLOP) / totalInverseMass) * percentage_change);

        // the heavier object will be displaced less (more inertia)
        a.setPosition((Vector2D)a.getPosition() - correction * a.getInverseMass()); // a moves in +ve direction -> correction is in the opposite (-ve) direction
        b.setPosition((Vector2D)b.getPosition() + correction * b.getInverseMass());
    }
}


void Collision::ResolvePair(RigidBody& a, RigidBody& b, std::vector<CollisionEvent>& events, float dt) {
    if (&a == &b) return;

    if (a.getShape()->type == ShapeType::CIRCLE && b.getShape()->type == ShapeType::CIRCLE) {
        ResolveCircleCollision(a, b, events, dt);
    }

    if (a.getShape()->type == ShapeType::BOX && b.getShape()->type == ShapeType::BOX) {
        SATresult sat = check_box_collision(a, b);
        ResolveBoxCollision(a, b, sat, events, dt);
    }

    if (a.getShape()->type == ShapeType::BOX && b.getShape()->type == ShapeType::CIRCLE) {
        ResolveBoxCircleCollision(a, b, events, dt);
    }

    else if (a.getShape()->type == ShapeType::CIRCLE && b.getShape()->type == ShapeType::BOX) {
        ResolveBoxCircleCollision(b, a, events, dt); // flip the positions of the arguments
    }
}
