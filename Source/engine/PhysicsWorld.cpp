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
//
// The neighbour wake happens HERE, at mark time, because the dying body's touchedBodies list
// still holds the contacts of the last completed Step. By the time PurgeMarkedBodies runs, the
// dying body has already been skipped by the solver for a full Step, so its list has been
// cleared and the wake information would be lost.
void PhysicsWorld::DestroyBody(RigidBody* body) {
    if (body == nullptr || body->isMarkedForDestruction()) return; // idempotent

    body->markForDestruction();

    // wake everything that was resting on / touching the dying body
    for (RigidBody* neighbour : body->getTouchedBodies()) {
        if (neighbour != nullptr && !neighbour->isMarkedForDestruction()) {
            neighbour->wake();
        }
    }
}

void PhysicsWorld::Clear() {
    m_bodies.clear();
}

// Erases every body flagged with markForDestruction.
// (Neighbour waking happens in DestroyBody at mark time - see the comment there.)
void PhysicsWorld::PurgeMarkedBodies() {
    m_bodies.erase(
        std::remove_if(m_bodies.begin(), m_bodies.end(),
            [](const std::shared_ptr<RigidBody>& body) { return body->isMarkedForDestruction(); }),
        m_bodies.end()
    );
}

void PhysicsWorld::Step(float dt, int fps) {
    m_collisionEvents.clear(); // fresh contact report for this step

    // Solver substepping: the whole gravity -> velocity -> solve -> integrate sequence
    // runs twice at dt/2. Halving the per-substep motion halves rotational tunnelling
    // (tipping/spinning bodies can no longer skip through thin geometry in one solve),
    // and each solve sees a smaller penetration error, which makes the Baumgarte bias
    // more accurate. Cost is 2x the solver+integration, trivial at MVP body counts.
    const int SUBSTEPS = 2;
    const float subDt = dt / static_cast<float>(SUBSTEPS);

    for (int sub = 0; sub < SUBSTEPS; ++sub) {
        for (auto& body : m_bodies) body->clearContacts();

        // apply gravity as an external force on every dynamic body
        for (auto& body : m_bodies) {
            if (body->getInverseMass() > 0.0f) {
                body->add_forces(m_gravity * body->getMass());
            }
        }

        // integrate forces into velocities BEFORE solving, so the solver sees this step's
        // gravity. Writing gravity after the solve (the old order) left every resting body
        // carrying ~9px/s of unwritten gravity into the next solve - the source of the
        // contact micro-jitter that kept towers creeping and stopped them from ever sleeping.
        for (auto& body : m_bodies) {
            body->calculate_velocity(subDt);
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

                    // cheap early-out: skip pairs whose bounding circles cannot possibly touch.
                    // MUST run before the sleeping check - otherwise distant sleeping bodies
                    // would mark each other as "contacts" and the lost-support wake below
                    // would never fire (this was the floating-pig bug).
                    Vector2D delta = a.getPosition() - b.getPosition();
                    float boundSum = a.getBoundingRadius() + b.getBoundingRadius();
                    if (dot(delta, delta) > Vector2D::squaring(boundSum)) continue;

                    if (a.getIsSleeping() && b.getIsSleeping()) {
                        // resting islands: both frozen, within contact range, and they were
                        // touching when they fell asleep - counts as mutual support, so neither
                        // may be woken by the lost-support check below. (If their real supports
                        // are destroyed, DestroyBody wakes them via the touchedBodies list.)
                        a.markContact(&b);
                        b.markContact(&a);
                        continue;
                    }

                    Collision::ResolvePair(a, b, m_collisionEvents, subDt);
                }
            }
        }

        // wake any sleeping body that recorded zero contacts this substep - its support has
        // vanished (e.g. the block under it was knocked away), so gravity must act on it again.
        // (The sleep branch zeroes velocity every substep, so without this a floating sleeper
        // could never build up the speed needed to hit the normal wake threshold.)
        for (auto& body : m_bodies) {
            if (body->getIsSleeping() && !body->hasContactedThisStep()) {
                body->wake();
            }
        }

        // integrate the (now solved) velocities into positions
        for (auto& body : m_bodies) {
            body->integrate_pos(subDt, fps);
            body->reset_forces();
        }
    }

    // Consolidate events: one entry per body pair per Step, with the summed impulse and the
    // maximum closing speed. Without this, the same contact would be reported once per solver
    // iteration and per substep, massively inflating the game layer's damage.
    if (!m_collisionEvents.empty()) {
        std::vector<CollisionEvent> consolidated;
        consolidated.reserve(m_collisionEvents.size());

        for (const CollisionEvent& ev : m_collisionEvents) {
            bool merged = false;
            for (CollisionEvent& out : consolidated) {
                if ((out.a == ev.a && out.b == ev.b) || (out.a == ev.b && out.b == ev.a)) {
                    out.impulse += ev.impulse;
                    out.impactSpeed = std::max(out.impactSpeed, ev.impactSpeed);
                    merged = true;
                    break;
                }
            }
            if (!merged) consolidated.push_back(ev);
        }

        m_collisionEvents.swap(consolidated);
    }

    // bodies flagged for destruction are removed only after the step is fully resolved
    PurgeMarkedBodies();
}
