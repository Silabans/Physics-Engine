#include "Slingshot.hpp"
#include "raylib.h"
#include <cmath>


// Slingshot attribute initialization
// (parameter order matches Slingshot.hpp: anchor, force_scalar, max_radius, world_gravity)
Slingshot::Slingshot(Vector2D anchor_pos, float force_scalar, float max_radius, Vector2D world_gravity)
    : anchor(anchor_pos),
    startRadius(30.0f),
    maxRadius(max_radius),
    launchForceScalar(force_scalar),
    gravity(world_gravity),
    state(SlingshotState::IDLE),
    birdPos(anchor_pos),
    activeBirdBody(nullptr),
    cooldownMax(3.0f), // hard cap on how long the spent bird stays rolling on screen
    cooldownTimer(0.0f) {}


// Back to IDLE with no active bird (used by Game::Reset on level restart)
void Slingshot::Reset() {
    state = SlingshotState::IDLE;
    activeBirdBody = nullptr;
    birdPos = anchor;
    cooldownTimer = 0.0f;
}


//  Update the state machine of the slingshot
void Slingshot::Update(PhysicsWorld& world, float dt) {
    Vector2 rayMouse = GetMousePosition();
    Vector2D mousePos { rayMouse.x, rayMouse.y };

    switch (state) {
        case SlingshotState::IDLE: {
            birdPos = anchor;

            if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                Vector2D diff = anchor - mousePos;
                if (diff.x * diff.x + diff.y * diff.y <= (startRadius * startRadius)) {
                    state = SlingshotState::DRAGGING;
                }
            }
            break;
        }

        case SlingshotState::DRAGGING: {
            Vector2D dragVector = mousePos - anchor;
            float dragDist = std::sqrt(dragVector.x * dragVector.x + dragVector.y * dragVector.y);

            if (dragDist > maxRadius) {
                birdPos = anchor + (normalized(dragVector) * maxRadius);
            } else {
                birdPos = mousePos;
            }

            if (IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) {
                // Launch from the CLAMPED band position (birdPos), not the raw mouse position:
                // dragging past maxRadius must not grant extra impulse, and the preview
                // already simulates from birdPos - so this keeps dots and flight identical.
                Vector2D displacement = anchor - birdPos;
                Vector2D launchVel = displacement * launchForceScalar;

                // the game layer owns the spawned bird (tracking, rendering, culling);
                // the direct world.CreateCircle below is only a standalone fallback
                if (spawnBird) {
                    activeBirdBody = spawnBird(birdPos, launchVel);
                }
                else {
                    float birdRadius = 15.0f;
                    float birdMass = 5.0f;
                    activeBirdBody = world.CreateCircle(birdPos, launchVel, birdRadius, birdMass);
                }

                state = SlingshotState::LAUNCHED;
                cooldownTimer = 0.0f;
            }
            break;
        }

        case SlingshotState::LAUNCHED: {
            cooldownTimer += dt;

            bool birdStopped = false;
            if (activeBirdBody) {
                if (activeBirdBody->isMarkedForDestruction()) {
                    // bird was culled/destroyed by the game layer -> end the turn early
                    // (the body is still alive here; PhysicsWorld only purges at the end of Step)
                    birdStopped = true;
                }
                Vector2D vel = activeBirdBody->getVelocity();
                float speedSquared = vel.x * vel.x + vel.y * vel.y;
                // essentially stopped (below ~20 px/s) at least 1.5s after launch -> turn over
                if (speedSquared < 400.0f && cooldownTimer > 1.5f) {
                    birdStopped = true;
                }
            }

            // If the bird has stopped or the cooldown threshold has been surpassed,
            // end the cooldown period
            if (birdStopped || cooldownTimer >= cooldownMax) {
                if (birdRetired && activeBirdBody != nullptr) {
                    // hand the spent bird back to the game layer (destroyed + bookkeeping)
                    // while it is still alive - purging happens at the end of the next Step
                    birdRetired(activeBirdBody);
                }
                state = SlingshotState::COOLDOWN;
            }
            break;
        }

        case SlingshotState::COOLDOWN: {
            // Reset the slingshot for the next launch
            activeBirdBody = nullptr;
            birdPos = anchor;
            state = SlingshotState::IDLE;
        }
        break;
    }
}


// Draw the slingshot's base and band, alongside the preview of the bird
void Slingshot::Draw() {
    if (state == SlingshotState::DRAGGING || state == SlingshotState::IDLE) {
        // Draw Back Elastic Band
        DrawLineEx({ anchor.x - 10.0f, anchor.y }, { birdPos.x, birdPos.y }, 5.0f, BEIGE);

        // Draw Front Elastic Band
        DrawLineEx({ anchor.x + 10.0f, anchor.y }, { birdPos.x, birdPos.y }, 6.0f, BROWN);

        // Draw Bird preview while dragging
        DrawCircle((int)(birdPos.x), (int)(birdPos.y), 15.0f, RED);
    }

    if (state == SlingshotState::DRAGGING) {
        Vector2D displacement = anchor - birdPos;
        Vector2D simVel = displacement * launchForceScalar;
        Vector2D simPos = birdPos;

        // Simulate the exact same integration the engine uses (semi-implicit Euler at the
        // world's solver substep dt/2, no drag) so the dots match the real flight precisely.
        const float simDt = 0.005f;  // dt/2: the engine solver now runs 2 substeps per frame
        const int simSteps = 200;    // ~1 second of predicted flight
        for (int i = 1; i <= simSteps; ++i) {
            simVel = simVel + gravity * simDt;
            simPos = simPos + simVel * simDt;
            if (i % 14 == 0) {
                DrawCircle((int)simPos.x, (int)simPos.y, 3.0f, RAYWHITE);
            }
        }
    }

    DrawRectangle((int)(anchor.x - 5.0f), (int)(anchor.y), 10, 50, DARKBROWN);
}
