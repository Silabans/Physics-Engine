#include <algorithm>
#include <cstddef>
#include <memory>
#include "game.hpp"
#include "PhysicsWorld.hpp"


// Member-initializer list is required: PhysicsWorld, QuadTree and Slingshot have no default constructor
Game::Game()
    : world({0.0f, 900.0f}),
      qt({400.0f, 300.0f, 400.0f, 300.0f}), // covers the whole 800x600 screen
      slingshot({100.0f, 400.0f}, 10.0f, 80.0f) {} // (anchor, force_scalar, max_radius)


void Game::Update(float dt) {
    if (!isRunning) return;

    // cull escaped bodies BEFORE the slingshot/physics run, so destruction flags are
    // set while every raw pointer (e.g. the slingshot's active bird) is still valid
    ScanAndRemove();

    slingshot.Update(world, dt);
    world.Step(dt, 120);

    //CleanupDeadBirds();
}


void Game::DrawGround() {
    // matches the static ground body created in main (centre (400,500), 800x40)
    DrawRectangle(0.0f, 480.0f, 800.0f, 120.0f, DARKGRAY);
}

void Game::DrawStructures() {
    for (const auto& str : structures) {
        const Shape* shape = str.body->getShape();

        if (shape->type == ShapeType::CIRCLE) {
            const Circle* circle = static_cast<const Circle*>(shape);
            DrawCircle(
                (int)str.body->getPositionX(),
                (int)str.body->getPositionY(),
                circle->radius,
                str.color
            );
        }

        else if (shape->type == ShapeType::BOX) {
            const Box* box = static_cast<const Box*>(shape);
            DrawRectanglePro(
                {(int)str.body->getPositionX(), (int)str.body->getPositionY()},
                {box->width / 2, box->height / 2},
                str.body->getAngle(),
                str.color
            );
        }

    }
}

void Game::DrawEntities() {
    for (const auto& p : pigs) {
        const Shape* shape = p.body->getShape();
        const Circle* circle = static_cast<const Circle*>(shape);
        DrawCircle(
            (int)p.body->getPositionX(),
            (int)p.body->getPositionY(),
            circle->radius,
            p.color
        );
    }
    
    for (const auto& b : birds) {
        const Shape* shape = b.body->getShape();
        const Circle* circle = static_cast<const Circle*>(shape);
        DrawCircle(
            (int)b.body->getPositionX(),
            (int)b.body->getPositionY(),
            circle->radius,
            b.color
    );
    }
}


void Game::Draw() {
    BeginDrawing();
    ClearBackground(BLACK);

    DrawGround();
    slingshot.Draw();
    DrawEntities();
    //DrawBirdPreview();

    //DrawUI();

    EndDrawing();
}

// Automatically handled by the Slingshot class instance
void Game::SpawnBird() {
    remainingBirds--;
}


void Game::SpawnPig(Vector2D pos) {
    float radius = 15.0f;

    RigidBody* pig = world.CreateCircle({pos.x, pos.y}, {0.0f, 0.0f}, radius, 1.0f);
    pig->setRestitution(0.3f);
    pig->setFriction(0.5f);

    pigsSpawned = true;

    float hp = radius;
    pigs.push_back(GameObject(pig, GREEN, hp));
}

// Generic erase helper: the physics body is destroyed through the world (deferred),
// while the GameObject wrapper is dropped immediately
static void RemoveGameObjectAt(std::vector<GameObject>& list, GameObject* object) {
    // Do a safety check to see whether the pointer points inside the vector
    if (object >= list.data() && object < list.data() + list.size()) {
        // Find the index of the object and erase it
        std::ptrdiff_t index = object - list.data();
        list.erase(list.begin() + index);
    }
}

// A pig will be removed the moment its HP is zero
void Game::RemovePig(GameObject* pig) {
    RemoveGameObjectAt(pigs, pig);
}

void Game::RemoveBird(GameObject* bird) {
    RemoveGameObjectAt(birds, bird);
}

void Game::RemoveDebris(GameObject* debrisPiece) {
    RemoveGameObjectAt(debris, debrisPiece);
}

void Game::RemoveStructures(GameObject* structure) {
    RemoveGameObjectAt(structures, structure);
}


void Game::SpawnStructures(Vector2D pos, float h, float w, Color color) {
    // density-scaled mass keeps thick blocks heavier than thin ones
    RigidBody* object = world.CreateBox({pos.x, pos.y}, {0.0f, 0.0f}, w, h, 0.012f * w * h, 0.0f);
    object->setRestitution(0.1f); // wood barely bounces
    object->setFriction(0.5f);

    float hp = w * h * 0.1f;
    structures.push_back(GameObject(object, color, hp));
}

void Game::SpawnDebris(Vector2D pos, float h, float w, Color color) {
    // TODO: transfer momentum from the unbroken structure to its broken constituents
    RigidBody* object = world.CreateBox({pos.x, pos.y}, {0.0f, 0.0f}, w, h, 0.012f * w * h, 0.0f);
    object->setRestitution(0.1f);
    object->setFriction(0.5f);

    debris.push_back(GameObject(object, color, w * h * 0.1f));
}

// Cull every body that escaped the level bounds so destroyed bodies cannot accumulate forever
void Game::ScanAndRemove() {
    auto outOfBounds = [](const GameObject& object) {
        Vector2D pos = object.body->getPosition();
        return pos.y > 900.0f || pos.x < -500.0f || pos.x > 1300.0f;
    };

    auto cull = [&](std::vector<GameObject>& list) {
        list.erase(
            std::remove_if(list.begin(), list.end(), [&](const GameObject& object) {
                if (outOfBounds(object)) {
                    world.DestroyBody(object.body); // actual removal is deferred to the end of Step
                    return true;
                }
                return false;
            }),
            list.end()
        );
    };

    cull(birds);
    cull(pigs);
    cull(structures);
    cull(debris);
}


bool Game::CheckWinStatus() {
    // MVP: the level is won once at least one pig has spawned and every pig is gone.
    // (A proper lose state arrives with the Phase 2 bird-lifecycle work.)
    return pigsSpawned && pigs.empty();
}