#include <cstddef>
#include "game.hpp"
#include "PhysicsWorld.hpp"


Game::Game() {
    world = PhysicsWorld({0.0f, 900.0f});
    qt = QuadTree((AABB){400.0f, 300.0f, 400.0f, 300.0f});
    slingshot = Slingshot({100.0f, 400.0f}, 80.0f, 0.15f);
}



void Game::Update(float dt) {
    if (!isRunning) return;

    slingshot.Update(world, dt);
    world.Step(dt, 120);

    //CleanupDeadBirds();
    CheckWinStatus();
}


void Game::DrawGround() {
    DrawRectangle((int)(400.0f), (int)(100.0f), 800.0f, 100.0f, DARKGRAY);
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
    auto pigShape = std::make_unique<Circle>(30.0f);
    auto pigBody = std::make_unique<RigidBody>(
        pos.x, pos.y, 1.0f, std::move(pigShape), GREEN
    );
    pigBody->setVelocity({0.0f, 0.0f});

    float radius = 15.0f;
    float hp = radius;
    
    RigidBody* pig = world.CreateCircle({pigBody->getPositionX(), pigBody->getPositionY()}, radius, 1.0f);;
    pigs.push_back(GameObject(pig, GREEN, hp));
}

// A pig will be removed the moment its HP is zero
void Game::RemovePig(GameObject* pig) {
    // Do a safety check to see whether the pointer points inside the vector
    if (pig >= pigs.data() && pig < pigs.data() + pigs.size()) {
        // Find the index of the object and erase it
        std::ptrdiff_t index = pig - pigs.data();
        pigs.erase(pigs.begin() + index);
    }
}


void Game::SpawnStructures(Vector2D pos, float h, float w, Color color) {
    object = world.CreateBox({pos.x, pos.y}, {0.0f, 0.0f}, 0.04f * h * w, shape, BROWN);
    structures.push_back(GameObject(object, object->colour));
}

void Game::SpawnDebris(Vector2D pos, float h, float w) {
    // Figure out how to transfer momentum from
    // unbroken structures to its broken constituents (the debris)
    Vector2D vel;
    object = world.CreateBox({pos.x, pos.y}, vel, 0.04f * h * w, shape, BROWN);
    debris.push_back(GameObject(object, object->colour));
}

// Loop through every structure and entity and delete them if their HP reaches zero
void Game::ScanAndRemove() {

}


bool Game::CheckWinStatus() {
    if (birds.size() == 0 && pigs.size() != 0) {
        return false;
    } else if (pigs.size() == 0) {
        return true;
    }
}