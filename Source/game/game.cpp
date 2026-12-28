#include <algorithm>
#include <cstddef>
#include <memory>
#include "game.hpp"
#include "PhysicsWorld.hpp"


// Member-initializer list is required: PhysicsWorld, QuadTree and Slingshot have no default constructor
Game::Game()
    : world({0.0f, 900.0f}),
      qt({400.0f, 300.0f, 400.0f, 300.0f}), // covers the whole 800x600 screen
      slingshot({100.0f, 400.0f}, 10.0f, 80.0f, {0.0f, 900.0f}) // (anchor, force_scalar, max_radius, gravity)
{
    // the slingshot asks the game layer to spawn / track / retire birds
    slingshot.SetSpawnCallback([this](Vector2D pos, Vector2D vel) {
        return SpawnBird(pos, vel);
    });
    slingshot.SetBirdRetiredCallback([this](RigidBody* bird) {
        RetireBird(bird);
    });

    BuildLevel1();
}


void Game::Update(float dt) {
    if (!isRunning) return;

    // settle window: freshly spawned towers get time to come to rest before damage exists
    if (graceTimer > 0.0f) graceTimer -= dt;

    // cull escaped bodies BEFORE the slingshot/physics run, so destruction flags are
    // set while every raw pointer (e.g. the slingshot's active bird) is still valid
    ScanAndRemove();

    slingshot.Update(world, dt);
    world.Step(dt, 120);

    ProcessDamage(); // consume this step's collision events (damage, deaths, win check)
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

            // Rectangle = {x, y, width, height}; the origin (2nd arg) is the rotation pivot,
            // placed at the body's centre so the box spins around its middle
            DrawRectanglePro(
                {str.body->getPositionX(), str.body->getPositionY(), box->width, box->height},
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

// Called by the Slingshot (via callback) the moment a bird is launched.
// Game owns the bird from here on: rendering, culling and retirement.
RigidBody* Game::SpawnBird(Vector2D pos, Vector2D vel) {
    RigidBody* bird = world.CreateCircle({pos.x, pos.y}, vel, 15.0f, 5.0f);
    bird->setRestitution(0.4f);
    bird->setFriction(0.4f);

    birds.push_back(GameObject(bird, RED, MaterialType::WOOD, 100.0f));
    remainingBirds--;
    return bird;
}

// Called by the Slingshot when the launched bird's turn ends (it stopped / timed out).
// The body is destroyed (deferred) and removed from the tracked list.
void Game::RetireBird(RigidBody* bird) {
    if (bird == nullptr) return;

    world.DestroyBody(bird); // actual removal is deferred to the end of the next Step

    birds.erase(
        std::remove_if(birds.begin(), birds.end(),
            [bird](const GameObject& object) { return object.body == bird; }),
        birds.end()
    );

    // out of birds while pigs remain -> the level is failed
    if (pigsSpawned && !pigs.empty() && remainingBirds <= 0) {
        levelLost = true;
    }
}


void Game::SpawnPig(Vector2D pos) {
    float radius = 15.0f;

    RigidBody* pig = world.CreateCircle({pos.x, pos.y}, {0.0f, 0.0f}, radius, 1.0f);
    pig->setRestitution(0.3f);
    pig->setFriction(0.5f);

    pigsSpawned = true;

    float hp = radius;
    pigs.push_back(GameObject(pig, GREEN, MaterialType::WOOD, hp));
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


void Game::SpawnStructures(Vector2D pos, float h, float w, MaterialType material) {
    const MaterialDef& def = GetMaterial(material);

    // density-scaled mass: heavy materials (stone) build heavier blocks than light ones (ice)
    float mass = BASE_BLOCK_DENSITY * def.densityFactor * w * h;
    RigidBody* object = world.CreateBox({pos.x, pos.y}, {0.0f, 0.0f}, w, h, mass, 0.0f);
    object->setRestitution(def.restitution);
    object->setFriction(def.friction);

    float hp = def.hpPerArea * w * h;
    structures.push_back(GameObject(object, def.color, material, hp));
}

void Game::SpawnDebris(Vector2D pos, float h, float w, MaterialType material) {
    // TODO: transfer momentum from the unbroken structure to its broken constituents
    const MaterialDef& def = GetMaterial(material);

    float mass = BASE_BLOCK_DENSITY * def.densityFactor * w * h;
    RigidBody* object = world.CreateBox({pos.x, pos.y}, {0.0f, 0.0f}, w, h, mass, 0.0f);
    object->setRestitution(def.restitution);
    object->setFriction(def.friction);

    debris.push_back(GameObject(object, def.color, material, w * h * def.hpPerArea));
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


// Applies damage from the collision events generated during the last Step.
// Events arrive consolidated per body pair (see PhysicsWorld::Step). Damage keys on the
// CLOSING SPEED of the contact, not raw impulse: impulse scales with mass, so a heavy
// stone pillar resting on the ground would grind itself to death under an absolute
// impulse threshold. Speed is mass-independent - toughness reads straight from hpPerArea.
void Game::ProcessDamage() {
    if (graceTimer > 0.0f) return; // level is still settling from spawn/restart - nothing can be damaged

    const float DAMAGE_SPEED_THRESHOLD = 150.0f; // slower impacts are settling/rest noise, not hits
    const float DAMAGE_PER_SPEED = 0.15f;        // structures: hp lost per px/s beyond the threshold
    const float PIG_DAMAGE_PER_SPEED = 0.12f;    // pigs are fragile (insta-die at PIG_INSTAKILL_SPEED)
    const float PIG_INSTAKILL_SPEED = 350.0f;  // any hit/fall closing faster than this kills a pig
                                               // outright, no matter the masses (~70px+ fall)

    for (const CollisionEvent& ev : world.GetCollisionEvents()) {
        // --- pigs: instant death on a hard enough hit or fall, otherwise chip damage ---
        for (size_t i = 0; i < pigs.size(); ) {
            GameObject& pig = pigs[i];
            if (pig.body == ev.a || pig.body == ev.b) {
                if (ev.impactSpeed >= PIG_INSTAKILL_SPEED) {
                    world.DestroyBody(pig.body);
                    pigs.erase(pigs.begin() + i);
                    continue;
                }
                if (ev.impactSpeed > DAMAGE_SPEED_THRESHOLD) {
                    pig.health -= (ev.impactSpeed - DAMAGE_SPEED_THRESHOLD) * PIG_DAMAGE_PER_SPEED;
                    if (pig.health <= 0.0f) {
                        world.DestroyBody(pig.body);
                        pigs.erase(pigs.begin() + i);
                        continue;
                    }
                }
            }
            ++i;
        }

        // --- structures: impulse damage only ---
        for (size_t i = 0; i < structures.size(); ) {
            GameObject& structure = structures[i];
            if (structure.body == ev.a || structure.body == ev.b) {
                if (ev.impactSpeed > DAMAGE_SPEED_THRESHOLD) {
                    structure.health -= (ev.impactSpeed - DAMAGE_SPEED_THRESHOLD) * DAMAGE_PER_SPEED;
                    if (structure.health <= 0.0f) {
                        world.DestroyBody(structure.body); // deferred; erased from the world post-Step
                        structures.erase(structures.begin() + i);
                        continue;
                    }
                }
            }
            ++i;
        }

        // NOTE: birds deliberately take NO impact damage - Angry-Birds style, they roll and
        // tumble for a few seconds after landing, causing extra destruction, and only
        // disappear when the slingshot retires them at the end of the turn.
    }

    // win: at least one pig spawned and every pig is now gone
    if (pigsSpawned && pigs.empty()) {
        levelWon = true;
    }
}

// Hardcoded Level 1: a mixed-material tower (positions in one place for tuning).
// NOTE: pieces spawn a few px ABOVE their resting spots and drop into place -
// exact-touch spawns are knife-edged and can produce huge settling impulses.
void Game::BuildLevel1() {
    // ground (zero mass => immovable; position matches Game::DrawGround)
    world.CreateBox({400.0f, 500.0f}, {0.0f, 0.0f}, 800.0f, 40.0f, 0.0f, 0.0f);

    SpawnStructures({550.0f, 417.0f}, 120.0f, 20.0f, MaterialType::STONE); // stone pillars
    SpawnStructures({650.0f, 417.0f}, 120.0f, 20.0f, MaterialType::STONE);
    SpawnStructures({600.0f, 344.0f}, 20.0f, 140.0f, MaterialType::WOOD);  // wooden roof beam
    SpawnStructures({600.0f, 311.0f}, 40.0f, 40.0f,  MaterialType::ICE);   // ice block riding the beam
    SpawnStructures({720.0f, 442.0f}, 70.0f, 50.0f,  MaterialType::GLASS); // glass display case
    SpawnPig({600.0f, 462.0f}); // pig between the stone pillars
    SpawnPig({600.0f, 273.0f}); // pig riding the ice block
    SpawnPig({720.0f, 389.0f}); // pig inside the glass case
}

// Full level restart (bound to the R key): wipes the world and rebuilds Level 1
void Game::Reset() {
    world.Clear(); // removes every body, including the ground (recreated below)

    birds.clear();
    pigs.clear();
    structures.clear();
    debris.clear();

    levelWon = false;
    levelLost = false;
    remainingBirds = 3;
    pigsSpawned = false;
    graceTimer = 2.0f;

    slingshot.Reset();
    BuildLevel1();
}