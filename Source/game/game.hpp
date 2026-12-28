#pragma once
#include <vector>
#include "GameObject.hpp"
#include "Materials.hpp"
#include "raylib.h"
#include "QuadTree.hpp"
#include "Slingshot.hpp"


class Game {
private:
    std::vector<GameObject> birds;  // projectiles
    std::vector<GameObject> pigs;   // targets
    std::vector<GameObject> structures; // intact blocks
    std::vector<GameObject> debris; // broken blocks

    bool isRunning = true;

    GameObject* activeBird = nullptr;
    int remainingBirds = 3;
    bool pigsSpawned = false;

    bool levelWon = false;
    bool levelLost = false;
    float graceTimer = 1.5f; // settling window after spawn/restart: no damage is dealt while it lasts

    void ProcessDamage(); // applies damage from the world's collision events

public:
    Game();

    Color colors[7] = {RED, BLUE, YELLOW, GREEN, WHITE, PURPLE, ORANGE};
    PhysicsWorld world;
    QuadTree qt;
    Slingshot slingshot;

    void Update(float dt);
    void Draw();

    void DrawGround();
    void DrawEntities();
    void DrawStructures();

    RigidBody* SpawnBird(Vector2D pos, Vector2D vel); // called by the Slingshot on launch
    void RetireBird(RigidBody* bird);                 // called by the Slingshot when a turn ends
    void RemoveBird(GameObject* bird);

    void SpawnPig(Vector2D pos);
    void RemovePig(GameObject* pig);

    void SpawnDebris(Vector2D pos, float h, float w, MaterialType material);
    void RemoveDebris(GameObject* debris);

    void SpawnStructures(Vector2D pos, float h, float w, MaterialType material);
    void RemoveStructures(GameObject* structure);

    void ScanAndRemove();

    void BuildLevel1();
    void Reset(); // full level restart (bound to the R key)

    bool IsLevelWon() const { return levelWon; }
    bool IsLevelLost() const { return levelLost; }
    int GetRemainingBirds() const { return remainingBirds; }
};