#pragma once
#include <vector>
#include "GameObject.hpp"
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
    bool pigsSpawned = false; // CheckWinStatus only counts as "won" once pigs actually exist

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

    void SpawnBird();
    void RemoveBird(GameObject* bird);

    void SpawnPig(Vector2D pos);
    void RemovePig(GameObject* pig);

    void SpawnDebris(Vector2D pos, float h, float w, Color color);
    void RemoveDebris(GameObject* debris);

    void SpawnStructures(Vector2D pos, float h, float w, Color color);
    void RemoveStructures(GameObject* structure);

    void ScanAndRemove();

    bool CheckWinStatus();
};