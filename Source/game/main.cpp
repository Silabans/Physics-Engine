#include "slingshot.hpp"
#include "game.hpp"

int main() {
    const int screenWidth = 800;
    const int screenHeight = 600;
    InitWindow(screenWidth, screenHeight, "Slingshot Game");
    SetTargetFPS(120);

    Game game;

    // Static Ground (zero mass => immovable; position matches Game::DrawGround)
    game.world.CreateBox({400.0f, 500.0f}, {0.0f, 0.0f}, 800.0f, 40.0f, 0.0f, 0.0f);

    // --- Temporary Level 1 scaffolding (a proper level builder arrives with Phase 2) ---
    game.SpawnStructures({550.0f, 420.0f}, 120.0f, 20.0f, BROWN); // left vertical plank
    game.SpawnStructures({650.0f, 420.0f}, 120.0f, 20.0f, BROWN); // right vertical plank
    game.SpawnStructures({600.0f, 350.0f}, 20.0f, 140.0f, BROWN); // horizontal beam resting on the planks
    game.SpawnPig({600.0f, 465.0f}); // pig between the planks
    game.SpawnPig({600.0f, 325.0f}); // pig on top of the beam

    // This acts as a time middleman, allowing physics calculation to happen with the precision
    // of the time delta (dt) without having the frame rate to be as precise
    // For example, in 0.20s, 20 physics updates happen but the frame may only update once or twice
    // by aggregating the final outcome of the 20 updates
    double accumulator = 0.0;
    const float dt = 0.01f;
    bool levelWon = false;

    while (!WindowShouldClose()) { // runs while window is open
        float frameTime = GetFrameTime(); // delta time in seconds
        if (frameTime > 0.20) {
            frameTime = 0.20;
        }
        accumulator += frameTime;

        // consume the accumulator in fixed dt slices (never loop without decrementing!)
        while (accumulator >= dt) {
            game.Update(dt);
            accumulator -= dt;
        }

        levelWon = game.CheckWinStatus();

        BeginDrawing();
            ClearBackground(BLACK);

            game.DrawGround();
            game.DrawStructures();
            game.DrawEntities();
            game.slingshot.Draw();

            DrawFPS(10, 10);
            if (levelWon) {
                DrawText("LEVEL CLEARED!", 250, 260, 48, GREEN);
            }

        EndDrawing();
    }
    CloseWindow();
    return 0;
}

