#include "slingshot.hpp"
#include "game.hpp"

int main() {
    const int screenWidth = 800;
    const int screenHeight = 600;
    InitWindow(screenWidth, screenHeight, "Slingshot Game");
    SetTargetFPS(120);

    Game game; // builds Level 1 (ground, tower, pigs) in its constructor

    // This acts as a time middleman, allowing physics calculation to happen with the precision
    // of the time delta (dt) without having the frame rate to be as precise
    double accumulator = 0.0;
    const float dt = 0.01f; // must match the trajectory preview's simDt in Slingshot::Draw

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

        if (IsKeyPressed(KEY_R)) {
            game.Reset();
        }

        BeginDrawing();
            ClearBackground(BLACK);

            game.DrawGround();
            game.DrawStructures();
            game.DrawEntities();
            game.slingshot.Draw();

            // HUD
            DrawText(TextFormat("Birds left: %d", game.GetRemainingBirds()), 650, 20, 20, RAYWHITE);

            if (game.IsLevelWon()) {
                DrawText("LEVEL CLEARED!", 250, 250, 48, GREEN);
                DrawText("Press R to play again", 295, 310, 24, RAYWHITE);
            }
            else if (game.IsLevelLost()) {
                DrawText("OUT OF BIRDS!", 255, 250, 48, RED);
                DrawText("Press R to try again", 295, 310, 24, RAYWHITE);
            }

            DrawFPS(10, 10);

        EndDrawing();
    }
    CloseWindow();
    return 0;
}

