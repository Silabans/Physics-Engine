#include "slingshot.hpp"
#include "game.hpp"

int main() {
    const int screenWidth = 800;
    const int screenHeight = 600;
    SetTargetFPS(120);
    InitWindow(screenWidth, screenHeight, "Slingshot Game");

    Game game;
    
    // Create Static Ground
    game.world.CreateBox({400.0f, 500.0f}, 800.0f, 40.0f, 0.0f, 0.0f);

    // This acts as a time middleman, allowing physics calculation to happen with the precision
    // of the time delta (dt) without having the frame rate to be as precise
    // For example, in 0.20s, 20 physics updates happen but the frame may only update once or twice
    // by aggregating the final outcome of the 20 updates
    double accumulator = 0.0;
    const float dt = 0.01f;
    int impulseIterations = 10;

    while (!WindowShouldClose()) { // runs while window is open
        float frameTime = GetFrameTime(); // delta time in seconds
        if (frameTime > 0.20) {
            frameTime = 0.20;
        }
        accumulator += frameTime;

        while (accumulator > dt) {
            //userInteraction(bodies, dt);
            game.Update(dt);
            if game.CheckWinStatus() {
                // Implement "win/lose" screen
            }
        }

        BeginDrawing();
            ClearBackground(BLACK);
            DrawRectangle(0, 0, 800, 600, Fade(BLACK, 0.75f)); // faded trails

            game.DrawGround();
            game.DrawStructures();
            game.DrawEntities();
            game.slingshot.Draw();

            DrawFPS(10, 10);

        EndDrawing();
    }
    CloseWindow();
    return 0;
}

