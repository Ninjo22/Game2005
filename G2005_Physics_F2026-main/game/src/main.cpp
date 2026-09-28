/*
This project uses the Raylib framework to provide us functionality for math, graphics, GUI, input etc.
See documentation here: https://www.raylib.com/, and examples here: https://www.raylib.com/examples.html
*/


//This is Eliott Mathias' Copy
//Student number 101631449
//Proof that I wrote the code and not an AI.

#include "raylib.h"
#include "raymath.h"
#define RAYGUI_IMPLEMENTATION
#include "raygui.h"

int screenWidth = 1200;
int screenHeight = 800;

const unsigned int TARGET_FPS = 50;
float time = 0;
Vector2 birdPosition;
Vector2 velocity;

Vector2 launchposition; //where the bird is launched from
float launchPositionAdjusmentSpeed = 100.0f;
float launchSpeed = 0.0f; //Speed of the bird when launched
float launchAngle = 0.0f; //Angle of the bird when launched

int main()
{
    InitWindow(screenWidth, screenHeight, "Physics-1");
    SetTargetFPS(TARGET_FPS);
    launchposition = { 30, (float)(screenHeight - 50) };

    while (!WindowShouldClose())
    {
        BeginDrawing();
            ClearBackground(BLUE);
            //GUI
			DrawRectangle(0, 0, 400, 600, Color{ 255,255,255,50 });
            GuiSlider(Rectangle{5,5,100,20}, "Launch Speed", TextFormat("%.2f", launchSpeed), &launchSpeed, 1,500 );
            GuiSlider(Rectangle{ 5,30,100,20 }, "Launch Angle", TextFormat("%.2f", launchAngle), &launchAngle, -90, 90);

			if (IsKeyDown(KEY_UP)) {
				launchposition.y -=  launchPositionAdjusmentSpeed * GetFrameTime();
			}
            if (IsKeyDown(KEY_DOWN)) {
                launchposition.y += launchPositionAdjusmentSpeed * GetFrameTime();
            }
            
            velocity = { cosf(launchAngle * DEG2RAD) * launchSpeed, sinf(launchAngle * DEG2RAD) * launchSpeed }; // uses speed and angle

			DrawCircleV(launchposition, 5, BROWN);
            DrawLineEx(launchposition, launchposition + velocity, 1, RED);


           
           //GuiSliderBar(Rectangle{ 60, 5, 1000, 10 }, "Time", TextFormat("%.2f", time), &time, 0, 240);


        EndDrawing();
    }

    CloseWindow();
    return 0;
}
