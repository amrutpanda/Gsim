#include <iostream>
#include "raylib-cpp.hpp"

int main(int argc, char const *argv[])
{
    const int width = 800;
    const int height = 600;

    // Enable window resizing.
    SetConfigFlags(FLAG_WINDOW_RESIZABLE);

    raylib::Window window(width,height,"Hemu");

    // define the camera.
    raylib::Camera3D camera(
        raylib::Vector3(30.0f, 30.0f, 30.0f), // position
        raylib::Vector3(0.0f, 0.0f, 0.0f), // target
        raylib::Vector3(0.0f, 1.0f, 0.0f),
        45.0f,
        CAMERA_PERSPECTIVE
    );
    
    raylib::Vector3 spherePos1(2.0f, 1.0f, 2.0f);
    raylib::Vector3 spherePos2(2.0f, 4.0f, 2.0f);

    raylib::Vector3 planePos1(0.0f, 0.0f, 0.0f);

    // Camera control variables
    float cameraAngleX = 45.0f;
    float cameraAngleY = 30.0f;
    float cameraDistance = 15.0f;
    float targetDistance = 15.0f;  // For smooth zoom

    // Camera target (pan offset)
    Vector3 cameraTarget = {0.0f, 0.0f, 0.0f};

    SetTargetFPS(60);

    while (!WindowShouldClose())
    {
        float dt = GetFrameTime();
        // Left mouse: Rotate camera
        if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
            Vector2 mouseDelta = GetMouseDelta();
            cameraAngleX -= mouseDelta.x * 0.3f;
            cameraAngleY -= mouseDelta.y * 0.3f;
            
            // Clamp vertical angle
            if (cameraAngleY > 89.0f) cameraAngleY = 89.0f;
            if (cameraAngleY < -89.0f) cameraAngleY = -89.0f;
        }
        
        // Right mouse: Pan camera (move scene)
        if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
            Vector2 mouseDelta = GetMouseDelta();
            
            // Calculate camera right and up vectors
            float angleXRad = cameraAngleX * DEG2RAD;
            
            // Right vector (perpendicular to view direction on XZ plane)
            Vector3 right = {
                cosf(angleXRad),
                0.0f,
                -sinf(angleXRad)
            };
            
            // Up vector (world up)
            Vector3 up = {0.0f, 1.0f, 0.0f};
            
            // Pan speed based on distance
            float panSpeed = cameraDistance * 0.002f;
            
            // Move target
            cameraTarget.x += right.x * mouseDelta.x * panSpeed;
            cameraTarget.z += right.z * mouseDelta.x * panSpeed;
            cameraTarget.y -= mouseDelta.y * panSpeed;
        }
        
        // Mouse wheel: Smooth zoom
        float wheel = GetMouseWheelMove();
        if (wheel != 0) {
            targetDistance *= powf(0.9f, wheel * 2.0f);
            if (targetDistance < 3.0f) targetDistance = 3.0f;
            if (targetDistance > 50.0f) targetDistance = 50.0f;
        }
        
        // Smooth interpolation
        cameraDistance += (targetDistance - cameraDistance) * 10.0f * dt;
        
        // Middle mouse: Reset view
        if (IsMouseButtonPressed(MOUSE_BUTTON_MIDDLE)) {
            cameraTarget = {0.0f, 0.0f, 0.0f};
            cameraAngleX = 45.0f;
            cameraAngleY = 30.0f;
            cameraDistance = 15.0f;
        }
        
        // Calculate camera position from angles
        float angleXRad = cameraAngleX * DEG2RAD;
        float angleYRad = cameraAngleY * DEG2RAD;
        
        camera.position.x = cameraTarget.x + cosf(angleYRad) * sinf(angleXRad) * cameraDistance;
        camera.position.y = cameraTarget.y + sinf(angleYRad) * cameraDistance;
        camera.position.z = cameraTarget.z + cosf(angleYRad) * cosf(angleXRad) * cameraDistance;
        
        // Update camera target
        camera.target = cameraTarget;

        spherePos1 += {0.0f, 0.0f, -0.001};
        spherePos2 += {0.0f, 0.0f, -0.0012};

        BeginDrawing();
        {
            ClearBackground(BLACK);

            camera.BeginMode();
            {
                DrawPlane(planePos1,raylib::Vector2(100.0f, 100.0f),DARKBROWN);
                DrawGrid(100,1.0f);
    
                DrawSphere(spherePos1,1.0f,RED);
                DrawSphereWires(spherePos1, 1.0f, 16, 16, DARKGRAY);
    
                DrawSphere(spherePos2,1.0f,BLUE);
                DrawSphereWires(spherePos2, 1.0f, 16, 16, DARKGRAY);
            }
            camera.EndMode();
        }
        EndDrawing();

        DrawText("Use mouse to rotate camera",10, 10, 20, BLACK);
        DrawFPS(10, 40);
    }
    
    return 0;
}
