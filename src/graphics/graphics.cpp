#include <graphics.hpp>

namespace graphics
{
  
    Graphics::Graphics(const std::string& win_name, const Eigen::Vector3d& camera_pos,
                        const Eigen::Vector3d& camera_target)
    {
        windowName = win_name;
        cameraPosition = conv::toRaylib(camera_pos);
        cameraTarget = conv::toRaylib(camera_target);

        SetConfigFlags(FLAG_WINDOW_RESIZABLE);

        // window = raylib::Window(width,height,windowName);
        InitWindow(width,height,windowName.c_str());

        raylib::Vector3 up = {0.0f, 1.0f, 0.0};

        camera = std::make_shared<raylib::Camera3D>(cameraPosition,cameraTarget,
                                                    up,45.0f,CAMERA_PERSPECTIVE);
    }

    void Graphics::configure_camera()
    {
        dt = GetFrameTime();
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
            // cameraTarget = {0.0f, 0.0f, 0.0f};
            cameraTarget.Zero();
            cameraAngleX = 45.0f;
            cameraAngleY = 30.0f;
            cameraDistance = 15.0f;
        }
        
        // Calculate camera position from angles
        float angleXRad = cameraAngleX * DEG2RAD;
        float angleYRad = cameraAngleY * DEG2RAD;
        
        camera->position.x = cameraTarget.x + cosf(angleYRad) * sinf(angleXRad) * cameraDistance;
        camera->position.y = cameraTarget.y + sinf(angleYRad) * cameraDistance;
        camera->position.z = cameraTarget.z + cosf(angleYRad) * cosf(angleXRad) * cameraDistance;
        
        // Update camera target
        camera->target = cameraTarget;
    }

    void Graphics::init()
    {
         // Enable window resizing.
        // SetConfigFlags(FLAG_WINDOW_RESIZABLE);
        // raylib::Window window(width,height,windowName);
        SetTargetFPS(60);
        std::cout << "camera projection: " << camera->projection << std::endl;
    }

    void Graphics::FrameStart()
    {
        configure_camera();
        BeginDrawing();
        ClearBackground(_bg_color);
        camera->BeginMode();
    }

    void Graphics::FrameEnd()
    {
        camera->EndMode();
        EndDrawing();
    }

    bool Graphics::WindowShouldClose()
    {
        return ::WindowShouldClose();
    }
} // namespace graphics
