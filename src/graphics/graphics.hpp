#ifndef _CAMERA_SETUP_HPP
#define _CAMERA_SETUP_HPP

#include <iostream>
#include <memory>
#include <conversions.hpp>
#include <raylib-cpp.hpp>

namespace graphics
{
    class Graphics
    {
    private:
        raylib::Vector3 cameraPosition = {10.0f, 10.0f, 10.0f};
        // camera target (pan offset)
        raylib::Vector3 cameraTarget = {0.0f, 0.0f, 0.0f};
        int width = 800;
        int height = 600;

        std::shared_ptr<raylib::Camera3D> camera;
        std::string windowName;
        
        // Camera control variables
        float cameraAngleX = 45.0f;
        float cameraAngleY = 30.0f;
        float cameraDistance = 15.0f;
        float targetDistance = 15.0f;  // For smooth zoom

        // Camera target (pan offset)
        // raylib::Vector3 cameraTarget = {0.0f, 0.0f, 0.0f};
        float dt;
        // background color.
        raylib::Color _bg_color = BLACK;

        void configure_camera();
    public:
        Graphics(const std::string& win_name, const Eigen::Vector3d& camera_pos,
                    const Eigen::Vector3d& camera_target = Eigen::Vector3d::Zero());
        bool WindowShouldClose();
        void setBgColor(const raylib::Color& _color) {_bg_color = _color;}
        void init();
        void FrameStart();
        void FrameEnd();
        ~Graphics() {};
    };
    
} // namespace graphics


#endif