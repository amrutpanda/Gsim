#include <iostream>
#include "raylib-cpp.hpp"
#include <graphics.hpp>
#include <SimpleDynamicsWorld.hpp>
#include <PenaltyBasedSolver.hpp>


int main(int argc, char const *argv[])
{
    graphics::Graphics Viz("Hemu",Eigen::Vector3d(0,0,10),Eigen::Vector3d(0,0,0));

    // raylib::Vector3 spherePos1(2.0f, 1.0f, 2.0f);
    // raylib::Vector3 spherePos2(2.0f, 4.0f, 2.0f);
    // raylib::Vector3 planePos1(0.0f, 0.0f, 0.0f);

    raylib::Vector3 spherePos1(conv::toRaylib(Eigen::Vector3d(2,2,1)));
    raylib::Vector3 spherePos2(conv::toRaylib(Eigen::Vector3d(2,2,4)));
    raylib::Vector3 planePos1(conv::toRaylib(Eigen::Vector3d(0,0,0)));


    Dynamics::SimpleDynamicsWorld world;
    int id1;
    id1 = world.addBody(Eigen::Vector3d(2, 2, 1), Eigen::Quaterniond::Identity(),1,
                        Eigen::Matrix3d::Identity(),"sphere1");
    world.addSphereShape(id1,0.5);

    int id2 = world.addBody(Eigen::Vector3d(2, 2, 4), Eigen::Quaterniond::Identity(),1,
                        Eigen::Matrix3d::Identity(),"sphere2");
    world.addSphereShape(id2, 0.5);

    int id3 = world.addBody(Eigen::Vector3d(0, 0, 0), Eigen::Quaterniond::Identity(),0,
                        Eigen::Matrix3d::Identity(),"plane");
    world.addBoxShape(id3,50,50,0.01);

    world.setGravity(0,0, -9.81);

    world.InitializeSimulationWorld();

    Viz.init();

    long long counter = 0;
    while (!Viz.WindowShouldClose() && world.step())
    {
        // world.step();
        std::cout << "counter: " << counter << std::endl;
        Viz.FrameStart();

        spherePos1 = conv::toRaylib(world.getPosition(id1));
        spherePos2 = conv::toRaylib(world.getPosition(id2));

        // spherePos1 += conv::toRaylib(Eigen::Vector3d(0,0, 0.001));
        // spherePos2 += conv::toRaylib(Eigen::Vector3d(0,0, -0.0012));

        DrawPlane(planePos1,raylib::Vector2(100.0f, 100.0f),DARKBROWN);
        DrawGrid(100,1.0f);

        DrawSphere(spherePos1,0.5f,RED);
        DrawSphereWires(spherePos1, 1.0f, 16, 16, DARKGRAY);

        DrawSphere(spherePos2,0.5f,BLUE);
        DrawSphereWires(spherePos2, 1.0f, 16, 16, DARKGRAY);
        Viz.FrameEnd();
        counter++;
        // usleep(500000);
        usleep(5000);
    }
    
    return 0;
}
