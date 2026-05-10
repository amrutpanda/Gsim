#ifndef _CONTACT_HPP
#define _CONTACT_HPP

#include <iostream>
#include <vector>
#include <memory>
#include <Eigen/Dense>

namespace Collision
{
    struct Contact
    {
        int objectIdA;
        int objectIdB;
        double penetration_depth;
        Eigen::Vector3d position;
        Eigen::Vector3d normal;
        Eigen::Vector3d witness_pointA;
        Eigen::Vector3d witness_pointB;
        void* UserPointerA;
        void* UserPointerB;

        // FOLLOWING ATTRIBUTES ARE FOR CONTACT FORCE CALCULATION.
        // velocities.
        Eigen::Vector3d c_relVel = Eigen::Vector3d::Zero();
        double c_normalVel = 0.0;
        double c_tangentialVel = 0.0;

        // forces
        Eigen::Vector3d c_normalForce = Eigen::Vector3d::Zero();
        // double c_normalForce = 0.0;
        Eigen::Vector3d c_frictionForce = Eigen::Vector3d::Zero();

        // material.
        double c_restitution = 0.0;
        double c_friction = 0.0;
        double c_stiffness = 0.0;
        double c_damping = 0.0;

        // state flags.
        bool c_isColliding = false;
        bool c_isResting = false;
        bool c_isSeparating = false;

        // warm starting.
        double c_cachedNormalImpulse = 0.0;
        double c_cachedFrictionImpulse0 = 0.0;
        double c_cachedFrictionImpulse1 = 0.0;
    };
} // namespace Collision


#endif