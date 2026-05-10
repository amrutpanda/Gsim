#ifndef _COLLISION_SHAPE_HPP
#define _COLLISION_SHAPE_HPP

#include <Eigen/Dense>
#include "conversions.hpp"

namespace Collision
{
    enum CollisionObject
    {
        UNDEFINED = 0,
        BOX,
        SPHERE,
        CYLINER,
        CAPSULE,
        CONVEXHULL
    };

    class CollisionShape
    {
    private:
        int type = UNDEFINED;
        Eigen::Vector3d pos;
        Eigen::Quaterniond orn;
        Eigen::Vector3d* pos_ptr = nullptr;
        Eigen::Quaterniond* orn_ptr = nullptr;
    public:
        CollisionShape(){};
        virtual ~CollisionShape(){};

        int getType() {return type;}
        void attachToPosition(Eigen::Vector3d* _ptr) {pos_ptr = _ptr;}
        void attachToOrientation(Eigen::Quaterniond* _ptr) {orn_ptr = _ptr;}

        void setPos(Eigen::Vector3d& v) {pos_ptr = &v;}
        void setOrn(Eigen::Quaterniond& q) {orn_ptr = &q;}

        Eigen::Vector3d getPos() {return pos;}
        Eigen::Quaterniond getOrn() {return orn;}

        void updateState() 
        {
           
        }
    };
    
} // namespace Collision




#endif