#ifndef _COLLISION_MANAGER_HPP
#define _COLLISION_MANAGER_HPP

#include <coal/collision.h>
#include <coal/distance.h>
#include <coal/broadphase/broadphase_dynamic_AABB_tree.h>
#include <coal/broadphase/broadphase_callbacks.h>
#include <coal/shape/geometric_shapes.h>
#include <coal/collision_object.h>
#include <coal/mesh_loader/loader.h>
#include <coal/BVH/BVH_model.h>
#include "coal/collision_data.h"
#include <Contact.hpp>

namespace Collision
{
    class BroadphaseCallback;

    // struct Contact
    // {
    //     int objectIdA;
    //     int objectIdB;
    //     double penetration_depth;
    //     Eigen::Vector3d position;
    //     Eigen::Vector3d normal;
    //     Eigen::Vector3d witness_pointA;
    //     Eigen::Vector3d witness_pointB;
    //     void* UserPointerA;
    //     void* UserPointerB;

    //     // FOLLOWING ATTRIBUTES ARE FOR CONTACT FORCE CALCULATION.
    //     // velocities.
    //     Eigen::Vector3d c_relVel = Eigen::Vector3d::Zero();
    //     double c_normalVel = 0.0;
    //     double c_tangentialVel = 0.0;

    //     // forces
    //     Eigen::Vector3d c_forces = Eigen::Vector3d::Zero();
    //     double c_normalForce = 0.0;
    //     Eigen::Vector3d c_frictionForce = Eigen::Vector3d::Zero();

    //     // material.
    //     double c_restitution = 0.0;
    //     double c_friction = 0.0;
    //     double c_stiffness = 0.0;
    //     double c_damping = 0.0;

    //     // state flags.
    //     bool c_isColliding = false;
    //     bool c_isResting = false;
    //     bool c_isSeparating = false;

    //     // warm starting.
    //     double c_cachedNormalImpulse = 0.0;
    //     double c_cachedFrictionImpulse0 = 0.0;
    //     double c_cachedFrictionImpulse1 = 0.0;
    // };
    struct CollisionPairResult
    {
        int objectIdA;
        int objectIdB;
        std::string nameA;
        std::string nameB;
        bool isColliding = false;
        double mindistance;  // in case not colliding. will decide on this later.
        // std::vector<Contact> contacts;
    };

    struct CollisionObjectData
    {
        int id;
        std::string name;
        std::shared_ptr<coal::CollisionGeometry> geometry;
        std::shared_ptr<coal::CollisionObject> object;
        coal::Transform3s transform;
        coal::Transform3s rel_transform;
        bool isStatic;
        void* userDataPointer = nullptr;
        int simbody_id;
        // user pointer to 
    };


    class CollisionManager
    {
        friend class BroadphaseCallback;
    private:
        // std::unordered_map<int, std::shared_ptr<CollisionObjectData>> objects_;
        std::vector<CollisionObjectData> objects_;
        std::unique_ptr<coal::DynamicAABBTreeCollisionManager> broadphase_;

        std::vector<CollisionPairResult> collisionResults_;
        std::vector<Contact> allcontacts_;
        // BroadphaseCallback* broadphaseCallback_ = nullptr;
        std::shared_ptr<BroadphaseCallback> broadphaseCallback_ = nullptr;

        bool broadphaseDirty_ = false;
        bool ResolveFullContact = true;

        int max_contacts = 1;
        double collisionMargin_ = 0.001;
        int nameId = -1;
        
    public:
        CollisionManager(bool findContacts = true, unsigned int num_objects = 100);
        ~CollisionManager() {};

        void detectCollisions();
        bool AreColliding(int idA, int idB);
        CollisionPairResult checkCollision(int idA, int idB);

        int addObject(std::shared_ptr<coal::CollisionGeometry> geometry,
                        const Eigen::Vector3d& position,
                        const Eigen::Quaterniond& orientation,
                        bool isStatic, const std::string& name = "");
        int addbox(const Eigen::Vector3d& halfExtents,
                    const Eigen::Vector3d& position = Eigen::Vector3d::Zero(),
                    const Eigen::Quaterniond& orientation = Eigen::Quaterniond::Identity(),
                    bool isStatic = false, const std::string& name = "");
        int addCylinder(double radius, double halLength,
                        const Eigen::Vector3d& position = Eigen::Vector3d::Zero(),
                        const Eigen::Quaterniond& orientation = Eigen::Quaterniond::Identity(),
                        bool isStatic = false, const std::string& name = "");
        int addSphere(double radius,const Eigen::Vector3d& position = Eigen::Vector3d::Zero(),
                        const Eigen::Quaterniond& orientation = Eigen::Quaterniond::Identity(),
                        bool isStatic = false, const std::string& name = "");
        
        int addCapsule(double radius, double halLength,
                        const Eigen::Vector3d& position = Eigen::Vector3d::Zero(),
                        const Eigen::Quaterniond& orientation = Eigen::Quaterniond::Identity(),
                        bool isStatic = false, const std::string& name = "");
        int addMesh(const std::string& filepath,
                    const Eigen::Vector3d& position = Eigen::Vector3d::Zero(),
                    const Eigen::Quaterniond& orientation = Eigen::Quaterniond::Identity(),
                    bool isStatic = false, const std::string& name = "");
        // Transform update
        void setTransform(int id, const Eigen::Vector3d& position,
                            const Eigen::Quaterniond& orientation = Eigen::Quaterniond::Identity());
        Eigen::Affine3d getTransform(int id);

        CollisionPairResult narrowPhaseCheck(CollisionObjectData& objA, 
                                             CollisionObjectData& objB );
        void updateBroadPhase();
        
        void setMaxContacts(unsigned int n);
        double getMaxContacts() {return max_contacts;}

        void setCollisionMargin(double n);
        double getCollisionMargin() {return collisionMargin_;}

        void setUserPointer(int id, void* data);
        void* getUserPointer(int id) const;

        // collision result
        const std::vector<CollisionPairResult>& getCollisionResults() {return collisionResults_;};
        const std::vector<Contact>& getAllContacts() {return allcontacts_;}; 
        std::vector<CollisionObjectData>& getAllObjects() {return objects_;};
        // void updateAllCollisionTransforms();

        // object access
        CollisionObjectData* getObject(int id);
        std::vector<int> getAllObjectIds();

        void clear();

    };


    class BroadphaseCallback : public coal::CollisionCallBackBase
    {
    private:
        /* data */
    public:
        BroadphaseCallback(CollisionManager* cm): _col_manager(cm) {};
        ~BroadphaseCallback() {};

        bool collide(coal::CollisionObject* o1, coal::CollisionObject* o2) override;

        CollisionManager* _col_manager;


    };
    
} // namespace Collision



#endif