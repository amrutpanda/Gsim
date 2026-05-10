#include <CollisionManager.hpp>
#include <conversions.hpp>
#include <Simbody.hpp>

namespace Collision
{

    /** ==================== BroadPhaseCallback ==============================*/
    bool BroadphaseCallback::collide(coal::CollisionObject* o1, coal::CollisionObject* o2)
    {
        auto& objA = *static_cast<CollisionObjectData*>(o1->getUserData());
        auto& objB = *static_cast<CollisionObjectData*>(o2->getUserData());

        // int idA = static_cast<int>(reinterpret_cast<intptr_t>(o1->getUserData()));
        // int idB = static_cast<int>(reinterpret_cast<intptr_t>(o2->getUserData()));

        // auto& objA = static_cast<CollisionObjectData&>(_col_manager->objects_[idA]);
        // auto& objB = static_cast<CollisionObjectData&>(_col_manager->objects_[idB]);

        if (objA.isStatic && objB.isStatic)
            return false;
        // those which have passed through broadphase must go through narrowphase
        // to find out whether there is actual contact or not.
        CollisionPairResult result = _col_manager->narrowPhaseCheck(objA, objB);
        // if colliding store collision results and the contacts.
        // if (result.isColliding)
        // {
        //     _col_manager->collisionResults_.push_back(result);
        //     for (const auto& contact : result.contacts)
        //         _col_manager->allcontacts_.push_back(contact);
        // }
        // should return false to ensure the whole broadphase tree traversal happens.
        return false;
    }

    /** ==================== CollisionManagrer ==============================*/
    CollisionManager::CollisionManager(bool findContacts,unsigned int num_objects)
    {
        // set find contact flag.
        ResolveFullContact = findContacts;
        // get the broadphase collision manager.
        broadphase_ = std::make_unique<coal::DynamicAABBTreeCollisionManager>();
        broadphaseCallback_ = std::make_shared<BroadphaseCallback>(this);
        if (num_objects != 0)
        {
            objects_.reserve(num_objects);
            collisionResults_.reserve(num_objects * num_objects);
            allcontacts_.reserve(num_objects*num_objects*max_contacts);
        }
    }

    int CollisionManager::addObject(std::shared_ptr<coal::CollisionGeometry> geometry,
                        const Eigen::Vector3d& position,
                        const Eigen::Quaterniond& orientation,
                        bool isStatic, const std::string& name)
    {
        // increment the nameId variable.
        nameId++;
        // setup the collision object data struct unique pointer.
        int id = nameId;
        CollisionObjectData objData;
        objData.id = id;
        objData.geometry = geometry;
        objData.isStatic = isStatic;
        
        if (name.empty())
            objData.name = "Object_" + std::to_string(nameId);
        else
            objData.name = name;
        
        objData.transform = conv::toCOALTransform(position,orientation);
        objData.object = std::make_shared<coal::CollisionObject>(objData.geometry,
                                                    objData.transform);
        
        // set userpointer of collision object to current collision object data struct.
        // objData.object->setUserData(static_cast<void*>(objDataPtr));

        // register to broadphase.
        broadphase_->registerObject(objData.object.get());
        broadphaseDirty_ = true;
        objData.object->computeAABB();

        objects_.push_back(objData);
        // use the pushed object to setUserPointerData.
        // objects_[id].object->setUserData(static_cast<void*>(&objects_[id]));
        // objects_[id].object->setUserData(reinterpret_cast<void*>((intptr_t)id));

        std::cout << "collision object_name: " << name << " " << id << " " << objData.object.get() << std::endl;
        return id;
    }

    int CollisionManager::addSphere(double radius,const Eigen::Vector3d& position,
                                    const Eigen::Quaterniond& orientation,
                                    bool isStatic, const std::string& name)
    {
        auto object = std::make_shared<coal::Sphere>(radius);
        return addObject(object,position,orientation,isStatic,name);
    }

    int CollisionManager::addbox(const Eigen::Vector3d& halfextents,
                                const Eigen::Vector3d& position,
                                const Eigen::Quaterniond& orientation,
                                bool isStatic, const std::string& name)
    {
        auto object = std::make_shared<coal::Box>(2*halfextents.x(), 2*halfextents.y(), 2*halfextents.z());
        return addObject(object, position, orientation,isStatic,name);
    }

    int CollisionManager::addCylinder(double radius, double halflength,
                        const Eigen::Vector3d& position,
                        const Eigen::Quaterniond& orientation,
                        bool isStatic, const std::string& name)
    {
        auto shape = std::make_shared<coal::Cylinder>(radius, 2*halflength);
        return addObject(shape,position,orientation,isStatic,name);
    }

    int CollisionManager::addCapsule(double radius, double halflength,
                        const Eigen::Vector3d& position,
                        const Eigen::Quaterniond& orientation,
                        bool isStatic, const std::string& name)
    {
        auto shape = std::make_shared<coal::Capsule>(radius, 2*halflength);
        return addObject(shape,position,orientation,isStatic,name);
    }

    int CollisionManager::addMesh(const std::string& filepath,
                    const Eigen::Vector3d& position,
                    const Eigen::Quaterniond& orientation,
                    bool isStatic, const std::string& name)
    {
        coal::NODE_TYPE bv_type = coal::BV_AABB;
        coal::MeshLoader loader(bv_type);
        coal::BVHModelPtr_t bvh = loader.load(filepath);
        bvh->buildConvexHull(true, "Qt");

        return addObject(bvh->convex,position,orientation,isStatic,name);
        return 1;
    }

    void CollisionManager::clear()
    {
        broadphase_->clear();
        objects_.clear();
        allcontacts_.clear();
        collisionResults_.clear();
        nameId = 0;
        broadphaseDirty_ = false;
    }

    void CollisionManager::updateBroadPhase()
    {
        if (broadphaseDirty_ )
        {
            broadphase_->setup();
            broadphaseDirty_ = false;
        }

        // update transform and 
        // Recompute AABBs for all objects
        for (auto& o : objects_)
        {
            o.object->setTransform(o.transform);
            o.object->computeAABB();
        }
        broadphase_->update();
    }

    void CollisionManager::detectCollisions()
    {
        collisionResults_.clear();
        allcontacts_.clear();

        updateBroadPhase();

        broadphase_->collide(broadphaseCallback_.get());
    }

    CollisionPairResult CollisionManager::narrowPhaseCheck(CollisionObjectData& o1, 
                                                            CollisionObjectData& o2)
    {
        // create a collision result struct and fill it.
        CollisionPairResult result;
        result.objectIdA = o1.id;
        result.objectIdB = o2.id;

        result.nameA = o1.name;
        result.nameB = o2.name;

        coal::CollisionRequest col_req;
        coal::CollisionResult col_res;

        col_req.num_max_contacts = max_contacts;
        col_req.security_margin = collisionMargin_;
        col_req.enable_contact = true;

        coal::collide(o1.geometry.get(), o1.transform,
                      o2.geometry.get(), o2.transform,
                      col_req,col_res);
        
        result.isColliding = col_res.isCollision();

        if (result.isColliding && ResolveFullContact)
        {
            for (size_t i = 0; i < col_res.numContacts(); ++i)
            {
                const coal::Contact& _contact = col_res.getContact(i);

                Contact contact;

                contact.objectIdA = result.objectIdA;
                contact.objectIdB = result.objectIdB;

                contact.position = _contact.pos; // in world space.
                contact.normal = _contact.normal;
                contact.penetration_depth = _contact.penetration_depth;

                contact.witness_pointA = conv::toEigenVec3d(_contact.nearest_points[0]);
                contact.witness_pointB = conv::toEigenVec3d(_contact.nearest_points[1]);

                // save the corresponding rigid bodies
                contact.UserPointerA = o1.userDataPointer;
                contact.UserPointerB = o2.userDataPointer;

                // result.contacts.push_back(contact);
                allcontacts_.push_back(contact);
            }
            // push back the result as well.
            collisionResults_.push_back(result);
        }
        return result;
    }

    bool CollisionManager::AreColliding(int idA, int idB)
    {
        if ((idA >= objects_.size()) || (idB >= objects_.size()))
            throw std::runtime_error("Invalid id in AreColliding idA: " + std::to_string(idA)
                                        + " idB: " + std::to_string(idB) );
        auto& objA = objects_[idA];
        auto& objB = objects_[idB];

        coal::CollisionRequest col_req;
        coal::CollisionResult col_res;

        col_req.num_max_contacts = 1;
        col_req.enable_contact = false;

        coal::collide(objA.geometry.get(), objA.transform,
                      objB.geometry.get(), objB.transform,
                      col_req,col_res);
        return col_res.isCollision();
    }

    CollisionPairResult CollisionManager::checkCollision(int idA, int idB)
    {
        if ((idA >= objects_.size()) || (idB >= objects_.size()))
            throw std::runtime_error("Invalid id in AreColliding idA: " + std::to_string(idA)
                                        + " idB: " + std::to_string(idB) );

        return narrowPhaseCheck(objects_[idA], objects_[idB]);
    }

    void CollisionManager::setTransform(int id,const Eigen::Vector3d& position,const Eigen::Quaterniond& orientation)
    {

        try
        {
            auto& object  = objects_[id];
            object.transform = coal::Transform3s(orientation.toRotationMatrix(),position);
            object.object->setTransform(object.transform);
        }
        catch(const std::exception& e)
        {
            std::cerr << e.what() << std::endl;
            throw std::runtime_error("Error while setting transform to collision object. \
                                       possibly invalid object id. Id: " + std::to_string(id));
        }
    }

    Eigen::Affine3d CollisionManager::getTransform(int id)
    {
        Eigen::Affine3d val;
        try
        {
            auto& object = objects_[id];
            val.translation() = object.object->getTranslation();
            val.linear() = object.object->getRotation();
        }
        catch(const std::exception& e)
        {
            std::cerr << e.what() << '\n';
            throw std::runtime_error("Error while getting transform to collision object. \
                                       possibly invalid object id. Id: " + std::to_string(id));
        }
        return val;
    }

    CollisionObjectData* CollisionManager::getObject(int id)
    {
        if (id >= objects_.size())
            throw std::runtime_error("Invalid id in getObject: id = " + std::to_string(id));
        return &objects_[id];
    }

    std::vector<int> CollisionManager::getAllObjectIds()
    {
        std::vector<int> id_container;
        id_container.reserve(objects_.size());
        int count = 0;
        for (const auto& it : objects_)
        {
            id_container.push_back(count);
            count ++;
        }
        return id_container;
    }

    void CollisionManager::setUserPointer(int id, void* data)
    {
        if (id >= objects_.size())
            throw std::runtime_error("Invalid id in setUserPointer: id = " + std::to_string(id));
        auto object = objects_[id];
        object.userDataPointer = data;
    }

    void* CollisionManager::getUserPointer(int id) const
    {
        if (id >= objects_.size())
            throw std::runtime_error("Invalid id in getUserPointer: id = " + std::to_string(id));
        auto object = objects_[id];
        return object.userDataPointer;
    }

    void CollisionManager::setMaxContacts(unsigned int n)
    {
        max_contacts = n;
        int s = objects_.size();
        allcontacts_.reserve(s *s * n);
    }

} // namespace Collision
