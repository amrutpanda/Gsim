#include <SimpleDynamicsWorld.hpp>

namespace Dynamics
{
    int SimpleDynamicsWorld::addBody(const Eigen::Vector3d& pos, const Eigen::Quaterniond& orn,
                                     double mass, const Eigen::Matrix3d& Inertia,
                                     const std::string& name )
    {
        simbodyId++;
        Simbody _simbody(pos,orn,mass,Inertia,name);
        int id = simbodyId;
        // set gravity.
        _simbody.setGravity(g);
        // bodies_[id] = std::move(_simbody);
        bodies_.push_back(_simbody);
        std::cout << "created simbody " << name << " address: " << &bodies_[id] << std::endl;
        return id;
    }

    void SimpleDynamicsWorld::addBoxShape(int id,  double half_x, double half_y, double half_z,
                                          const Eigen::Vector3d& pos_in_CoM , const Eigen::Quaterniond& orn_in_CoM)
    {
        Eigen::Vector3d halfExtents = Eigen::Vector3d(half_x,half_y,half_z);
        Eigen::Vector3d position = bodies_[id].getPosition() + pos_in_CoM;
        Eigen::Quaterniond orientation = orn_in_CoM * bodies_[id].getOrientation();
        std::string name = bodies_[id].getName();
        bool _isStatic = bodies_[id].isStatic();

        auto colId = collision_manager.addbox(halfExtents,position,orientation,_isStatic,name);
        auto col = collision_manager.getObject(colId);
        // save the relative transform too.
        col->rel_transform.setTransform(orn_in_CoM,pos_in_CoM);

        // save the simbody object pointer to collision object userDatapointer.
        // col->userDataPointer = static_cast<void*>(&bodies_[id]);
        col->simbody_id = id;

        bodies_[id].addCollisionShape(colId, pos_in_CoM, orn_in_CoM);
    }

    void SimpleDynamicsWorld::addCylinderShape(int bid, double radius, double halflength,
                                                const Eigen::Vector3d& pos_in_CoM , const Eigen::Quaterniond& orn_in_CoM)
    {
        Eigen::Vector3d position = bodies_[bid].getPosition() + pos_in_CoM;
        Eigen::Quaterniond orientation = orn_in_CoM * bodies_[bid].getOrientation();
        std::string name = bodies_[bid].getName();
        bool _isStatic = bodies_[bid].isStatic();

        auto colId = collision_manager.addCylinder(radius,halflength,position,orientation,_isStatic,name);
        auto col = collision_manager.getObject(colId);
        // save the relative transform too.
        col->rel_transform.setTransform(orn_in_CoM, pos_in_CoM);

        // save the simbody object pointer to collision object userDatapointer.
        // col->userDataPointer = static_cast<void*>(&bodies_[bid]);
        col->simbody_id = bid;

        bodies_[bid].addCollisionShape(colId, pos_in_CoM, orn_in_CoM);
    }

    void SimpleDynamicsWorld::addSphereShape(int bid, double radius,
                                            const Eigen::Vector3d& pos_in_CoM , const Eigen::Quaterniond& orn_in_CoM)
    {
        Eigen::Vector3d position = bodies_[bid].getPosition() + pos_in_CoM;
        Eigen::Quaterniond orientation = orn_in_CoM* bodies_[bid].getOrientation();
        std::string name = bodies_[bid].getName();
        bool _isStatic = bodies_[bid].isStatic();

        auto colId = collision_manager.addSphere(radius,position,orientation,_isStatic,name);
        auto col = collision_manager.getObject(colId);
        // save the relative transform too.
        col->rel_transform.setTransform(orn_in_CoM,pos_in_CoM);

        // save the simbody object pointer to collision object userDatapointer.
        // col->userDataPointer = static_cast<void*>(&bodies_[bid]);
        col->simbody_id = bid;

        bodies_[bid].addCollisionShape(colId, pos_in_CoM, orn_in_CoM);
    }

    void SimpleDynamicsWorld::addCapsuleShape(int bid, double radius, double halflength,
                                                const Eigen::Vector3d& pos_in_CoM , const Eigen::Quaterniond& orn_in_CoM)
    {
        Eigen::Vector3d position = bodies_[bid].getPosition() + pos_in_CoM;
        Eigen::Quaterniond orientation = orn_in_CoM * bodies_[bid].getOrientation();
        std::string name = bodies_[bid].getName();
        bool _isStatic = bodies_[bid].isStatic();

        auto colId = collision_manager.addCapsule(radius,halflength,position,orientation,_isStatic,name);
        auto col = collision_manager.getObject(colId);
        // save the relative transform too.
        col->rel_transform.setTransform(orn_in_CoM, pos_in_CoM);

        // save the simbody object pointer to collision object userDatapointer.
        // col->userDataPointer = static_cast<void*>(&bodies_[bid]);
        col->simbody_id = bid;

        bodies_[bid].addCollisionShape(colId, pos_in_CoM, orn_in_CoM);

    }

    Eigen::Vector3d SimpleDynamicsWorld::getPosition(int bid)
    {
        return bodies_[bid].getPosition();
    }

    Eigen::Quaterniond SimpleDynamicsWorld::getOrientation(int bid)
    {
        return bodies_[bid].getOrientation();
    }

    Eigen::Affine3d SimpleDynamicsWorld::getTransform(int bid)
    {
        return bodies_[bid].getTransform();
    }

    void SimpleDynamicsWorld::setTransform(int bid, const Eigen::Vector3d& pos,
                                             const Eigen::Quaterniond& orn )
    {
        bodies_[bid].setTransform(pos,orn);
    }

    void SimpleDynamicsWorld::setPosition(int bid, const Eigen::Vector3d& pos)
    {
        bodies_[bid].setPosition(pos);
    }

    void SimpleDynamicsWorld::setOrientation(int bid, const Eigen::Quaterniond& orn)
    {
        bodies_[bid].setOrientation(orn);
    }

    void SimpleDynamicsWorld::setGravity(double x, double y, double z)
    {
        for (auto& body : bodies_)
        {
            body.setGravity(Eigen::Vector3d(x,y,z));
        }

        // set contact solver gravity;
        contact_solver.setGravity(Eigen::Vector3d(x,y,z));
    }

    bool SimpleDynamicsWorld::step()
    {
        updateCollisionTransforms();
        // perform collision detection.
        collision_manager.detectCollisions();
        // auto col_res = collision_manager.getCollisionResults();
        auto contacts = collision_manager.getAllContacts();

        if (contacts.size() > 0)
        {
            std::cout << "contact points: " << contacts.size() << std::endl;
            std::cout << contacts[0].objectIdA << " " << contacts[0].objectIdB << std::endl;
            std::cout << static_cast<Simbody*>(contacts[0].UserPointerA)->getName() << std::endl;
            std::cout << static_cast<Simbody*>(contacts[0].UserPointerB)->getName() << std::endl;
            std::cout << "------------------------------------------------" << std::endl;
        }

        // resolve contacts.
        if (!contacts.empty())
            resolveContacts(contacts);
        // integrate simulation.
        for (auto& body : bodies_)
        {
            if (!body.isStatic())
                body.update(t_step);
        }
        return true;
    }

    void SimpleDynamicsWorld::InitializeSimulationWorld(double simTimeStep)
    {
        colIds_list = collision_manager.getAllObjectIds();
        for(auto& id : colIds_list)
        {
            Collision::CollisionObjectData* col = collision_manager.getObject(id);
            // set user data pointer to COAL collision object as current
            // CollisionObjectData object.
            col->object->setUserData(static_cast<void*>(col));   
            col->userDataPointer = static_cast<void*>(&bodies_[col->simbody_id]);
        }
        // set timestep for each simbody.
        t_step = simTimeStep;
        for (auto& body : bodies_)
        {
            body.setTimeStep(t_step);
        }        
        _first_iteration = false;
    }

    void SimpleDynamicsWorld::updateCollisionTransforms()
    {
        for (int i = 0; i < colIds_list.size(); i++)
        {
            Collision::CollisionObjectData* col = collision_manager.getObject(i);
            Simbody body = bodies_[col->simbody_id];
            Eigen::Vector3d pos = body.getPosition() + col->rel_transform.getTranslation();
            Eigen::Quaterniond orn = col->rel_transform.getQuatRotation() * body.getOrientation();
            col->transform.setTransform(orn,pos); 
        }
        
    }

    void SimpleDynamicsWorld::resolveContacts(std::vector<Collision::Contact>& contactList)
    {
        // contact_solver.solve(contactList);
        p_solver.solve(contactList);
    }

} // namespace Dynamics
