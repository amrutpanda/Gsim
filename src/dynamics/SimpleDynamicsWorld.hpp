#ifndef _SIMPLE_DYNAMICS_WORLD_HPP
#define _SIMPLE_DYNAMICS_WORLD_HPP

#include <Simbody.hpp>
#include <CollisionManager.hpp>
#include <ContactSolver.hpp>
#include <PenaltyBasedSolver.hpp>

namespace Dynamics
{
    class SimpleDynamicsWorld
    {
    private:
        std::vector<Simbody> bodies_;
        Collision::CollisionManager collision_manager;
        Eigen::Vector3d g = Eigen::Vector3d(0,0, -9.81); // gravity vector;
        double t_step = 0.016;
        int simbodyId = -1;
        bool _first_iteration = true;
        std::vector<int> colIds_list;

        Contact::ContactSolver contact_solver;
        Contact::PenaltyBasedSolver p_solver;

        void resolveContacts(std::vector<Collision::Contact>& contactList);
    public:
        SimpleDynamicsWorld() {};
        ~SimpleDynamicsWorld() {};

        [[nodiscard]] int addBody(const Eigen::Vector3d& pos,
                const Eigen::Quaterniond& orn = Eigen::Quaterniond::Identity(),
                double mass = 0.0, const Eigen::Matrix3d& Inertia = Eigen::Matrix3d::Identity(),
                const std::string& name = "");
        void addBoxShape(int id, double half_x, double half_y, double half_z, 
                            const Eigen::Vector3d& pos_in_CoM = Eigen::Vector3d::Zero(),
                            const Eigen::Quaterniond& orn_in_CoM = Eigen::Quaterniond::Identity());
        void addSphereShape(int id, double radius,
                            const Eigen::Vector3d& pos_in_CoM = Eigen::Vector3d::Zero(),
                            const Eigen::Quaterniond& orn_in_CoM = Eigen::Quaterniond::Identity());
        void addCylinderShape(int id, double radius, double halflength,
                              const Eigen::Vector3d& pos_in_CoM = Eigen::Vector3d::Zero(),
                              const Eigen::Quaterniond& orn_in_CoM = Eigen::Quaterniond::Identity());
        void addCapsuleShape(int id, double radius, double halflength,
                            const Eigen::Vector3d& pos_in_CoM = Eigen::Vector3d::Zero(),
                            const Eigen::Quaterniond& orn_in_CoM = Eigen::Quaterniond::Identity());
        
        void setTransform(int id, const Eigen::Vector3d& pos, 
                          const Eigen::Quaterniond& orn);
        void setPosition(int id, const Eigen::Vector3d& pos);
        void setOrientation(int id, const Eigen::Quaterniond& orn);

        void setGravity(double x, double y, double z);
        void setSimTimeStep(double tstep) {t_step = tstep;}

        void setContactSolver(Contact::ContactSolver& solver) {contact_solver = solver;}
        bool step();
        bool internalStep();
        /**
         * @brief This function must be called before running the simulation loop.
        */
        void InitializeSimulationWorld(double simTimeStep = 0.016);

        void updateCollisionTransforms();

        Eigen::Vector3d getPosition(int id);
        Eigen::Quaterniond getOrientation(int id);

        Eigen::Affine3d getTransform(int id);

        
    };
    
    
} // namespace Dynamics

#endif