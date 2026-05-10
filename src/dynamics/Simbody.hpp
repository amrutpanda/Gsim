#ifndef _SIM_BODY_HPP
#define _SIM_BODY_HPP

#include <iostream>
#include <Eigen/Dense>
#include <Eigen/Core>

namespace Dynamics
{
    class Simbody
    {
    private:
        bool Static = true;

        double dt = 0.016;

        Eigen::Vector3d _gravity;

        std::vector<int> col_ids;
        std::vector<Eigen::Vector3d> col_rel_position;
        std::vector<Eigen::Quaterniond> col_rel_orientation;

        int bodyId;
        std::string name;
    public:
        Simbody(const Eigen::Vector3d& pos,
                const Eigen::Quaterniond& orn = Eigen::Quaterniond::Identity(),
                double mass = 0.0, const Eigen::Matrix3d& Inertia = Eigen::Matrix3d::Identity(),
                const std::string& name = "");

        Eigen::Vector3d getPosition() {return position;}
        Eigen::Quaterniond getOrientation() {return orientation;}
        Eigen::Affine3d getTransform();

        void setPosition(const Eigen::Vector3d& pos) {position = pos;};
        void setOrientation(const Eigen::Quaterniond& orn) {orientation = orn;}
        void setTransform(const Eigen::Vector3d& pos, const Eigen::Quaterniond& orn);

        // void setBodyAndCollisionIds(int bodyId, int ColId);
        void setGravity(const Eigen::Vector3d& _g) {_gravity = _g;}
        void setTimeStep(double _dt) {dt = _dt;}

        void applyLinearImpulse(const Eigen::Vector3d& _linear_impulse);
        void applyAngularImpulse(const Eigen::Vector3d& _angular_impulse);

        void applyForce(const Eigen::Vector3d& force);
        void applyMoment(const Eigen::Vector3d& moment);

        void addCollisionShape(int cid, const Eigen::Vector3d& pos, const Eigen::Quaterniond& orn);
        std::vector<int>& getCollionObjectIds() {return col_ids;};

        std::string getName() const {return name;}
        double getMass() const {return mass;}
        bool isStatic() const {return Static;}

        void update(double dt, bool impulse_based_solver = false);

        ~Simbody() {};

        // public variables.

        Eigen::Vector3d position;
        Eigen::Quaterniond orientation;

        Eigen::Vector3d linearVel;
        Eigen::Vector3d angularVel;

        Eigen::Matrix3d I;
        double mass = 0.0;

        Eigen::Vector3d b_applied_force;
        Eigen::Vector3d b_applied_moment;

        Eigen::Vector3d b_cached_applied_force;
        Eigen::Vector3d b_cached_applied_moment;
    };
    
} // namespace Dynamics





#endif