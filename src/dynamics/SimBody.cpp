#include <Simbody.hpp>

namespace Dynamics
{
    Simbody::Simbody(const Eigen::Vector3d& pos,const Eigen::Quaterniond& orn,
                     double m, const Eigen::Matrix3d& Inertia, const std::string& _name)
    {
        position = pos;
        orientation = orn;
        mass = m;
        I = Inertia;
        name = _name;

        if (mass == 0.0)
            Static = true;
        else
            Static = false;

        linearVel.setZero();
        angularVel.setZero();

        b_cached_applied_force.setZero();
        b_cached_applied_moment.setZero();
    }

    void Simbody::addCollisionShape(int cid,const Eigen::Vector3d& pos,
                                    const Eigen::Quaterniond& orn)
    {
        col_ids.push_back(cid);
        col_rel_position.push_back(pos);
        col_rel_orientation.push_back(orn);
    }

    Eigen::Affine3d Simbody::getTransform()
    {
        Eigen::Affine3d m;
        m.translation() = position;
        m.linear() = orientation.toRotationMatrix();
        return m;
    }

    void Simbody::setTransform(const Eigen::Vector3d& pos, const Eigen::Quaterniond& orn)
    {
        position = pos;
        orientation = orn;
    }

    void Simbody::applyLinearImpulse(const Eigen::Vector3d& _linear_impulse)
    {
        if (!Static)
            linearVel = ( mass * linearVel + _linear_impulse)/mass;
    }

    void Simbody::applyAngularImpulse(const Eigen::Vector3d& _angular_impulse)
    {
        if (!Static)
            angularVel = I.inverse() * (I*angularVel + _angular_impulse);
    }

    void Simbody::applyForce(const Eigen::Vector3d& force)
    {
        b_applied_force += force;
        std::cout << name << " app force: " << b_applied_force.transpose() << "\n";
    }

    void Simbody::applyMoment(const Eigen::Vector3d& moment)
    {
        b_applied_moment += moment;
    }

    void Simbody::update(double dt,  bool impulse_based_solver)
    {
        std::cout << "body name: " << name << std::endl;
        // apply gravity force.
        std::cout << "Applied force w/o gravity: " << b_applied_force.transpose() << std::endl;
        b_applied_force += mass * _gravity;
        std::cout << "Applied force w gravity: " << b_applied_force.transpose() << std::endl;
        // apply impulses.
        if (!impulse_based_solver)
        {
            applyLinearImpulse(b_applied_force * dt);
            applyAngularImpulse(I* 0 * dt * Eigen::Vector3d::Ones());
        }

        // integrate position and orientation.

        position += linearVel * dt;
        
        double angle = angularVel.norm() * dt;

        if (angle < 1e-8) angle = 0;

        Eigen::Vector3d axis = angularVel.normalized();
        Eigen::Quaterniond dq(Eigen::AngleAxisd(angle,axis));

        orientation = dq * orientation;
        orientation.normalize();

        // save to cache
        b_cached_applied_force = b_applied_force;
        b_cached_applied_moment = b_applied_moment;

        // reset forces and moments.
        b_applied_force.setZero();
        b_applied_moment.setZero();
    }
    
} // namespace Dynamics
