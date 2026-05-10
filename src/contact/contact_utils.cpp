#include <contact_utils.hpp>

namespace Contact
{
    void computeContactFrame(Collision::Contact& c, Eigen::Vector3d& n, Eigen::Vector3d& t0, Eigen::Vector3d& t1)
    {
        n = c.normal;
        n.normalize();
        // choose a vector not parallel to n.
        Eigen::Vector3d ref(1.0, 0.0, 0.0);
        if (std::abs(n.dot(ref) > 0.9))
        {
            ref = Eigen::Vector3d(0.0, 1.0, 0.0);
        }

        // find the first normalized vector.
        t0 = n.cross(ref);
        t0.normalize();

        // find the second normalized vector.
        t1 = n.cross(t0);
        t1.normalize();
    }

    void computeRelativeVelocity(Collision::Contact& c)
    {
        Eigen::Vector3d velA = Eigen::Vector3d::Zero();
        Eigen::Vector3d velB = Eigen::Vector3d::Zero();

        auto bodyA = static_cast<Dynamics::Simbody*>(c.UserPointerA);
        auto bodyB = static_cast<Dynamics::Simbody*>(c.UserPointerB);

        if (bodyA && !bodyA->isStatic())
        {
            Eigen::Vector3d rA = c.position - bodyA->getPosition();
            velA = bodyA->linearVel + bodyA->angularVel.cross(rA);
        }

        if (bodyB && !bodyB->isStatic())
        {
            Eigen::Vector3d rB = c.position - bodyB->getPosition();
            velB = bodyB->linearVel + bodyB->angularVel.cross(rB);
        }

        c.c_relVel = velA - velB;
        c.c_normalVel = c.c_relVel.dot(c.normal);

        // find the tangential component.
        c.c_tangentialVel = (c.c_relVel - c.c_normalVel * c.normal).norm();

    }

    unsigned int classifyContact(Collision::Contact& c ,double threshold)
    {
        computeRelativeVelocity(c);
        unsigned int ret;
        if (c.c_normalVel > abs(threshold))
            ret = static_cast<unsigned int>(CONTACT_TYPE::SEPARATING);
        else if (c.c_normalVel < -abs(threshold))
            ret = static_cast<unsigned int>(CONTACT_TYPE::APPROACHING);
        else
            ret = static_cast<unsigned int>(CONTACT_TYPE::RESTING);
        return ret;
    }


    
} // namespace Contact

