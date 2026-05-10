#ifndef _CONTACT_UTILS_HEADER_HPP
#define _CONTACT_UTILS_HEADER_HPP

#include <Contact.hpp>
#include <Simbody.hpp>

namespace Contact
{

    enum class CONTACT_TYPE
    {
        APPROACHING = 0,
        RESTING,
        SEPARATING
    };

    void computeRelativeVelocity(Collision::Contact& c);
    void computeContactFrame(Collision::Contact& c, Eigen::Vector3d& n, Eigen::Vector3d& t0, Eigen::Vector3d& t1);
    unsigned int classifyContact(Collision::Contact& c ,double threshold);
    void combineMaterialProperties(Collision::Contact& c);
} // namespace Contact


#endif