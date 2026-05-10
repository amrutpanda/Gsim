#ifndef _CONTACTSOLVER_HPP
#define _CONTACTSOLVER_HPP

#include <Contact.hpp>
#include <contact_utils.hpp>

namespace Contact
{

    enum CONTACT_SOLVER_TYPE
    {
        IMPULSE = 0,
        PENALTY
    };

    class ContactSolver
    {
    private:
        
    public:
        ContactSolver(const Eigen::Vector3d& _g = Eigen::Vector3d(0,0, -9.81)) : _g(_g) {};
        virtual ~ContactSolver() {};

        void setGravity(const Eigen::Vector3d& _gravity) {_g = _gravity;}
        void setSolverType(int type = PENALTY) {solver_type = type;};
        int getSolverType() const {return solver_type;};

        virtual void solve(std::vector<Collision::Contact>& ContactList) {};
        virtual void solve(Collision::Contact& c) {};

        Eigen::Vector3d n;
        Eigen::Vector3d t0;
        Eigen::Vector3d t1;

        Eigen::Vector3d _g;
        int solver_type = -1;

    };
    
    
} // namespace Contact


#endif // _CONTACTSOLVER_HPP