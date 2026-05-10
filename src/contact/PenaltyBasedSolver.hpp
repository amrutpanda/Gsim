#ifndef _PENALTYBASEDSOLVER_HPP
#define _PENALTYBASEDSOLVER_HPP

#include <ContactSolver.hpp>

namespace Contact
{
    class PenaltyBasedSolver : public ContactSolver
    {
    private:
        double k1 = 10;
        double k2 = -1;
        double k3 = 0.99;

        void computeBiasForce(Eigen::Vector3d& _F,const Eigen::Vector3d& n_ ,
                                const Dynamics::Simbody* _body);

    public:
        PenaltyBasedSolver(const Eigen::Vector3d& _g = Eigen::Vector3d(0,0, -9.81)) : ContactSolver(_g) {};
        ~PenaltyBasedSolver() {};

        void solve(std::vector<Collision::Contact>& ContactList) override;
        void computeFrctionalForceAndMoment(Collision::Contact& c);

    };
    
    
} // namespace Contact


#endif // _PENALTYBASEDSOLVER_HPP