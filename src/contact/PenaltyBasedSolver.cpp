#include <PenaltyBasedSolver.hpp>

namespace Contact
{
    void PenaltyBasedSolver::solve(std::vector<Collision::Contact>& contactList)
    {
        Eigen::Vector3d cForceA = Eigen::Vector3d::Zero();
        Eigen::Vector3d cForceB = Eigen::Vector3d::Zero();

        Eigen::Vector3d frForceA = Eigen::Vector3d::Zero();
        Eigen::Vector3d frForceB = Eigen::Vector3d::Zero();

        Eigen::Vector3d cMomentA = Eigen::Vector3d::Zero();
        Eigen::Vector3d cMomentB = Eigen::Vector3d::Zero();

        double mA, mB, pd;
        Eigen::Vector3d nA, nB, rVelA, rVelB;

        std::cout << "Started contact solving" << std::endl;

        for (auto& c : contactList)
        {
            cForceA.setZero();
            cForceB.setZero();

            computeContactFrame(c,n,t0,t1);
            computeRelativeVelocity(c);

            auto bodyA = static_cast<Dynamics::Simbody*>(c.UserPointerA);
            auto bodyB = static_cast<Dynamics::Simbody*>(c.UserPointerB);

            mA = bodyA->mass;
            mB = bodyB->mass;

            rVelA = c.c_relVel;
            rVelB = -rVelA;

            pd = c.penetration_depth;
            std::cout << "penetration depth: " << pd << std::endl;
            nA = c.normal;
            nB = -nA;
            std::cout << "contact normalA: " << nA.transpose() << std::endl;
            std::cout << "contact normalB: " << nB.transpose() << std::endl;

            std::cout << "contact ForceA: " << cForceA.transpose() << std::endl;
            std::cout << "contact ForceB: " << cForceB.transpose() << std::endl;
            if (!bodyA->isStatic())
            {
                std::cout << "computing contact force for : " << bodyA->getName() << std::endl;
                std::cout << "gravity force: " << (mA * _g).transpose() << std::endl;
                std::cout << "spring force: " << (-k1 * pd * n).transpose() << std::endl;
                std::cout << "damping force: " << ( k2 * mA * rVelA).transpose() << std::endl;
                cForceA = - k1 * pd * nA + k2 * mA * rVelA;
                std::cout << "Normal force w/o bias: " << cForceA.transpose() << std::endl;
                computeBiasForce(cForceA,nA,bodyA);
                std::cout << "Normal force: " << cForceA.transpose() << std::endl;
                bodyA->applyForce(cForceA);
                // friction force.
                // frForceA = c.c_friction * (c.c_tangentialVel.)
                // frForceA = c.c_friction * cForceA * t0 + c.c_friction * cForceA * t1;
                // bodyA->applyForce(frForceA);
                // compute moment.
                // bodyA->applyMoment((c.position - bodyA->position).cross(frForceA));
            }
            if (!bodyB->isStatic())
            {
                std::cout << "computing contact force for : " << bodyB->getName() << std::endl;
                std::cout << "gravity force: " << (mB * _g).transpose() << std::endl;
                std::cout << "spring force: " << (-k1 * pd * nB).transpose() << std::endl;
                std::cout << "damping force: " << ( k2 * mB * rVelB).transpose() << std::endl;

                cForceB = - k1 * pd * nB + k2 * mB * rVelB;
                std::cout << "Normal force w/o bias: " << cForceB.transpose() << std::endl;
                computeBiasForce(cForceB,nB,bodyB);
                std::cout << "Normal force: " << cForceB.transpose() << std::endl;
                bodyB->applyForce(cForceB);
                // friction force.
                // frForceB = c.c_friction * cForceB * t0 + c.c_friction * cForceB * t1;
                // bodyB->applyForce(frForceB);
                // compute moment.
                // bodyB->applyMoment((c.position - bodyB->position).cross(frForceB));
            }

            // TODO: need to compute friction force and moment too; 

            // reset forces and moments to zero.
            cForceA.setZero();
            cForceB.setZero();

            cMomentA.setZero();
            cMomentB.setZero();
        }
        std::cout << "Finished contact solving" << std::endl;
        std::cout << "===============================================================\n";

    }

    void PenaltyBasedSolver::computeBiasForce(Eigen::Vector3d& _F, const Eigen::Vector3d& n_ ,
                                                    const Dynamics::Simbody* _body)
    {
        Eigen::Vector3d pF = (_g.dot(n_)/n_.norm()) * n_ ;
        for (size_t i = 0; i < 3; ++i)
        {
            pF(i) = std::max(0.0,_g(i) * pF(i));
        }
        std::cout << "cached force: " << (_body->b_cached_applied_force).transpose() << std::endl;
        std::cout << "gravity bias: " << (k3 * ( _body->b_cached_applied_force +0* _body->mass * _g)).transpose() << std::endl;
        _F += k3 * (_body->b_cached_applied_force +0* _body->mass * _g);
    }
} // namespace Contact
