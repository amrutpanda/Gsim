#ifndef _CONTACT_SOLVER_HEADER_HPP
#define _CONTACT_SOLVER_HEADER_HPP

#include <ContactSolver.hpp>

namespace Contact
{
    class SequentialImpulseSolver : public ContactSolver
    {
    private:
        /* data */
    public:
         SequentialImpulseSolver() {};
         ~SequentialImpulseSolver() {};
    };
    
    
} // namespace Contact


#endif