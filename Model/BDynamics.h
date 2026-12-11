/*! 

         $$$$$$$$$$$$$$$$$$$
         $   BDynamics.h   $
         $$$$$$$$$$$$$$$$$$$

 @file BDynamics.h
 @ingroup Model
 date 20/02/2024
 
 by W.B. Yates
 
 ---
 
 @brief Algorithms for calculating the forward and inverse dynamics of a kinematic tree.
 
 Trees (and chains) of kinematic equations are used in robotics, computer games, and animation.
 In robotics _forward kinematics_ refers to the use of kinematic equations to compute the position of 
 an end-effector, such as a jointed robotic arm, from specified values for the joint parameters.

 The reverse calculation, that computes the joint parameters that achieve a specified arm position, 
 is known as _inverse kinematics_.

 BDynamics is an implementation of: 
 - the articulated-body algorithm (ABA),  
 - the composite rigid-body algorithm (CRBA), and 
 - the recursive Newton-Euler algorithm (RNEA)

 presented in: 
 "Rigid Body Dynamics Algorithms" (RBDA), R. Featherstone, Springer, 2008. 
 
 ABA is an example of a propagation algorithm, and it is the fastest known algorithm
 for calculating the forward dynamics of a kinematic tree with a computational complexity of $O(N_B)$,
 where $N_B$ is the number of bodies/joints. 
 This is the theoretical minimum for solving the forward dynamics problem (see RBDA, Section 7.3). 
 
 CRBA also calculates forward dynamics. In contrast to ABA, it forms an equation of motion for the whole system, and then solves it for the acceleration variables. Although CRBA is $O(N_B)^2$ it can match or slightly exceed the speed of the  $O(N_B)$
 ABA on trees with only a few bodies, or that are branched enough to have a small depth (see RBDA, Section 6.2).
 
 RNEA calculate the inverse dynamics of a kinematic tree. 
 It is the simplest, most efficient known algorithm for trees, and also has a computational complexity 
 of $O(N_B)$ (see RBDA, Section 5.3). 
 
 The implementations presented here are based on those in the RBDL library.
 
 The implemenations here do NOT depend on Eigen3, instead they depend soly on the 
 glm linear algebra library.
  
 It is straightforward to convert back to Eigen3 (although see 
 the note on Eigen3 and glm differences), or  replace glm with some other simple
 linear algebra library.
 
 
 @see https://en.wikipedia.org/wiki/Forward_kinematics
 @see https://en.wikipedia.org/wiki/Inverse_kinematics
 @see https://royfeatherstone.org
 @see https://github.com/rbdl/rbdl
 @see https://github.com/g-truc/glm

 
*/


#ifndef BDYNAMICS_H
#define BDYNAMICS_H


#ifndef BMODELSTATE_H
#include "BModelState.h"
#endif

#ifndef BMODEL_H
#include "BModel.h"
#endif

#ifndef BABINERTIA_H
#include "BABInertia.h"
#endif

#ifndef AMATRIX_H
#include "AMatrix.h"
#endif


typedef  std::vector<BVector6> BExtForce;


class BDynamics
{
    
public:
    
    BDynamics( void )=default;
    explicit BDynamics( int expected_dof );
    ~BDynamics( void )=default;
    
    
    /// @brief Computes forward dynamics with the Articulated Body algorithm (ABA).
    ///
    /// This function computes the generalized accelerations $qddot$ from the given model $m$ and model state $qstate$.
    /// It does this by using the recursive Articulated Body Algorithm that runs
    /// in $O(n_{dof})$ with $n_{dof}$ being the number of joints.
    ///
    /// @param[in,out] m  rigid body model
    /// @param[in,out] qstate  state  of the internal joints (positions, velocities, accelerations)
    /// @param[in] f_ext  external forces acting on the body in base/world coordinates (optional, defaults to empty)
    void
    forward( BModel &m, BModelState &qstate, const BExtForce &f_ext = BExtForce() ); 
    
    
    /// @brief Computes inverse dynamics with the recursive Newton-Euler algorithm (RNEA).
    ///
    /// This function computes the generalized forces tau from the given model $m$ and model state $qstate$.
    /// 
    /// @param[in,out] m      rigid body model
    /// @param[in,out] qstate  state of the internal joints (positions, velocities, accelerations)
    /// @param[in] f_ext   external forces acting on the body in base/world coordinates (optional, defaults to empty)
    void  
    inverse( BModel &m, BModelState &qstate, const BExtForce &f_ext = BExtForce() ); 
    

    /// @brief Computes the joint space inertia matrix by using the Composite Rigid Body Algorithm (CRBA).
    ///
    /// This function computes the joint space inertia matrix from a given model $m$ and
    /// the model state  $qstate$.
    ///
    /// @param[in,out]  m  rigid body model
    /// @param[in] qstate  state of the internal joints (positions, velocities, accelerations)
    /// @param[out] H  a matrix where the result will be stored in
    /// @param[in] update_kinematics  whether the kinematics should be updated (safer, but at a higher computational cost!)
    ///
    /// @note This function only evaluates the entries of H that are non-zero. 
    /// Before calling this function ensure that all other values
    /// have been set to zero.
    void 
    crba( BModel &m, const BModelState &qstate, BMatrix &H, bool update_kinematics = true );
    
    /// Calculate kinetic energy using H (calls crba).
    BScalar
    kinetic_energy( BModel &model, const BModelState &qstate );
    
private: 

    static void
    block_3_1(BMatrix& H, int dof_index_i, int dof_index_j, const BVector3 &val) 
    {
        H[dof_index_i][dof_index_j]   = val[0];
        H[dof_index_i+1][dof_index_j] = val[1];
        H[dof_index_i+2][dof_index_j] = val[2];
    }
    
    static void
    block_1_3(BMatrix& H, int dof_index_i, int dof_index_j, const BVector3 &val)
    {
        H[dof_index_i][dof_index_j]   = val[0];
        H[dof_index_i][dof_index_j+1] = val[1];
        H[dof_index_i][dof_index_j+2] = val[2];
    }

    static void
    block_3_3(BMatrix& H, int dof_index_i, int dof_index_j, const BMatrix3 &val)
    {
        for ( int i = 0; i < 3; ++i )
            for ( int j = 0; j < 3; ++j )
                H[i + dof_index_i][j + dof_index_j] = val[i][j];
    }

    //
    // forward algorithm (ABA)
    //
    
    // transient variables for joints with 1 degrees of freedom 
    // U_i, d_i and u_i (see  RBDA, equations 7.43, 7.44, and 7.45)
    std::vector<BVector6> m_dof1_U;        // $U_i = I_i^A  S_i$ 
    std::vector<BScalar>  m_dof1_d;        // $d_i = S_i^T U_i$
    std::vector<BScalar>  m_dof1_u;        // $u_i = \tau_i − S_i^T p_i^A$
   
    // transient variables for joints with 3 degrees of freedom
    std::vector<BMatrix63> m_dof3_U;
    std::vector<BMatrix3>  m_dof3_Dinv;
    std::vector<BVector3>  m_dof3_u;
    
    // transient variables for bodies
    std::vector<BABInertia> m_IA;  // spatial inertia $I_i^A$ (see RBDA, equation 7.37)
    std::vector<BVector6>   m_pA;  // spatial bias force $p_i^A$ (see RBDA, equation 7.38)
    
    //
    // inverse algorithm (RNEA)
    //
    std::vector<BVector6>  m_f;    // $f_i$ the net internal force acting on body $B_i$ (see RBDA, equation 5.9)
    
    //
    // composite rigid body algorithm (CRBA)
    //
    std::vector<BScalar> m_qdot_zero; // zero velocities
    std::vector<BRBInertia> m_Ic;     // I_c is the inertia of the subtree rooted at body i (equation 6.12, page 105)
    
};

#endif

//
