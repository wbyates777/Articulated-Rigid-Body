/*!

         $$$$$$$$$$$$$$$$$$$$$$
         $   BExponential.h   $
         $$$$$$$$$$$$$$$$$$$$$$

 @file BExponential.h
 @ingroup SpatialAlgebra
 date 04/04/2026
 
 by W.B. Yates
 
 ---
 
 @brief Exponential and logarithmic maps between motion vectors (twists) and spatial transforms.

 For a motion vector $v = (w, v_lin)$, the spatial transform $X = exp(v)$ has the form

    E = exp(w)              (Rodrigues' formula)
    r = -J(w) v_lin         (J is the left Jacobian of SO(3))

 in the BTransform convention (see BTransform.h). The log mapping is the inverse of exp:

    log( exp(v) ) = v       whenever the rotation angle |w| < pi

 For larger angles the rotation wraps, and log returns the equivalent vector with |w| <= pi.
 

 Lie group terminology:
    - SE(3): Lie group of rigid body transforms (BTransform),
    - se(3): its Lie algebra, the tangent space at the identity (motion vectors or twists),
    - SO(3): Lie group of rotations (BMatrix3), and so(3) its Lie algebra,
    - exp: se(3) --> SE(3)
    - log: SE(3) --> se(3).
 

 @note $arb::cross(w) * arb::cross(w) == arb::outer(w,w) - (arb::dot(w,w) * B_IDENTITY_3x3)$;
 @note Euler vector w - where length |w| < pi is angle of rotation, and direction axis = arb::normalize(w) is the axis of rotation.
 
 @see "Modern Robotics", Lynch and Park, 2017.
 @see "Lie Groups for 2D and 3D Transformations", Ethan Earle, 2017.
 @see https://en.wikipedia.org/wiki/3D_rotation_group

*/



#ifndef BEXPONENTIAL_H
#define BEXPONENTIAL_H


#ifndef BTRANSFORM_H
#include "BTransform.h"
#endif

#ifndef BADJOINT_H
#include "BAdjoint.h"
#endif

namespace arb {
    
    //
    // exp
    //
    
    /// Rotation exponential so(3) -> SO(3) via Rodrigues' formula.
    inline BMatrix3
    exp( const BVector3 &w )
    {
        using std::sin;
        using std::cos;
        
        const BScalar theta = arb::length(w);
        const BMatrix3 I(B_IDENTITY_3x3);
        const BMatrix3 W = arb::cross(w);
        
        if (theta < B_SMALL_THETA)
        {
            const BScalar theta2 = theta * theta;
            const BScalar A = B_ONE  - theta2 * BScalar(1.0/6.0);
            const BScalar B = B_HALF - theta2 * BScalar(1.0/24.0);
            return I + A * W + B * (W * W);
        }
        
        const BScalar A = sin(theta) / theta;
        const BScalar C = sin(B_HALF * theta) / (B_HALF * theta);
        const BScalar B = B_HALF * C * C;    // equals (1 - cos θ) / θ²

        return I + A * W + B * (W * W);
    }
    
    /// Left Jacobian of SO(3)
    inline BMatrix3
    leftJacobian( const BVector3 &w )
    {
        using std::sin;
        using std::cos;
        
        const BScalar theta = arb::length(w);
        const BMatrix3 I(B_IDENTITY_3x3);
        const BMatrix3 W = arb::cross(w);
        
        // Taylor series: I + 1/2 [w]x + 1/6 [w]x^2
        if (theta < B_SMALL_THETA)
        {
            return I + B_HALF * W + BScalar(1.0 / 6.0) * (W * W);
        }
        
        const BScalar A = (1.0 - cos(theta)) / (theta * theta);
        const BScalar B = (theta - sin(theta)) / (theta * theta * theta);
        
        return I + A * W + B * (W * W);
    }

    /// Exponential map exp : se(3) -> SE(3) where v is a motion vector (twist)
    inline BTransform
    exp( const BVector6 &v )
    {
        const BVector3 w = v.ang();
        const BVector3 l = v.lin();
        
        // rotation
        const BMatrix3 E = exp(w);
        
        const BMatrix3 J = leftJacobian(w);
        //const BVector3 r = -(J * l);
        const BVector3 r = -(arb::transpose(E) * (J * l));
        return BTransform(E, r);
    }
    
    //
    // log
    //
        

    /// Logarithm log : SO(3) -> so(3). Returns the rotation vector with |w| in [0, pi].
    inline BVector3
    log( const BMatrix3 &R )
    {
        using std::atan2;
        
        const BVector3 a = arb::uncross(R - arb::transpose(R)) * B_HALF;   // sin θ * axis
        const BScalar  s = arb::length(a);                                 // sin θ
        const BScalar  c = B_HALF * (arb::trace(R) - B_ONE);               // cos θ
        const BScalar theta = atan2(s, c);
        
        if (theta < B_SMALL_THETA)
            return a * (B_ONE + theta * theta / BScalar(6));   // θ / sin θ
        
        if (c > B_ZERO)                                    // θ < π/2
            return a * (theta / s);
        
        // θ >= π/2: M = (1 - cos θ) n nᵀ, where n is the unit axis
        const BMatrix3 M = B_HALF * (R + arb::transpose(R)) - c * BMatrix3(B_IDENTITY_3x3);
        
        // M is symmetric; take the column with the largest diagonal entry
        BVector3 n;
        if (M[0][0] >= M[1][1] && M[0][0] >= M[2][2])
            n = BVector3(M[0][0], M[1][0], M[2][0]);
        else if (M[1][1] >= M[2][2])
            n = BVector3(M[0][1], M[1][1], M[2][1]);
        else
            n = BVector3(M[0][2], M[1][2], M[2][2]);
        
        n = arb::normalize(n);
        if (arb::dot(n, a) < B_ZERO)
            n = -n;
        
        return n * theta;
    }

    /// Inverse of leftJacobian(w), using the closed form with cot(theta/2).
    inline BMatrix3
    leftJacobianInverse( const BVector3 &w )
    {
        using std::tan;
        
        const BScalar theta = arb::length(w);
        const BMatrix3 I = B_IDENTITY_3x3;
        const BMatrix3 W = arb::cross(w);
        
        if (theta < B_SMALL_THETA)
        {
            return I - B_HALF * W + BScalar(1.0 / 12.0) * (W * W);
        }
        
        const BScalar half_theta = B_HALF * theta;
        const BScalar cot_half_theta = B_ONE / tan(half_theta);
        
        const BScalar A = (1.0 - half_theta * cot_half_theta);
        const BScalar B = B_ONE / (theta * theta);
        
        return I - B_HALF * W + (A * B) * (W * W);
    }
    
    /// Logarithm map log : SE(3) -> se(3): returns the motion vector v with arb::exp(v) == X.
    inline BVector6
    log( const BTransform &X )
    {
        const BMatrix3 &R = X.E();
        
        // angular part
        const BVector3 w = log(R);
        
        // linear part - v = J^{-1}(w) * p
        const BMatrix3 Jinv = leftJacobianInverse(w);
        const BVector3 p    = -(R * X.r());
        const BVector3 v    = Jinv * p;
        
        return BVector6(w, v);
    }
   
    /// Matrix exponential of a 6x6 motion generator m = arb::crossm(v).
    inline BMatrix6
    expm( const BMatrix6 &m )  { return arb::toMotion(exp(uncross(m))); }

    /// Matrix logarithm of a transform X. Returns the 6x6 motion generator arb::crossm(log(X)).
    inline BMatrix6
    logm( const BTransform &X )  { return arb::crossm(log(X)); }
    
    /// Matrix logarithm of a 6x6 motion transform matrix X (as returned by BMatrix6(BTransform)).
    inline BMatrix6
    logm( const BMatrix6 &X )
    {
        const BMatrix3 E  = X.topLeft();
        const BMatrix3 ET = arb::transpose(E);
        const BMatrix3 Z  = X.botLeft() * ET;
        const BVector3 r  = ET * (-arb::uncross(Z));
        return arb::logm(BTransform(E, r));
    }

}

#endif





