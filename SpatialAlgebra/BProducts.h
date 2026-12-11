/*!

         $$$$$$$$$$$$$$$$$$$
         $   BProducts.h   $
         $$$$$$$$$$$$$$$$$$$

 @file BProducts.h
 @ingroup SpatialAlgebra
 date 20/02/2026
 
 by W.B. Yates
 
 ---
 
 @brief Spatial cross products (see Featherstone, RBDA, Section 2.9, page 23).

 All cross product operators in one handy file.

 The skew-symetric matrix operator (denoted $v\times$ and pronounced ‘v-cross’) is implemented here as arb::cross().
 In the RBDL codebase is is implemented as VectorCrossMatrix in SpatialAlgebraOperators.h

 @see https://en.wikipedia.org/wiki/Skew-symmetric_matrix
 
*/


#ifndef BPRODUCTS_H
#define BPRODUCTS_H


#ifndef BMATRIX6_H
#include "BMatrix6.h"
#endif


namespace arb
{

    /// Euclidian dot or inner product a·b.
    inline BScalar
    dot( const BVector3 &v1, const BVector3 &v2 )
    {
         return glm::dot(v1, v2);
    }
    
    /// Spatial dot or inner product a·b.
    inline BScalar
    dot( const BVector6 &v1, const BVector6 &v2 )
    {
        return arb::dot(v1.ang(), v2.ang()) + arb::dot(v1.lin(), v2.lin());
    }

    
    /// Euclidian cross product a⨉b.
    inline constexpr BVector3
    cross( const BVector3 &x, const BVector3 &y )
    {
        return glm::cross(x, y);
    }
    
    /// Euclidian skew-symmetric operator v⨉, (see RBDA, Section 2.8, eqn 2.23, page 21 and table 2.1, page 22).
    inline constexpr BMatrix3
    cross( const BVector3 &v )
    {
        return BMatrix3(   0.0,  v[2],  -v[1],
                         -v[2],   0.0,   v[0],
                          v[1], -v[0],   0.0 );
    }

    /// Extracts the 3D vector from a skew-symmetric matrix; the 'vee' operator in Lie algebra.
    inline constexpr BVector3
    uncross( const BMatrix3 &m )
    {
        return BVector3(m[1][2], m[2][0], m[0][1]);
    }
    
    /// Extracts the 6D vector from a skew-symmetric matrix; the 'vee' operator in Lie algebra.
    inline constexpr BVector6
    uncross( const BMatrix6 &m )
    {
        return BVector6(uncross(m.topLeft()), uncross(m.botLeft()));
    }

    /// Return arb::cross(v) * arb::cross(-v).
    inline  BMatrix3
    cross2t( const BVector3 &v )
    {
        const BScalar xx =  v[0] * v[0];
        const BScalar yy =  v[1] * v[1];
        const BScalar zz =  v[2] * v[2];
        const BScalar xy =  v[0] * v[1];
        const BScalar xz =  v[0] * v[2];
        const BScalar yz =  v[1] * v[2];

        return BMatrix3( yy + zz,    -xy,      -xz,
                           -xy,    xx + zz,    -yz,
                           -xz,      -yz,    xx + yy );
    }
    

    /// Return arb::cross(r) * m.
    inline constexpr BMatrix3
    cross_mult( const BVector3 &r, const BMatrix3 &m )
    {
        return BMatrix3(arb::cross(r, m[0]), arb::cross(r, m[1]), arb::cross(r, m[2]));
    }

    /// Euclidian outer product a⨂b.
    inline constexpr BMatrix3
    outer( const BVector3 &a, const BVector3 &b )
    {
        return glm::outerProduct(a, b);
    }

    /// Spatial outer product a⨂b.
    inline constexpr BMatrix6
    outer( const BVector6 &a, const BVector6 &b )
    {
        return BMatrix6( arb::outer(a.ang(), b.ang()), arb::outer(a.ang(), b.lin()),
                         arb::outer(a.lin(), b.ang()), arb::outer(a.lin(), b.lin()) );
    }


    /// Spatial motion cross product, (see RBDA, Section 2.9, eqn 2.29, page 23).
    inline constexpr BVector6
    crossm( const BVector6 &v, const BVector6 &m )
    {
        const BVector3 v_ang = v.ang();
        const BVector3 v_lin = v.lin();
        const BVector3 m_ang = m.ang();
        const BVector3 m_lin = m.lin();
        
        return BVector6(arb::cross(v_ang, m_ang), arb::cross(v_ang, m_lin) + arb::cross(v_lin, m_ang));
    }

    /// Spatial force cross product, (see RBDA, Section 2.9, eqn 2.30, page 23).
    inline constexpr BVector6
    crossf( const BVector6 &v, const BVector6 &f )
    {
         const BVector3 v_ang = v.ang();
         const BVector3 v_lin = v.lin();
         const BVector3 f_ang = f.ang();
         const BVector3 f_lin = f.lin();

         return BVector6(arb::cross(v_ang, f_ang) + arb::cross(v_lin, f_lin), arb::cross(v_ang, f_lin));
    }

    /// Spatial motion vector operator $v\times$, (see RBDA, Section 2.9, eqn 2.31, page 25).
    inline constexpr BMatrix6
    crossm( const BVector6 &v )
    {
         return BMatrix6(arb::cross(v.ang()), B_ZERO_3x3, arb::cross(v.lin()), arb::cross(v.ang()));
    }

    /// Spatial force vector operator $v\times^*$, (see RBDA, Section 2.9, eqn 2.32, page 25).
    inline constexpr BMatrix6
    crossf( const BVector6 &v )
    {
        return BMatrix6(arb::cross(v.ang()), arb::cross(v.lin()), B_ZERO_3x3, arb::cross(v.ang()));
    }

}


#endif




