/*!

         $$$$$$$$$$$$$$$$$$$$
         $   BRBInertia.h   $
         $$$$$$$$$$$$$$$$$$$$
 
 @file BRBInertia.h
 @ingroup SpatialAlgebra
 date 20/02/2024
 
 by W.B. Yates
 
 ---
 
 @brief A compact representation of spatial rigid body inertia (see Featherstone, RBDA, Section 2.13, page 32).
 
 A compact represention of the distribution of mass in a rigid body
 consisting of three moments of mass:
 - the zeroth moment - total mass m,
 - the first moment  - h = com * mass (where com is centre of mass), and
 - the second moment - 3D rotational inertia I_o at body coordinate frame origin.

 where $h$ is the magnitude and direction of the body’s linear momentum (see RBDA, Section 2.12, page 31).
 
 3D Rotational inertia can be specified at the centre of mass (com), denoted I_com, or
 at the origin of a coordinate frame, denoted I_o. If com is B_ZERO_3 then com and the frame origin coincide and
 I_com == I_o. If com is non-zero I_com can be translated to the coordinate frame origin, and I_o.
 
 Spatial Inertia can also be represented as a 6D spatial matrix defined by

         |  I_o      hx  |
         |   -hx     M   |

 where
 
     I_o is the rotational inertia at body frame origin
     hx = arb::cross(h) is the generalised inertia matrix
     M = m * B_IDENTITY_3x3 is the generalised mass
 
 
 @note when com = B_ZERO_3, I_o and I_com are identical as arb::cross(m_com) and arb::cross(-m_com) are zero.
 @note BMatrix3(m_mass) == (B_IDENTITY_3x3 * m_mass)
 @note arb::cross(-m_h) == arb::transpose(arb::cross(m_h)) (see RBDA, table 2.1, page 22),
 @note arb::cross(m_h) ==  m_mass * arb::cross(m_com)
 @note arb::cross(m_h) * arb::cross(-m_h) != m_mass * arb::cross(m_com) * arb::cross(-m_com)

 @see https://en.wikipedia.org/wiki/Moment_(physics)
 @see https://en.wikipedia.org/wiki/Moment_of_inertia
 @see https://en.wikipedia.org/wiki/List_of_moments_of_inertia

 
*/


#ifndef BRBINERTIA_H
#define BRBINERTIA_H


#ifndef BINERTIA_H
#include "BInertia.h"
#endif

#ifndef BMATRIX6_H
#include "BMatrix6.h"
#endif

#ifndef BMATRIX63_H
#include "BMatrix63.h"
#endif

#ifndef BPRODUCTS_H
#include "BProducts.h"
#endif


class BRBInertia
{

public:

    BRBInertia( void )=default;
    /// The moments of mass; zero, one, and two.
    /// @note Mass can be 0.
    constexpr BRBInertia( BScalar mass, const BVector3 &h, const BMatrix3 &I_o ): m_mass(mass), m_h(h), m_I(I_o) {}
    constexpr BRBInertia( const BInertia &I ): m_mass(I.mass()), m_h(I.h()), m_I(I.I()) {}
    explicit BRBInertia( const BMatrix6 &I ) { set(I); }
    ~BRBInertia( void )=default;
    
    
    /// Convert to 6x6 matrix form (see RBDA, Section 2.13, eqn 2.63, page 33).
    operator BMatrix6( void ) const
    {
        return BMatrix6( m_I, arb::cross(m_h), arb::cross(-m_h), BMatrix3(m_mass) );
    }
    
    
    void
    clear( void ) { m_mass = 0.0; m_h = B_ZERO_3; m_I = B_ZERO_3x3; }
    
    void
    set( const BInertia &I ) { m_mass = I.mass(); m_h = I.h(); m_I = I.I(); }
    
    void
    set( const BMatrix6 &I )
    {
        m_mass = I[3][3]; m_h = arb::uncross(I.topRight()); m_I = I.topLeft();
    }

    /// Total mass; zeroth moment of mass.
    BScalar
    mass( void ) const { return m_mass; }

    ///  Magnitude and direction of linear momentum; first moment of mass.
    const BVector3&
    h( void ) const { return m_h; }
    
    /// 3D-rotational inertia at body frame origin; second moment of mass.
    const BMatrix3&
    I( void ) const { return m_I; }
    
    /// 3D-rotational inertia at centre of mass (com).
    BMatrix3
    Icom( void ) const { return m_I - m_mass * arb::cross2t(com()); }
 
    /// Centre of mass (com) in body coordinates.
    BVector3
    com( void ) const { return (m_mass < B_EPS) ? B_ZERO_3 : (m_h / m_mass); }

    
    BRBInertia
    operator*( BScalar s ) const { return BRBInertia( m_mass * s, m_h * s, m_I * s ); }
    
    BRBInertia&
    operator*=( BScalar s )
    {
        m_mass *= s; m_h *= s; m_I *= s;
        return *this;
    }
    
    BRBInertia
    operator/( BScalar s ) const { return BRBInertia( m_mass / s, m_h / s, m_I / s ); }
    
    BRBInertia&
    operator/=( BScalar s )
    {
        m_mass /= s; m_h /= s; m_I /= s;
        return *this;
    }
    
    BRBInertia
    operator-( void ) const { return BRBInertia(-m_mass, -m_h, -m_I); }
    
    BRBInertia
    operator-( const BRBInertia &rhs ) const
    {
        return BRBInertia( m_mass - rhs.m_mass, m_h - rhs.m_h, m_I - rhs.m_I );
    }
    
    BRBInertia&
    operator-=( const BRBInertia &rhs )
    {
        m_mass -= rhs.m_mass; m_h -= rhs.m_h; m_I -= rhs.m_I;
        return *this;
    }
    
    BRBInertia
    operator+( const BRBInertia &rhs ) const
    {
        return BRBInertia( m_mass + rhs.m_mass, m_h + rhs.m_h, m_I + rhs.m_I );
    }
    
    BRBInertia&
    operator+=( const BRBInertia &rhs )
    {
        m_mass += rhs.m_mass; m_h += rhs.m_h; m_I += rhs.m_I;
        return *this;
    }
    
    BVector6
    operator*( const BVector6 &v ) const
    {
        const BVector3 v_ang = v.ang();
        const BVector3 v_lin = v.lin();
        const BVector3 ang   = (m_I * v_ang) + arb::cross(m_h, v_lin);
        const BVector3 lin   = (m_mass * v_lin) - arb::cross(m_h, v_ang);
        return BVector6(ang, lin);
    }

    BMatrix63
    operator*( const BMatrix63 &v ) const
    {
        const BMatrix3 m_ang = v.top();
        const BMatrix3 m_lin = v.bot();
        const BMatrix3 ang   = (m_I * m_ang) + arb::cross_mult(m_h, m_lin);
        const BMatrix3 lin   = (m_mass * m_lin) - arb::cross_mult(m_h, m_ang);
        return BMatrix63(ang, lin);
    }
    
    bool
    operator==( const BRBInertia &v ) const
    {
        return (m_mass == v.m_mass) && (m_h == v.m_h) && (m_I == v.m_I);
    }
    
    bool
    operator!=( const BRBInertia &v ) const
    {
        return (m_mass != v.m_mass) || (m_h != v.m_h) || (m_I != v.m_I);
    }
    
    
    friend std::ostream&
    operator<<( std::ostream &ostr, const BRBInertia &m );
    
    friend std::istream&
    operator>>( std::istream &istr, BRBInertia &m );
    
private:

    BScalar  m_mass; // total mass (kg) - zeroth moment of mass
    BVector3 m_h;    // linear momentum h = m_com * m_mass - first moment of mass (see RBDA, Section 2.12, page 31)
    BMatrix3 m_I;    // rotational inertia $I$ at body frame origin; second moment of mass
};

#ifndef GLM_FORCE_INTRINSICS
constexpr BRBInertia B_ZERO_RBI(B_ZERO, B_ZERO_3, B_ZERO_3x3);
#else
const BRBInertia B_ZERO_RBI(B_ZERO, B_ZERO_3, B_ZERO_3x3);
#endif

/// Scalar multiplication.
inline BRBInertia
operator*( BScalar s, const BRBInertia &m ) { return m * s; }

namespace arb
{
    /// Schur complement - analytical inverse, (see RBDA, Section 2.15, eqn 2.74,  page 36)
    /// @see https://en.wikipedia.org/wiki/Schur_complement
    /// @warning ensure arb::inverse(m) exists i.e. arb::isinvertible(m)
    inline constexpr BMatrix6
    inverse( const BRBInertia &I )
    {
        assert(I.mass() != 0.0);
        const BMatrix3 invI(arb::inverse(I.Icom()));
        const BMatrix3 invM(B_ONE / I.mass());
        const BVector3 com(I.com());
        
        return BMatrix6(           invI,                       invI * arb::cross(-com),
                        arb::cross(com) * invI,  invM + arb::cross(com) * invI * arb::cross(-com) );
    }

    inline bool
    isnan(const BRBInertia &I)
    {
        return (isnan(I.mass()) || isnan(I.h()) || isnan(I.I()));
    }
}


inline std::ostream&
operator<<( std::ostream &ostr, const BRBInertia &m )
{
    ostr << m.m_mass << '\n' << m.m_h << '\n'  << m.m_I << '\n';
    return ostr;
}

inline std::istream&
operator>>( std::istream &istr, BRBInertia &m )
{
    istr >> m.m_mass >> m.m_h >> m.m_I;
    return istr;
}

#endif



