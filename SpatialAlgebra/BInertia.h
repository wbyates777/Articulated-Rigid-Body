/*!

         $$$$$$$$$$$$$$$$$$
         $   BInertia.h   $
         $$$$$$$$$$$$$$$$$$

 @file BInertia.h
 @ingroup SpatialAlgebra
 date 06/01/2026
 
 by W.B. Yates
 
 ---
 
 @brief Standard 3D rotational inertia. Supports inertia at com (centre of mass) and inertia at origin.
 
 Interface class to help with setup of BBody, BRBInertia and BABInertia

 
 @code{.cpp}
 BInertia 
 sphere( BScalar mass, BScalar radius )
 {
     return BInertia(mass, BVector3((2.0/5.0) * mass * radius * radius));
 }

 BInertia 
 rectangle( BScalar mass, BScalar height, BScalar width, BScalar depth )
 {
     BVector3 diag;
     diag[0] = (1.0/12.0) * mass * (depth * depth + height * height); // x-width
     diag[1] = (1.0/12.0) * mass * (depth * depth + width * width);   // y-height
     diag[2] = (1.0/12.0) * mass * (width * width + height * height); // z-depth
 
     return BInertia(mass, diag);
 }
 
 BInertia 
 cylinder( BScalar mass, BScalar radius, BScalar length )
 {
     BVector3 diag;
     diag[0] = ((1.0 / 12.0) * mass * (3 * radius * radius + length * length)); // I_x
     diag[1] = ((1.0 / 12.0) * mass * (3 * radius * radius + length * length)); // I_y
     diag[2] = ((1.0 / 2.0) * mass * radius * radius);                          // I_z
     
     return BInertia(mass, diag);
 }
 @endcode
 
 
 @note mass m can be zero
 
 @see https://en.wikipedia.org/wiki/Moment_of_inertia
 @see https://en.wikipedia.org/wiki/Parallel_axis_theorem
 @see https://en.wikipedia.org/wiki/List_of_moments_of_inertia
 
*/


#ifndef BINERTIA_H
#define BINERTIA_H

#ifndef BSPATIALTYPES_H
#include "BSpatialTypes.h"
#endif

#ifndef BPRODUCTS_H
#include "BProducts.h"
#endif


class BInertia
{
    
public:
    
    BInertia( void )=default;
    constexpr BInertia( BScalar m, const BMatrix3 &I_o ) : m_mass(m), m_h(B_ZERO_3), m_I(I_o) {} 
    constexpr BInertia( BScalar m, const BVector3 &com, const BMatrix3 &I_com ) : m_mass(m), 
                                                                                  m_h(m * com), 
                                                                                  m_I(I_com + m * arb::cross2t(com)) {}
    
    constexpr BInertia( BScalar m, const BVector3 &com, const BVector3 &diag ) : m_mass(m), m_h(m * com), m_I(B_ZERO_3x3)
    {
        m_I[0][0] = diag[0];  m_I[1][1] = diag[1];  m_I[2][2] = diag[2]; 
        m_I += m_mass * arb::cross2t(com);
    }
    
    constexpr BInertia( BScalar m, const BVector3 &diag ) : m_mass(m), m_h(B_ZERO_3), m_I(B_ZERO_3x3)
    {
        m_I[0][0] = diag[0];  m_I[1][1] = diag[1];  m_I[2][2] = diag[2]; 
    }
    ~BInertia( void )=default;
    
    
    void
    clear( void ) { m_mass = 0.0;  m_h = B_ZERO_3;  m_I = B_ZERO_3x3; }
    
    void
    set( BScalar m, const BMatrix3 &I_o ) { m_mass = m;  m_h = B_ZERO_3;  m_I = I_o; }
    
    void
    set( BScalar m, const BVector3 &com, const BMatrix3 &I_com  ) 
    {
        m_mass = m;  m_h = m * com;  m_I = I_com + m * arb::cross2t(com);
    }
    
    /// Convert to inertia at body frame origin to matrix form.
    operator const BMatrix3&( void ) const { return m_I; }
 
    BScalar
    mass( void ) const { return m_mass; } 
    
    /// Magnitude and direction of linear momentum; first moment of mass.
    const BVector3&
    h( void ) const { return m_h; } 
    
    /// 3D-rotational inertia at body frame origin; second moment of mass.
    const BMatrix3&
    I( void ) const { return m_I; }

    /// 3D-rotational inertia at centre of mass (com).
    BMatrix3
    Icom( void ) const { return (m_mass < B_EPS) ? m_I : m_I - (arb::cross2t(m_h) / m_mass); }  
    
    /// Centre of mass (com).
    BVector3
    com( void ) const { return (m_mass < B_EPS) ? B_ZERO_3 : m_h / m_mass; }  
 
    /// Rotate the inertia.
    void
    rotate( const BMatrix3 &R ) 
    {
        m_h = R * m_h;  
        m_I = R * m_I * arb::transpose(R);
    }
    
    /// Shift the inertia using parallel axis theorem.
    void
    shift( const BVector3 &p )  
    {
        const BVector3 h_new = m_h + (m_mass * -p);
        const BMatrix3 px = arb::cross(-p); 
        const BMatrix3 hx = arb::cross(m_h);
        const BMatrix3 hx_new = arb::cross(h_new);
        
        m_I -= (px * hx) + (hx_new * px);
        m_h = h_new;
    }
    
    /// Transform inertia. This matches spatial transform X(E,r) (see BTransform).
    void
    transform( const BMatrix3& E, const BVector3 &r ) 
    {
        shift(r);
        rotate(E);
    }

    
    BInertia
    operator*( BScalar s ) const 
    { 
        BInertia retVal(*this);
        retVal *= s;
        return retVal; 
    }
    
    BInertia&
    operator*=( BScalar s )
    {
        m_mass *= s; m_h *= s; m_I *= s;
        return *this; 
    }
    
    BInertia
    operator/( BScalar s ) const 
    {        
        BInertia retVal(*this);
        retVal /= s;
        return retVal; 
    }
    
    BInertia&
    operator/=( BScalar s )
    {
        m_mass /= s; m_h /= s; m_I /= s;
        return *this; 
    }
    
    BInertia
    operator-( void ) const 
    { 
        BInertia retVal;
        retVal.m_mass = -m_mass; retVal.m_h = -m_h; retVal.m_I = -m_I;
        return retVal; 
    }
    
    BInertia 
    operator-( const BInertia &rhs ) const
    {
        BInertia retVal(*this);
        retVal -= rhs;
        return retVal;
    }
    
    BInertia& 
    operator-=( const BInertia &rhs )
    {
        m_mass -= rhs.m_mass; m_h -= rhs.m_h; m_I -= rhs.m_I;
        return *this; 
    }
    
    BInertia 
    operator+( const BInertia &rhs ) const
    {
        BInertia retVal(*this);
        retVal += rhs;
        return retVal;
    }
    
    BInertia&
    operator+=( const BInertia &rhs )
    {
        m_mass += rhs.m_mass; m_h += rhs.m_h; m_I += rhs.m_I;
        return *this; 
    }
    
    
    bool 
    operator==( const BInertia &v ) const 
    { 
        return (m_mass == v.m_mass) && (m_h == v.m_h) && (m_I == v.m_I);
    }
    
    bool 
    operator!=( const BInertia &v ) const 
    { 
        return (m_mass != v.m_mass) || (m_h != v.m_h) || (m_I != v.m_I);
    }
    
    /// Check the validity of this inertia.
    bool
    valid( void ) const 
    {
        if (m_mass < 0.0) 
            return false;
        
        // handle the massless case (valid for pure coordinate frames)
        if (m_mass == B_ZERO) 
            return (m_h == B_ZERO_3 && m_I == B_ZERO_3x3);
        
        // triangle inequality only strictly applies at com.
        const BMatrix3 I_c = Icom();
       
        if (I_c[0][0] <= 0 || I_c[1][1] <= 0 || I_c[2][2] <= 0) // ensure diagonal positivity
            return false;
        
        // triangle inequality check 
        const BScalar xx = I_c[0][0];
        const BScalar yy = I_c[1][1];
        const BScalar zz = I_c[2][2];
        const BScalar eps = BScalar(1E-9); 
        if ((xx + yy + eps < zz) || (xx + zz + eps < yy) || (yy + zz + eps < xx)) 
            return false;
        
        return true;
    }
    
    
    friend std::ostream&
    operator<<( std::ostream &ostr, const BInertia &m );
    
    friend std::istream& 
    operator>>( std::istream &istr, BInertia &m );
    
private:
    
    BScalar  m_mass; // total mass (kg) - zeroth moment of mass 
    BVector3 m_h;    // h = m_com * m_mass - first moment of mass (see RBDA, Section 2.12, page 31)
    BMatrix3 m_I;    // rotational inertia $I$ at body frame origin; second moment of mass 
 
};


/// Scalar multiplication.
inline BInertia 
operator*( BScalar s, const BInertia &m ) { return m * s; }

#ifndef GLM_FORCE_INTRINSICS
constexpr BInertia B_ZERO_INERTIA(B_ZERO, B_ZERO_3x3);
#else
const BInertia B_ZERO_INERTIA(B_ZERO, B_ZERO_3x3);
#endif

inline std::ostream&
operator<<( std::ostream &ostr, const BInertia &I )
{
    ostr << I.m_mass << '\n' << I.m_h << '\n' << I.m_I << '\n';
    return ostr;
}

inline std::istream& 
operator>>( std::istream &istr, BInertia &I )
{
    istr >> I.m_mass >> I.m_h >> I.m_I;
    return istr;
}


#endif

