/*!

         $$$$$$$$$$$$$$$$$$$$
         $   BTransform.h   $
         $$$$$$$$$$$$$$$$$$$$

 @file BTransform.h
 @ingroup SpatialAlgebra
 date 20/02/2024
 
 by W.B. Yates
 
 ---


 @brief A compact representation of spatial (Plücker) Transforms
 (see Featherstone, RBDA, Section 2.8, page 20, and Appendix A3, page 245).
 
 Convention: A spatial transform X(E, r) is parameterized by rotation E
 (mapping base vectors to body vectors, so E^T maps body to base) and
 translation r (position of the body-frame origin in base coordinates).

 Homogeneous forms (matching BHomogeneous.h):
        body -> base : [[E^T,    r], [0, 1]]  =>  p_base = E^T * p_body + r
        base -> body : [[E,  -E * r], [0, 1]]  =>  p_body = E * (p_base - r)
 
 Points:
        X.apply(p)          = E * (p - r)      base coordinates -> body coordinates
        X.applyTranspose(p) = E^T * p + r      body coordinates -> base coordinates

 Motion vectors transform by X while force vectors transform by the dual
 X^* = X^{-T} (see Featherstone, RBDA, Section 2.6, eq. 2.13, p. 18).
 

 
 This class employs a compact representation of spatial transformations.
 Instead of using a full 6x6 matrix, the class only stores a 3x3  rotation matrix $E$
 and a 3D translation vector $r$ to represent a spatial transformation.
 It also provides some efficient matrix operations such as composition
 and transformation of spatial vectors.
 
 The spatial methods of BTransform have been tested against and match numerically the Eigen3 RBDL function:
 
 @code{.cpp}
 SpatialMatrix toMatrix () const {
   Matrix3d _Erx =
     E * Matrix3d (
         0., -r[2], r[1],
         r[2], 0., -r[0],
         -r[1], r[0], 0.
         );
   SpatialMatrix result;
   result.block<3,3>(0,0) = E;
   result.block<3,3>(0,3) = Matrix3d::Zero();
   result.block<3,3>(3,0) = -_Erx;
   result.block<3,3>(3,3) = E;

   return result;
 }
 @endcode


 
 A spatial transform $X$ as a block 6x6 matrix in this implementation has the form:

         |     E      0  |
         | -E * rx    E  |

 where rx = arb::cross(r) (see BTransform::operator BMatrix6()).
 
 The remaining transforms have analytic block definitions (which differ from
 the usual matrix definitions) for inverse and transpose:

 
         X       =  |     E      0  |
                    | -E * rx    E  |
 
         X^{-1}  =  |    E^T      0  |
                    | rx * E^T   E^T |
         
         X^T     =  | E^T    rx * E^T |
                    |  0         E^T  |
         
         X^*  =     | E  -E * rx |
                    | 0      E   |
         
 where  X^* = X^{-T} (see RBDA, page 22).
 
 When transforming a spatial inertia $I$ by a spatial transform $X$ (see RBDA, eqn 2.66, page 34)
 
            X.apply(I)           = X^* I X^{-1}
            X.applyTranspose(I)  = X^T I X
 

 @note BMatrix3 $E$ is a rotation; the transpose of a rotation $E^T$ is also its inverse $E^{-1}$
 @note As $(A * B)^T == B^T * A^T$ and $rx^T == -rx$, then $(-rx * E)^T == E^T * rx$
       where the two negatives cancel out
 @see https://en.wikipedia.org/wiki/Rotation_matrix
 @see https://en.wikipedia.org/wiki/Frame_of_reference
 
*/




#ifndef BTRANSFORM_H
#define BTRANSFORM_H


#ifndef BRBINERTIA_H
#include "BRBInertia.h"
#endif

#ifndef BABINERTIA_H
#include "BABInertia.h"
#endif


class BTransform
{
    
public:
    
    BTransform( void )=default;
    /// First we translate then we rotate i.e. Xrot(glm::radians(theta), axis) * Xtrans(trans);
    constexpr BTransform( const BMatrix3 &rot, const BVector3 &trans = B_ZERO_3 ): m_E(rot), m_r(trans) {}
    constexpr explicit BTransform( const BVector3 &trans ): m_E(B_IDENTITY_3x3), m_r(trans) {}
    ~BTransform( void )=default;
    
    void
    clear( void ) {  m_E = B_IDENTITY_3x3; m_r = B_ZERO_3; }

   
    /// Convert to a 6x6 motion matrix form (equivalent to arb::toMotion() in BAdjoint.h).
    operator BMatrix6( void ) const
    {
        return BMatrix6( m_E, B_ZERO_3x3, -m_E * arb::cross(m_r), m_E );
    }
    
    
    /// Transform composition or multiplication so that BMatrix6(X * Y) == BMatric6(X) * BMatric6(Y).
    BTransform
    operator*( const BTransform &rhs ) const
    {
        // RBDyn uses  return PTransform<T>(E_ * pt.E_, pt.r_ + pt.E_.transpose() * r_);
        return BTransform(m_E * rhs.m_E, rhs.m_r + (arb::transpose(rhs.m_E) * m_r));
    }
    
    void
    set( const BMatrix3 &E, const BVector3 &r = B_ZERO_3 )
    {
        m_E = E; m_r = r;
    }
    
    void
    set( const BVector3 &r )
    {
        m_E = B_IDENTITY_3x3; m_r = r;
    }
    

    /// Rotation - preserves coordinate frame origin.
    const BMatrix3&
    E( void ) const { return m_E; }

    BMatrix3&
    E( void ) { return m_E; }

    void
    E( const BMatrix3 &m ) { m_E = m; }
    
    /// Translation - moves coordinate frame origin.
    const BVector3&
    r( void ) const { return m_r; }

    BVector3&
    r( void ) { return m_r; }
    
    void
    r( const BVector3 &v ) { m_r = v; }
    
    
    BMatrix6
    operator*( const BMatrix6 &rhs ) const  {  return BMatrix6(*this) * rhs; }
    
    BVector6
    operator*( const BVector6 &v ) const { return apply(v); }

    /// Return X * v
    BVector6
    apply( const BVector6 &v ) const
    {
        const BVector3 ang = v.ang();
        const BVector3 lin = v.lin() - arb::cross(m_r, ang);
        return BVector6(m_E * ang, m_E * lin);
    }

    /// Return X^T * f
    BVector6
    applyTranspose( const BVector6 &f ) const
    {
        const BMatrix3 ET = arb::transpose(m_E);
        const BVector3 lin = ET * f.lin();
        const BVector3 ang = ET * f.ang() + arb::cross(m_r, lin);
        return BVector6(ang, lin);
    }


    BMatrix63
    operator*( const BMatrix63 &u ) const  { return apply(u); }
 
    /// Return X * u
    BMatrix63
    apply( const BMatrix63 &u ) const
    {
        const BMatrix3 ang = u.top();
        const BMatrix3 lin = u.bot() - arb::cross_mult(m_r, ang);
        return BMatrix63(m_E * ang, m_E * lin);
    }
   
    /// Return X^T * u
    BMatrix63
    applyTranspose( const BMatrix63 &u ) const
    {
        const BMatrix3 ET = arb::transpose(m_E);
        const BMatrix3 lin = ET * u.bot();
        const BMatrix3 ang = ET * u.top() + arb::cross_mult(m_r, lin);
        return BMatrix63(ang, lin);
    }

    /// Transform base to body coordinates E(p - r); equivalent to arb::toHomogeneousInverse().
    BVector3
    apply( const BVector3 &p ) const { return m_E * ( p - m_r ); }

    /// Transform body to base coordinates E^T(p + r); equivalent to arb::toHomogeneous().
    BVector3
    applyTranspose( const BVector3 &p ) const { return (arb::transpose(m_E) * p) + m_r; }


    /// Return X^* I X^{-1}
    BRBInertia
    apply( const BRBInertia &rbi ) const
    {
        const BScalar  m   = rbi.mass();
        const BVector3 &h0 = rbi.h();
        const BVector3 h   = (h0 - (m * m_r));
        const BMatrix3 I  = rbi.I() + makeAux(h0, -m);
        //const BMatrix3 I  = rbi.I() + arb::cross_mult(m_r, arb::cross(h0)) + arb::cross_mult(h, arb::cross(m_r));
        const BMatrix3 Ip   = m_E * I * arb::transpose(m_E);
        return BRBInertia( m, m_E * h, Ip );
    }

    /// Return X^T I X
    BRBInertia
    applyTranspose( const BRBInertia &rbi ) const
    {
        const BVector3 &h0  = rbi.h();
        const BMatrix3 ET  = arb::transpose(m_E);
        const BVector3 ETh = ET * h0;
        const BScalar  m   = rbi.mass();
        const BVector3 h   = ETh + (m * m_r);
        const BMatrix3 I   = ET * rbi.I() * m_E - makeAux(ETh, m);
        //const BMatrix3 I = ET * rbi.I() * m_E - arb::cross_mult(m_r, arb::cross(ETh)) - arb::cross_mult(h, arb::cross(m_r));
        return BRBInertia(m, h, I);
    }
    

    /// Return X^* Ia X^{-1}
    BABInertia
    apply( const BABInertia &abi ) const
    {
        const BMatrix3 &M = abi.M();
        const BMatrix3 &H = abi.H();
        const BMatrix3 Hrx = H - arb::cross_mult(m_r, M);
        const BMatrix3 I  = abi.I() - arb::cross_mult(m_r, arb::transpose(H)) + Hrx * arb::cross(m_r);
        const BMatrix3 ET  = arb::transpose(m_E);
        const BMatrix3 Mp   = m_E * M * ET; // Note M and I are symmetric.
        const BMatrix3 Ip   = m_E * I * ET;
        const BMatrix3 Hp   = m_E * Hrx * ET;
        return BABInertia(Mp, Hp, Ip);
    }

    /// Return X^T Ia X
    BABInertia
    applyTranspose( const BABInertia &abi ) const
    {
        const BMatrix3 ET = arb::transpose(m_E);
        const BMatrix3 Ip = ET * abi.I() * m_E;
        const BMatrix3 Hp = ET * abi.H() * m_E;
        const BMatrix3 Mp = ET * abi.M() * m_E;
        const BMatrix3 rxMp = arb::cross_mult(m_r, Mp);
        const BMatrix3 rxHT = arb::cross_mult(m_r, arb::transpose(Hp));
        const BMatrix3 H  = Hp + rxMp;
        const BMatrix3 I  = Ip + rxHT - H *  arb::cross(m_r);
        return BABInertia( Mp, H, I );
    }
   
    
    bool
    operator==( const BTransform &v ) const { return (m_r == v.m_r) && (m_E == v.m_E); }
    
    bool
    operator!=( const BTransform &v ) const { return (m_r != v.m_r) || (m_E != v.m_E); }
    
    friend std::istream&
    operator>>( std::istream &istr, BTransform &m );
    
    friend std::ostream&
    operator<<( std::ostream &ostr, const BTransform &m );
    
private:
    
    inline constexpr BMatrix3
    makeAux(const BVector3 &a, BScalar k) const
    // const BMatrix3 aux1 = rx * hx + hx * rx - m * rx * rx;
    {
        const BVector3 b = (a + B_HALF * k * m_r);
        const BScalar xy = b[0] * m_r.y + m_r.x * b[1];
        const BScalar xz = b[0] * m_r.z + m_r.x * b[2];
        const BScalar yz = b[1] * m_r.z + m_r.y * b[2];
        
        const BVector3 p = (b * m_r);
        const BScalar xx = -B_TWO * (p[1] + p[2]);
        const BScalar yy = -B_TWO * (p[0] + p[2]);
        const BScalar zz = -B_TWO * (p[0] + p[1]);

        return BMatrix3(xx, xy,  xz,
                        xy, yy,  yz,
                        xz, yz,  zz);
    }
    
    BMatrix3 m_E; // rotation - note the transpose of a rotation is also its inverse
    BVector3 m_r; // translation - inverse translation is -m_r
};

 
#ifndef GLM_FORCE_INTRINSICS
constexpr BTransform B_IDENTITY_TRANS(B_IDENTITY_3x3, B_ZERO_3);
#else
const BTransform B_IDENTITY_TRANS(B_IDENTITY_3x3, B_ZERO_3);
#endif



namespace arb
{

    /// Return  X^{-1}
    inline constexpr BTransform
    inverse( const BTransform &X )
    {
        const BMatrix3 ET = arb::transpose(X.E());
        return BTransform(ET, -X.E() * X.r());
    }

    //
    // rotations, see RBDA, Section 2.8, table, 2.2, page 23
    //
    
    /// @warning angle in radians, axis *must* be normalised
    inline constexpr BTransform
    Xrot( BScalar theta, const BVector3 &axis ) { return BTransform(rot(theta, axis)); }
    
    /// @warning  angle in radians
    inline constexpr BTransform
    Xrotx( BScalar theta ) { return BTransform(rotx(theta)); }

    /// @warning  angle in radians
    inline constexpr BTransform
    Xroty( BScalar theta ) { return BTransform(roty(theta)); }

    /// @warning  angle in radians
    inline constexpr BTransform
    Xrotz( BScalar theta ) { return BTransform(rotz(theta)); }

    inline constexpr BTransform
    Xtrans( const BVector3 &r ) { return BTransform( B_IDENTITY_3x3, r ); }
    
}


inline std::ostream&
operator<<( std::ostream &ostr, const BTransform &m )
{
    ostr << m.m_E << ' ' << m.m_r  << ' ';
    return ostr;
}


inline std::istream&
operator>>( std::istream &istr, BTransform &m )
{
    istr >> m.m_E >> m.m_r;
    return istr;
}


#endif





