/*!

         $$$$$$$$$$$$$$$$$$$$
         $   BFunctions.h   $
         $$$$$$$$$$$$$$$$$$$$

 @file BFunctions.h
 @ingroup SpatialAlgebra
 date 21/02/2026
 
 by W.B. Yates
 
 ---
 
 @brief Underlying 3D functions taken mostly from glm.
 
 @see https://github.com/g-truc/glm

 @note Matrix types BMatrix3 and BMatrix4 are column-major.
 @note Rotation matrix formula expressed as column-major.
 
*/


#ifndef BFUNCTIONS_H
#define BFUNCTIONS_H

#ifndef BSPATIALTYPES_H
#include "BSpatialTypes.h"
#endif

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/quaternion.hpp>

namespace arb {

    inline BScalar
    length( const BVector3 &v )  { return glm::length(v); }
    
    inline BScalar
    length2( const BVector3 &v ) { return glm::dot(v,v); }

    inline BScalar
    distance( const BVector3 &u, const BVector3 &v ) { return glm::distance(u, v); }
    
    inline BScalar
    distance2( const BVector3 &u, const BVector3 &v ) { return arb::length2(v - u); }

    inline BVector3
    normalize( const BVector3 &v ) { return glm::normalize(v); }
    

    inline BScalar
    length( const BQuat &q )  { using std::sqrt; return sqrt(glm::dot(q,q)); }

    //inline BQuat
    //normalize( const BQuat &q ) { return q / arb::length(q); }

    inline BQuat
    normalize( const BQuat &q ) // imitate glm behaviour
    {
         BScalar l = arb::length(q); return (l < B_EPS) ? B_IDENTITY_QUAT : q / l;
    }

    /// Return 3D inverse X^{-1}
    inline constexpr BMatrix3
    inverse( const BMatrix3 &m ) { return glm::inverse(m); }
    
    inline BScalar
    trace( const BMatrix3 &m )  {  return  m[0][0] + m[1][1] + m[2][2]; }
    
    inline constexpr BScalar
    determinant( const BMatrix3 &m ) { return glm::determinant(m); }
    
    inline bool
    isinvertible( const BMatrix3 &m ) { using std::abs; return abs(arb::determinant(m)) > B_EPS; }
    
    /// Return 3D transpose X^T
    inline constexpr BMatrix3
    transpose( const BMatrix3 &m )  { return glm::transpose(m); }

    //
    // 3D rotations - all angles in radians -- all rotations match value and sign with RBDL counterparts
    //
     
    /// @warning  Angle in radians, axis *must* be normalised.
    inline constexpr BMatrix3
    rot( BScalar theta, const BVector3 &axis )
    {
        using std::abs;
        
        assert(abs(arb::length(axis) - B_ONE) < 1E-8);
        return glm::mat3_cast(glm::angleAxis(-theta, axis));
    }

    /// @warning Angle in radians. Matrix is column major.
    inline constexpr BMatrix3
    rotx( BScalar theta )
    {
        using std::sin;
        using std::cos;
        
        const BScalar s = sin(theta);
        const BScalar c = cos(theta);
        return BMatrix3( 1.0, 0.0, 0.0,
                         0.0,  c,  -s,
                         0.0,  s,   c );
    }

    /// @warning Angle in radians. Matrix is column major.
    inline constexpr BMatrix3
    roty( BScalar theta )
    {
        using std::sin;
        using std::cos;
        
        const BScalar s = sin(theta);
        const BScalar c = cos(theta);
        return BMatrix3(   c, 0.0,  s,
                         0.0, 1.0, 0.0,
                           -s, 0.0, c );
    }

    /// @warning Angle in radians. Matrix is column major.
    inline constexpr BMatrix3
    rotz( BScalar theta )
    {
        using std::sin;
        using std::cos;
        
        const BScalar s = sin(theta);
        const BScalar c = cos(theta);
        return  BMatrix3(  c,  -s, 0.0,
                           s,   c, 0.0,
                         0.0, 0.0, 1.0 );
    }
        
    
    inline bool
    nearZero( BScalar p ) { return ((p > -B_NEAR_ZERO) && (p < B_NEAR_ZERO)); }

    inline bool
    nearZero( BScalar p, BScalar tol ) { return ((p > -tol) && (p < tol)); }
    
    inline bool
    nearZero( const BVector3 &v ) { return (nearZero(v[0]) && nearZero(v[1]) && nearZero(v[2])); }

    inline bool
    nearZero( const BVector4 &v ) { return (nearZero(v[0]) && nearZero(v[1]) && nearZero(v[2])  && nearZero(v[3])); }
    
    inline bool
    nearZero( const BMatrix3 &m ) { return (nearZero(m[0]) && nearZero(m[1]) && nearZero(m[2])); }

    inline bool
    nearZero( const BMatrix4 &m ) { return (nearZero(m[0]) && nearZero(m[1]) && nearZero(m[2]) && nearZero(m[3])); }

    inline bool
    nearZero( const BQuat &q ) { return (nearZero(q.w) && nearZero(q.x) && nearZero(q.y) && nearZero(q.z)); }
    

    inline bool
    isnan( BScalar p ) { using std::isnan; return isnan(p); }
    
    inline bool
    isnan(const BVector3 &v) { return (std::isnan(v[0]) || std::isnan(v[1]) || std::isnan(v[2])); }

    inline bool
    isnan(const BVector4 &v) { return (std::isnan(v[0]) || std::isnan(v[1]) || std::isnan(v[2]) || std::isnan(v[3])); }
    
    inline bool
    isnan( const BQuat &q )  { return (isnan(q.w) || isnan(q.x) || isnan(q.y) || isnan(q.z)); }
    
    inline bool
    isnan( const BMatrix3 &m ) { return (isnan(m[0]) || isnan(m[1]) || isnan(m[2])); }

    inline bool
    isnan( const BMatrix4 &m ) { return (isnan(m[0]) || isnan(m[1]) || isnan(m[2]) || isnan(m[3])); }

    
    inline constexpr BScalar
    min( BScalar v1, BScalar v2 ) { using std::min; return min(v1, v2); }
    
    inline constexpr BVector3
    min( const BVector3 &v1, BScalar v2 ) { return min(v1, BVector3(v2)); }
    
    inline constexpr BVector3
    min( BScalar v1, const BVector3 &v2 ) { return min(BVector3(v1), v2); }
    
    inline constexpr BVector3
    min( const BVector3 &v1, const BVector3 &v2 ) { return glm::min(v1, v2); }
      
    inline constexpr BScalar
    max( BScalar v1, BScalar v2 ) { using std::max; return max(v1, v2); }
    
    inline constexpr BVector3
    max( const BVector3 &v1, BScalar v2 ) { return max(v1, BVector3(v2)); }
    
    inline constexpr BVector3
    max( BScalar v1, const BVector3 &v2 ) { return max(BVector3(v1), v2); }
    
    inline constexpr BVector3
    max( const BVector3 &v1, const BVector3 &v2 ) { return glm::max(v1, v2); }
    
    
    inline constexpr BScalar
    clamp( BScalar v, BScalar lo, BScalar hi ) { using std::clamp; return clamp(v, lo, hi); }
    
    inline constexpr BVector3
    clamp( const BVector3 &v, BScalar lo, BScalar hi )
    {
        return BVector3(clamp(v[0], lo, hi), clamp(v[1], lo, hi), clamp(v[2], lo, hi));
    }
    
    inline constexpr BVector3
    clamp( const BVector3 &v, const BVector3 &lo, const BVector3 &hi )
    {
        return BVector3(clamp(v[0], lo[0], hi[0]), clamp(v[1], lo[1], hi[1]), clamp(v[2], lo[2], hi[2]));
    }
 
}

#endif


