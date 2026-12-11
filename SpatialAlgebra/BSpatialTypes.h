/*! 

         $$$$$$$$$$$$$$$$$$$$$$$
         $   BSpatialTypes.h   $
         $$$$$$$$$$$$$$$$$$$$$$$

 @file BSpatialTypes.h 
 @ingroup SpatialAlgebra
 date 19/02/2026
 
 by W.B. Yates
 
 ---

 @brief Essential typedefs, constant definitions, and template stream operators.

*/


#ifndef BSPATIALTYPES_H
#define BSPATIALTYPES_H


#include <vector>
#include <array>
#include <cassert>
#include <limits>
#include <cstddef>
#include <numbers>

// basic glm defines
#ifndef BGLM_H
#include "BGLM.h"
#endif

/// select basic underlying type
#define ARB_USE_AUTODIFF

//
// Basic Underlying Type BScalar
//
#if defined(ARB_USE_AUTODIFF)

    #ifndef BAUTODIFF_H
    #include "BAutodiff.h"
    #endif

    typedef  autodiff::real BScalar;

#elif defined(ARB_USE_DOUBLE)

    typedef double BScalar;

#elif defined(ARB_USE_FLOAT)

    /// @warning can cause internal checks to fails due to precision - use B_NEAR_ZERO = 1E-1
    typedef float BScalar; 

#endif


#include <glm/vec4.hpp> 
#include <glm/mat4x4.hpp>
#include <glm/gtc/quaternion.hpp>

//
// vector and matrix types -- these are potentially differentiable
//

typedef unsigned int          BJointId;
typedef unsigned int          BBodyId;

typedef glm::vec<3,BScalar>   BVector3; 
typedef glm::mat<3,3,BScalar> BMatrix3; 

typedef glm::vec<4,BScalar>   BVector4;
typedef glm::mat<4,4,BScalar> BMatrix4;

typedef glm::qua<BScalar>     BQuat;

typedef std::vector<BScalar>  BMotionSpace;




constexpr  int B_X = 0;
constexpr  int B_Y = 1;
constexpr  int B_Z = 2;

constexpr double B_PI   = std::numbers::pi;
constexpr double B_PI_2 = std::numbers::pi * 0.5;
constexpr double B_PI_4 = std::numbers::pi * 0.25;

constexpr  BScalar B_SCALAR_MAX =  std::numeric_limits<BScalar>::max();
constexpr  BScalar B_SCALAR_MIN =  std::numeric_limits<BScalar>::lowest();
constexpr  BScalar B_EPS        =  std::numeric_limits<BScalar>::epsilon();
constexpr  BScalar B_EPS2       =  std::numeric_limits<BScalar>::epsilon() * std::numeric_limits<BScalar>::epsilon();

constexpr BScalar B_SMALL_THETA = BScalar(1E-4); // angle theta is near zero

constexpr BScalar B_ZERO(static_cast<BScalar>(0.0));
constexpr BScalar B_HALF(static_cast<BScalar>(0.5));
constexpr BScalar B_ONE(static_cast<BScalar>(1.0));
constexpr BScalar B_TWO(static_cast<BScalar>(2.0));

constexpr BScalar B_NEAR_ZERO = static_cast<BScalar>(1E-7);




//
// vector and matrix constants
//
#ifdef GLM_FORCE_INTRINSICS

    const BVector3 B_XAXIS(1.0, 0.0, 0.0);
    const BVector3 B_YAXIS(0.0, 1.0, 0.0);
    const BVector3 B_ZAXIS(0.0, 0.0, 1.0); 

    const BVector3 B_ZERO_3(0.0);
    const BVector3 B_ONE_3(1.0);
    const BMatrix3 B_IDENTITY_3x3(1.0);
    const BMatrix3 B_ZERO_3x3(0.0);

    const BVector4 B_ZERO_4(0.0);
    const BVector4 B_ONE_4(1.0);
    const BMatrix4 B_IDENTITY_4x4(1.0); 
    const BMatrix4 B_ZERO_4x4(0.0);

    const BQuat    B_IDENTITY_QUAT(glm::identity<BQuat>());
#else
    constexpr BVector3 B_XAXIS(1.0, 0.0, 0.0);
    constexpr BVector3 B_YAXIS(0.0, 1.0, 0.0);
    constexpr BVector3 B_ZAXIS(0.0, 0.0, 1.0); 

    constexpr BVector3 B_ZERO_3(0.0);
    constexpr BVector3 B_ONE_3(1.0);
    constexpr BMatrix3 B_IDENTITY_3x3(1.0);
    constexpr BMatrix3 B_ZERO_3x3(0.0);

    constexpr BVector4 B_ZERO_4(0.0);
    constexpr BVector4 B_ONE_4(1.0);
    constexpr BMatrix4 B_IDENTITY_4x4(1.0); 
    constexpr BMatrix4 B_ZERO_4x4(0.0);

    constexpr BQuat    B_IDENTITY_QUAT(glm::identity<BQuat>());
#endif

#if defined(ARB_USE_FLOAT)
//
// inter-operability between glm float and glm double 
//
inline glm::dvec3 
operator+( const glm::vec3 &a, const glm::dvec3 &b ) 
{
    return glm::dvec3(a.x + b.x, a.y + b.y, a.z + b.z); 
}
inline glm::dvec3 
operator+( const glm::dvec3 &a, const glm::vec3 &b ) 
{
    return glm::dvec3(a.x + b.x, a.y + b.y, a.z + b.z); 
}
inline glm::dvec4 
operator+( const glm::vec4 &a, const glm::dvec4 &b ) 
{
    return glm::dvec4(a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w); 
}
inline glm::dvec4 
operator+( const glm::dvec4 &a, const glm::vec4 &b ) 
{
    return glm::dvec4(a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w); 
}
#endif



/// if BScalar is float alignmet is 32 else 64
constexpr std::size_t B_ALIGNMENT = (sizeof(BScalar) == 4) ? 32 : 64;

alignas(B_ALIGNMENT) constexpr std::array<BScalar, 6> B_ZERO_6{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}; 

alignas(B_ALIGNMENT) constexpr std::array<std::array<BScalar, 6>, 6> B_IDENTITY_6x6  
{{
    { 1.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
    { 0.0, 1.0, 0.0, 0.0, 0.0, 0.0 },
    { 0.0, 0.0, 1.0, 0.0, 0.0, 0.0 },
    { 0.0, 0.0, 0.0, 1.0, 0.0, 0.0 },
    { 0.0, 0.0, 0.0, 0.0, 1.0, 0.0 },
    { 0.0, 0.0, 0.0, 0.0, 0.0, 1.0 }
}};

alignas(B_ALIGNMENT) constexpr std::array<std::array<BScalar, 6>, 6> B_ZERO_6x6    
{{
    { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
    { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
    { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
    { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
    { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
    { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }
}};


alignas(B_ALIGNMENT) constexpr std::array<std::array<BScalar, 6>, 3> B_ZERO_3x6
{
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0
};

alignas(B_ALIGNMENT) constexpr std::array<std::array<BScalar, 3>, 6> B_ZERO_6x3
{
    0.0, 0.0, 0.0,
    0.0, 0.0, 0.0,
    0.0, 0.0, 0.0,
    0.0, 0.0, 0.0,
    0.0, 0.0, 0.0,
    0.0, 0.0, 0.0
};

#ifndef BSTREAM_H
#include "BStream.h"
#endif


#endif


