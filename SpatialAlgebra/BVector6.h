/*!

         $$$$$$$$$$$$$$$$$$
         $   BVector6.h   $
         $$$$$$$$$$$$$$$$$$

 @file BVector6.h
 @ingroup SpatialAlgebra
 date 31/01/2024
 
 by W.B. Yates
 
 ---
 
 @brief Spatial 6-vector (see Featherstone, RBDA).
 
 Represents a 6D spatial vector. 
 By convention, spatial velocity vectors are called _twists_, while spatial force vectors are called _wrenches_.
 
 @note Following Featherstone and RBDL, we employ an (angular, linear) spatial vector representation.
 
*/


#ifndef BVECTOR6_H
#define BVECTOR6_H


#ifndef BSPATIALTYPES_H
#include "BSpatialTypes.h"
#endif

#ifndef BFUNCTIONS_H
#include "BFunctions.h"
#endif

class BVector6
{

public:
    
    BVector6( void )=default;
    constexpr BVector6( const std::array<BScalar, 6> &d ): m_data(d) {}
    constexpr explicit BVector6( BScalar s ): m_data{s, s, s, s, s, s} {}
    constexpr explicit BVector6( BScalar s0, BScalar s1 ): m_data{s0, s0, s0, s1, s1, s1} {}
    explicit BVector6( const std::vector<BScalar> &d ): m_data{d[0], d[1], d[2], d[3], d[4], d[5]} {}
    explicit BVector6( const std::vector<std::vector<BScalar>> &d ): m_data{d[0][0], d[0][1], d[0][2], d[0][3], d[0][4], d[0][5]}  {}
    constexpr BVector6( BScalar s0, BScalar s1, BScalar s2, BScalar s3, BScalar s4, BScalar s5 ): m_data{s0, s1, s2, s3, s4, s5} {}
    constexpr BVector6( const BVector3 &h, const BVector3 &t ): m_data{h[0], h[1], h[2], t[0], t[1], t[2]} {}
    BVector6( const BVector3 &h, BScalar s3, BScalar s4, BScalar s5 ): m_data{h[0], h[1], h[2], s3, s4, s5} {}
    BVector6( const BScalar s0, BScalar s1, BScalar s2, const BVector3 &t ): m_data{s0, s1, s2, t[0], t[1], t[2]} {}
    ~BVector6( void )=default;
    
    void
    set( BScalar s ) { m_data = { s, s, s, s, s, s }; }
    
    void
    set( BScalar s0, BScalar s1 ) { m_data = { s0, s0, s0, s1, s1, s1 }; }
    
    void 
    set( BScalar s0, BScalar s1, BScalar s2, BScalar s3, BScalar s4, BScalar s5 ) 
    { 
        m_data = { s0, s1, s2, s3, s4, s5 };
    }
    
    void 
    set( const std::vector<BScalar> &d ) 
    { 
        assert(d.size() == 6);
        m_data = { d[0], d[1], d[2], d[3], d[4], d[5] };
    }
    
    void 
    set( const BVector3 &h, const BVector3 &t ) 
    { 
        m_data = { h[0], h[1], h[2], t[0], t[1], t[2] };
    }
    

    /// Angular component.
    void
    ang( BScalar s ) { m_data[0] = s; m_data[1] = s; m_data[2] = s; }

    /// Angular component.
    void
    ang( BScalar s0, BScalar s1, BScalar s2 ) { m_data[0] = s0; m_data[1] = s1; m_data[2] = s2; }
    
    /// Angular component.
    void
    ang( const BVector3 &v ) { m_data[0] = v[0]; m_data[1] = v[1]; m_data[2] = v[2]; }

    /// Angular component.
    constexpr BVector3
    ang( void ) const { return BVector3(m_data[0], m_data[1], m_data[2]); }
   
    /// Linear component.
    void
    lin( BScalar s ) { m_data[3] = s; m_data[4] = s; m_data[5] = s; }

    /// Linear component.
    void
    lin( BScalar s3, BScalar s4, BScalar s5 ) { m_data[3] = s3; m_data[4] = s4; m_data[5] = s5; }
    
    /// Linear component.
    void
    lin( const BVector3 &v ) { m_data[3] = v[0]; m_data[4] = v[1]; m_data[5] = v[2]; }
    
    /// Linear component.
    constexpr BVector3
    lin( void ) const { return BVector3(m_data[3], m_data[4], m_data[5]); }
    
    
    constexpr BScalar&
    operator[]( int i ) { return m_data[i]; }
    
    constexpr BScalar
    operator[]( int i ) const { return m_data[i]; }

    static size_t 
    size( void ) { return 6; }
    
    std::array<BScalar, 6>&
    data( void ) { return m_data; }
    
    const std::array<BScalar, 6>&
    data( void ) const { return m_data; }
    
    operator const std::array<BScalar, 6>&( void ) const { return  m_data; }
    
    BVector6
    operator-( void ) const
    {
        return BVector6(-m_data[0], -m_data[1], -m_data[2], 
                        -m_data[3], -m_data[4], -m_data[5]);
    }
  
    BVector6
    operator/( BScalar s ) const
    {
        return BVector6(m_data[0] / s, m_data[1] / s, m_data[2] / s, 
                        m_data[3] / s, m_data[4] / s, m_data[5] / s);
    }
    
    BVector6&
    operator/=( BScalar s )
    {
        m_data[0] /= s; m_data[1] /= s; m_data[2] /= s;
        m_data[3] /= s; m_data[4] /= s; m_data[5] /= s;
        return *this;
    }
    
    BVector6
    operator*( BScalar s ) const
    { 
        return BVector6(m_data[0] * s, m_data[1] * s, m_data[2] * s, 
                        m_data[3] * s, m_data[4] * s, m_data[5] * s); 
    }
    
    BVector6&
    operator*=( BScalar s )
    {
        m_data[0] *= s; m_data[1] *= s; m_data[2] *= s;
        m_data[3] *= s; m_data[4] *= s; m_data[5] *= s;
        return *this;
    }
    
    BVector6
    operator+( const BVector6 &v ) const
    {
        return BVector6(m_data[0] + v[0], m_data[1] + v[1], m_data[2] + v[2], 
                        m_data[3] + v[3], m_data[4] + v[4], m_data[5] + v[5]);
    }
    
    BVector6&
    operator+=( const BVector6 &v )
    {
        m_data[0] += v[0]; m_data[1] += v[1]; m_data[2] += v[2];
        m_data[3] += v[3]; m_data[4] += v[4]; m_data[5] += v[5];
        return *this;
    }
    
    BVector6
    operator-( const BVector6 &v ) const
    {
        return BVector6(m_data[0] - v[0], m_data[1] - v[1], m_data[2] - v[2], 
                        m_data[3] - v[3], m_data[4] - v[4], m_data[5] - v[5]);
    }
    
    BVector6&
    operator-=( const BVector6 &v )
    {
        m_data[0] -= v[0]; m_data[1] -= v[1]; m_data[2] -= v[2];
        m_data[3] -= v[3]; m_data[4] -= v[4]; m_data[5] -= v[5];
        return *this;
    }

    bool 
    operator==( const BVector6 &v ) const { return (m_data == v.m_data); }
    
    bool 
    operator!=( const BVector6 &v ) const { return (m_data != v.m_data); }

private:

    std::array<BScalar, 6> m_data;
};

/// Scalar multiplication.
inline BVector6 
operator*( BScalar s, const BVector6 &v ) { return v * s; } 


namespace arb 
{

    inline bool 
    nearZero( const BVector6 &v )  {  return (nearZero(v.ang()) && nearZero(v.lin())); }

    inline bool 
    isnan( const BVector6 &v ) { return (isnan(v.lin()) || isnan(v.ang())); }
    
    
    inline constexpr BVector6 
    min(const BVector6 &v1, const BVector6 &v2) 
    { 
        using std::min;
        return BVector6(min(v1[0],v2[0]), min(v1[1],v2[1]), min(v1[2],v2[2]), 
                        min(v1[3],v2[3]), min(v1[4],v2[4]), min(v1[5],v2[5]));
    }
    
    inline constexpr BVector6 
    max(const BVector6 &v1, const BVector6 &v2)
    { 
        using std::max;
        return BVector6(max(v1[0],v2[0]), max(v1[1],v2[1]), max(v1[2],v2[2]), 
                        max(v1[3],v2[3]), max(v1[4],v2[4]), max(v1[5],v2[5]));
    }
    
    
    inline constexpr BVector6 
    clamp(const BVector6 &v, BScalar lo, BScalar hi) 
    { 
        using std::clamp;
        return BVector6(clamp(v[0], lo, hi), clamp(v[1], lo, hi), clamp(v[2], lo, hi), 
                        clamp(v[3], lo, hi), clamp(v[4], lo, hi), clamp(v[5], lo, hi));
    }
    
    inline constexpr BVector6 
    clamp(const BVector6 &v, const BVector6 &lo, const BVector6 &hi) 
    { 
        using std::clamp;
        return BVector6(clamp(v[0], lo[0], hi[0]), clamp(v[1], lo[1], hi[1]), clamp(v[2], lo[2], hi[2]), 
                        clamp(v[3], lo[3], hi[3]), clamp(v[4], lo[4], hi[4]), clamp(v[5], lo[5], hi[5]));
    }
}

inline std::ostream&
operator<<( std::ostream &ostr, const BVector6 &v )
{
    ostr << v[0] << ' ' << v[1] << ' ' << v[2] << ' ' << v[3] << ' ' << v[4] << ' ' << v[5] << ' ';
    return ostr;
}

inline std::istream& 
operator>>( std::istream &istr, BVector6 &v )
{
    istr >> v[0] >> v[1] >> v[2] >> v[3] >> v[4] >> v[5];
    return istr;
}


#endif


