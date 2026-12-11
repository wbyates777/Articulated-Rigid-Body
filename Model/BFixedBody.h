/*! 

         $$$$$$$$$$$$$$$$$$$$
         $   BFixedBody.h   $
         $$$$$$$$$$$$$$$$$$$$

 @file BFixedBody.h
 @ingroup Model
 date 16/04/2024
 
 by W.B. Yates
 
 ---
 
 @brief Hold information about a fixed body and how it is attached to its parent.

 When using fixed bodies, i.e. a body that is attached to another via a
 Fixed1 joint, the attached body is merged onto its parent. By doing so
 adding fixed joints do not have an impact on runtime.
 
*/


#ifndef BFIXEDBODY_H
#define BFIXEDBODY_H


#ifndef BTRANSFORM_H
#include "BTransform.h"
#endif

#ifndef BBODY_H
#include "BBody.h"
#endif


class BFixedBody 
{
public:
    
    BFixedBody( void )=default;
    BFixedBody( const BBody &b ):  m_id(0), m_parentId(0), 
                                   m_inertia(b.I().mass(), b.I().com(), b.I().Icom()), 
                                   m_parent(B_IDENTITY_TRANS) {} 
    ~BFixedBody( void )=default;
  
    
    void
    setId( BBodyId bid ) { m_id = bid; }
    
    BBodyId
    getId( void ) const { return m_id; }
    
    /// The identifier of the movable body that this fixed body is attached to.
    BBodyId
    parentId( void ) const { return m_parentId; }
    
    void
    parentId( BBodyId bid ) { m_parentId = bid; }
    

    BScalar 
    mass( void ) const { return m_inertia.mass(); }
    
    BVector3 
    com( void ) const { return m_inertia.com(); }
    
 
    BMatrix3 
    inertiaCom( void ) const { return m_inertia.Icom(); } 
    
    void 
    set(const BInertia &I) { m_inertia = I; }

    
    BBody 
    toBody( void ) const { return BBody(m_inertia); }
    
    /// Transformation from the parent body $\lambda(i)$ to the movable body that this fixed body is attached to.
    const BTransform&
    parentTrans( void ) const { return m_parent; }
    
    void 
    parentTrans( const BTransform &pt )  { m_parent = pt; }
    

    bool 
    operator==( const BFixedBody &v ) const { return (m_id == v.m_id); }
    
    bool 
    operator!=( const BFixedBody &v ) const { return (m_id != v.m_id); }
    
    
    friend std::ostream&
    operator<<( std::ostream &ostr, const BFixedBody &b );
    
    friend std::istream& 
    operator>>( std::istream &istr, BFixedBody &b );
    
private: 

    BBodyId    m_id;
    BBodyId    m_parentId;    // bid of the movable body that this fixed body is attached to
    BInertia   m_inertia;
    BTransform m_parent;      // transformation from the parent body $\lambda(i)$ to the movable body that this fixed body is attached to.

};

inline std::ostream&
operator<<( std::ostream &ostr, const BFixedBody &b )
{
    ostr << b.m_id << ' ';
    ostr << b.m_parentId << '\n';
    ostr << b.m_inertia << '\n';
    ostr << b.m_parent << '\n';
 
    return ostr;
}

inline std::istream& 
operator>>( std::istream &istr, BFixedBody &b )
{
    istr >> b.m_id;
    istr >> b.m_parentId;
    istr >> b.m_inertia;
    istr >> b.m_parent;

    return istr;
}

#endif

//
