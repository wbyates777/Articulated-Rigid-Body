/*!

         $$$$$$$$$$$$$$$$$$$$$$
         $   BRandomTypes.h   $
         $$$$$$$$$$$$$$$$$$$$$$

 @file BRandomTypes.h
 @ingroup Checks
 date 25/11/2026
 
 by W.B. Yates
 
 ---
 
 @brief Generate random numbers and random geometric types for testing.
 
*/


#ifndef BRANDOMTYPES_H
#define BRANDOMTYPES_H

#ifndef BIOTA_H
#include "BIota.h"
#endif

#ifndef BSPATIALALGEBRA_H
#include "BSpatialAlgebra.h"
#endif



namespace arb
{

    /// Set the seed and reinitialise the sequence.
    void
    rndSeed( unsigned int s );

    //
    // Basic Random Numbers
    //

    int
    rndInt( int N );                   /// Random integer in [0,N].

    int
    rndInt( int min, int max );        /// Random integer in [min, max].

    double
    rndFloat( void );                  /// Random floating point number in (0,1).

    double
    rndFloat(double min, double max);  /// Random floating point number in (min, max).


    //
    // 3D Types
    //

    BVector3
    rndVec3( void );

    BVector3
    rndVec3( double min, double max );

    BVector3
    rndAxis( void ); /// Axis X, Y, or Z.

    BVector3
    rndNormal3( void ); /// Random, non-zero, normalized 3-Vector.

    BMatrix3
    rndMat3( void );

    BMatrix3
    rndRot( void );

    BQuat
    rndQuat( void );


    //
    // Spatial 6D Types
    //

    BVector6
    rndVec6( void );

    BMatrix6
    rndMat6( void );

    BMatrix63
    rndMat63( void );

    BMatrix36
    rndMat36( void );

    BTransform
    rndTransform( void );

    BInertia
    rndInertia( void );

    BRBInertia
    rndRBInertia( void );

    BABInertia
    rndABInertia( void );


}

#endif
