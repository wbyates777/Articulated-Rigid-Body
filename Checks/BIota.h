/*!

         $$$$$$$$$$$$$$$
         $   BIota.h   $
         $$$$$$$$$$$$$$$

 @file BIota.h
 @ingroup Checks
 date 25/11/2026
 
 by W.B. Yates
 
 ---
 
 @brief Initialise spatial types with sequence 1,2,3,... for testing (see std::iota).
 
*/


#ifndef BIOTA_H
#define BIOTA_H


#ifndef BSPATIALALGEBRA_H
#include "BSpatialAlgebra.h"
#endif



namespace arb
{

    inline BVector3
    iotaVec3( void ) { return BVector3(1.0, 2.0, 3.0); }

    inline BVector6
    iotaVec6( void ) { return BVector6(1.0, 2.0, 3.0, 4.0, 5.0, 6.0); }

    inline BMatrix3
    iotaMat3( void )
    {
        int c = 1;
        BMatrix3 m;
        for(int i = 0; i < 3; ++i)
            for(int j = 0; j < 3; ++j)
                m[i][j] = c++;
        return m;
    }

    inline BMatrix63
    iotaMat63( void )
    {
        int c = 1;
        BMatrix63 m;
        for(int i = 0; i < 6; ++i)
            for(int j = 0; j < 3; ++j)
                m[i][j] = c++;
        return m;
    }

    inline BMatrix36
    iotaMat36( void )
    {
        int c = 1;
        BMatrix36 m;
        for(int i = 0; i < 6; ++i)
            for(int j = 0; j < 3; ++j)
                m[j][i] = c++;
        return m;
    }

    inline BMatrix6
    iotaMat6( void )
    {
        int c = 1;
        BMatrix6 m;
        for(int i = 0; i < 6; ++i)
            for(int j = 0; j < 6; ++j)
                m[i][j] = c++;
        return m;
    }


}

#endif
