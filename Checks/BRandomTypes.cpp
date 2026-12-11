/* BRandomTypes 25/11/2026

         $$$$$$$$$$$$$$$$$$$$$$$$
         $   BRandomTypes.cpp   $
         $$$$$$$$$$$$$$$$$$$$$$$$

 by W.B. Yates
 
 ---
 
*/


#ifndef BRANDOMTYPES_H
#include "BRandomTypes.h"
#endif

#ifndef BGLM_H
#include "BGLM.h"
#endif

#ifndef BRAND_H
#include "BRand.h"
#endif


namespace arb
{

    const double RANGE     = 10.0;
    const double ZERO_PROB = 0.95;


    BRand global_ran(22);

    // set the seed and reinitialise the sequence
    void
    rndSeed( unsigned int s )  { return global_ran.seed(s); }

    int
    rndInt( int N ) { return global_ran.rndInt(N); }

    int
    rndInt( int min, int max ) { return global_ran.rndInt(min, max); }

    double
    rndFloat( void ) { return global_ran.rndFloat(); }

    double
    rndFloat( double min, double max ) { return global_ran.rndFloat(min, max); }



    //
    //
    //

    BVector3
    rndVec3( void )
    {
        BVector3 R;
        for(int i = 0; i < 3; ++i)
        {
            if (rndFloat() < ZERO_PROB)
                R[i] = rndFloat(-RANGE, RANGE);
            else R[i] = 0.0;
        }
        return R;
    }

    BVector3
    rndVec3( double min, double max )
    {
        BVector3 R;
        for(int i = 0; i < 3; ++i)
        {
            R[i] = rndFloat((double) min, (double) max);
        }
        return R;
    }

    BVector3
    rndNormal3( void )
    {
        BVector3 R = rndVec3();
        BScalar len = arb::length(R);
        return (len < B_EPS) ? B_XAXIS : R / len;
    }

    BVector3
    rndAxis( void )
    {
        int axis = rndInt(6);
        switch (axis)
        {
            case 0 : return  B_XAXIS; break;
            case 1 : return  B_YAXIS; break;
            case 2 : return  B_ZAXIS; break;
            case 3 : return -B_XAXIS; break;
            case 4 : return -B_YAXIS; break;
            case 5 : return -B_ZAXIS; break;

            default: return B_XAXIS; break;
        }
    }

    BVector6
    rndVec6( void )
    {
        BVector6 R;
        for(int i = 0; i < 6; ++i)
        {
            if (rndFloat() < ZERO_PROB)
                R[i] = rndFloat(-RANGE, RANGE);
            else R[i] = 0.0;
        }
        return R;
    }

    BMatrix3
    rndMat3( void )
    {
        BMatrix3 R;
        for(int i = 0; i < 3; ++i)
        {
            for(int j = 0; j < 3; ++j)
            {
                if (rndFloat() < ZERO_PROB)
                    R[i][j] = rndFloat(-RANGE, RANGE);
                else R[i][j] = 0.0;
            }
        }
        return R;
    }


    BMatrix6
    rndMat6( void )
    {
        BMatrix6 R;
        for(int i = 0; i < 6; ++i)
        {
            for(int j = 0; j < 6; ++j)
            {
                if (rndFloat() < ZERO_PROB)
                    R[i][j] = rndFloat(-RANGE, RANGE);
                else R[i][j] = 0.0;
            }
        }
        return R;
    }


    BMatrix63
    rndMat63( void )
    {
        return BMatrix63(arb::rndMat3(), arb::rndMat3());
    }

    BMatrix36
    rndMat36( void )
    {
        return BMatrix36(arb::rndMat3(), arb::rndMat3());
    }

    BMatrix3
    rndRot( void )
    {
        BScalar theta = 0.0;
        BVector3 axis = B_XAXIS;
        
        if (rndFloat() > 0.99)
        {
            int c = rndInt(7);
            switch (c)
            {
                case 0 : theta =  B_PI;   break;
                case 1 : theta = -B_PI;   break;
                case 2 : theta =  B_PI_2; break;
                case 3 : theta = -B_PI_2; break;
                case 4 : theta =  B_PI_4; break;
                case 5 : theta = -B_PI_4; break;
                case 6 : theta =  0.0;    break;
                default: break;
            }
        }
        else
        {
            theta = rndFloat(-B_PI, B_PI);
        }
        
        if (rndFloat() > 0.99)
        {
            axis = rndAxis();
        }
        else
        {
            axis = rndNormal3();
        }
        //axis = rndNormal3();
        //theta = rndFloat(-B_PI, B_PI);
        return glm::mat3_cast(glm::angleAxis(theta, axis));
    }



    BQuat
    rndQuat( void )  { return glm::quat_cast(rndRot()); }


    BTransform
    rndTransform( void )
    {
        BMatrix3 E = rndRot();   // B_IDENTITY_3x3 - pure translate
        BVector3 r = rndVec3();  // B_ZERO_3 - pure rotation
        BTransform X(E,r);
        
        return X;
    }

    BInertia
    rndInertia( void )
    // more work needed here
    {
        BMatrix3 I(B_ZERO_3x3);
        
        BScalar mass = arb::rndFloat(10.0, 100.0);
        BVector3 diag = rndVec3(0.0, RANGE);
        
        I[0][0] = diag[1] + diag[2];
        I[1][1] = diag[0] + diag[2];
        I[2][2] = diag[0] + diag[1];
        
        BInertia inertia(mass, I);
        
        // rotate and shift
        inertia.transform(rndRot(), rndVec3());
        
        assert(inertia.valid());
        return inertia;
    }

    BRBInertia
    rndRBInertia( void )
    {
        BInertia I = rndInertia();
        BRBInertia rbi = BRBInertia(I);
        
        return rbi;
    }

    BABInertia
    rndABInertia( void )
    {
        BInertia I = rndInertia();
        BABInertia abi(I);
        
        return abi;
    }


    std::vector<BScalar>
    rndVector( int len, double min, double max )
    {
        std::vector<BScalar> retVal(len);
        
        for (auto &v : retVal)
            v = arb::rndFloat(min, max);
        
        return retVal;
    }

}


