/* BSpatialChecks 07/04/2026

         $$$$$$$$$$$$$$$$$$$$$$$$$$
         $   BSpatialChecks.cpp   $
         $$$$$$$$$$$$$$$$$$$$$$$$$$

 by W.B. Yates

*/

#ifndef BSPATIALCHECKS_H
#include "BSpatialChecks.h"
#endif

#ifndef BGLM_H
#include "BGLM.h"
#endif


#ifndef BRANDOMTYPES_H
#include "BRandomTypes.h"
#endif

#ifndef BSTDEXP_H
#include "BStdExp.h"
#endif

#ifndef BIOTA_H
#include "BIota.h"
#endif

#include <string>
#include <vector>
#include <map>
#include <iostream>

class BSpatialChecks
{
public:

    BSpatialChecks( void ) : totalTests(0), failedTests(0), verbose(false) {}
    BSpatialChecks( bool display ) : totalTests(0), failedTests(0), verbose(display) {}
    ~BSpatialChecks( void ) = default;

    void
    expect( bool condition, const std::string& category, const std::string& testName )
    {
        const int testIndex = totalTests + 1;
        if (!condition)
        {
            std::cout << "  [FAIL] [" << testIndex << "] " << category << " :: " << testName << std::endl;
            ++failedTests;
        }
        else if (verbose)
        {
            std::cout << "  [PASS] [" << testIndex << "] " << category << " :: " << testName << std::endl;
        }
        ++totalTests;
    }

    void
    section( const std::string& name )
    {
        if (verbose)
            std::cout << "\n--- " << name << " ---" << std::endl;
    }

    bool
    summary( void )
    {
        if (failedTests > 0)
        {
            std::cout << "\nFATAL: " << failedTests << "/" << totalTests << " checks failed!" << std::endl;
            return false;
        }
        std::cout << "\nSUCCESS: All " << totalTests << " consistency checks passed." << std::endl;
        return true;
    }

    int totalTests;
    int failedTests;
    bool verbose;
};

//
// Specific Test Suites --- BSpatialChecks
//

void
run_adjoint_tests(BSpatialChecks &st)
{
    st.section("Adjoint Identities");

    BTransform X = arb::rndTransform();
    BVector6 f = arb::rndVec6();
    BVector6 v = arb::rndVec6();

    // test apply toMatrix
    bool A = arb::nearZero(arb::applyForce(X, f) - (arb::toForce(X) * f));
    bool B = arb::nearZero(arb::applyMotion(X, v) - (arb::toMotion(X) * v));
    bool C = arb::nearZero(arb::applyForceInverse(X, f) - (arb::toForceInverse(X) * f));
    bool D = arb::nearZero(arb::applyMotionInverse(X, v) - (arb::toMotionInverse(X) * v));

    st.expect(A, "Adjoint", "Force - apply vs toMatrix");
    st.expect(B, "Adjoint", "Motion  - apply vs toMatrix");
    st.expect(C, "Adjoint", "Force inverse - apply vs toMatrix");
    st.expect(D, "Adjoint", "Motion inverse - apply vs toMatrix");

    // inverse motion
    bool Em = arb::nearZero(arb::applyMotion(X, arb::applyMotionInverse(X, f)) - f);
    bool Fm = arb::nearZero(arb::applyMotion(X, arb::applyMotion(arb::inverse(X), f) ) - f);
    bool Gm = arb::nearZero(arb::toMotion(X) *  arb::toMotionInverse(X) - B_IDENTITY_6x6);
    bool Hm = arb::nearZero(arb::toMotionInverse(X) * arb::toMotion(X) - B_IDENTITY_6x6);
    
    st.expect(Em, "Adjoint", "Inverse - Motion(ForceMotion(X)) == Identity");
    st.expect(Fm, "Adjoint", "Inverse - Motion(Motion(invX)) ==  Identity");
    st.expect(Gm, "Adjoint", "Inverse - Motion(X) * Motionnverse(X) == Identity");
    st.expect(Hm, "Adjoint", "Inverse - Motionnverse(X) * Motion(X) == Identity");
    
    // inverse force
    bool Ef = arb::nearZero(arb::applyForce(X, arb::applyForceInverse(X, f)) - f);
    bool Ff = arb::nearZero(arb::applyForce(X, arb::applyForce(arb::inverse(X), f) ) - f);
    bool Gf = arb::nearZero(arb::toForce(X) *  arb::toForceInverse(X) - B_IDENTITY_6x6);
    bool Hf = arb::nearZero(arb::toForceInverse(X) * arb::toForce(X) - B_IDENTITY_6x6);


    st.expect(Ef, "Adjoint", "Inverse - Force(ForceInverse(X)) == Identity");
    st.expect(Ff, "Adjoint", "Inverse - Force(Force(invX)) ==  Identity");
    st.expect(Gf, "Adjoint", "Inverse - Force(X) * ForceInverse(X) == Identity");
    st.expect(Hf, "Adjoint", "Inverse - ForceInverse(X) * Force(X) == Identity");

    // transpose
    bool I = arb::nearZero(arb::toMotionInverse(X) - arb::transpose(arb::toForce(X)));
    bool J = arb::nearZero(arb::transpose(arb::toForceInverse(X)) - arb::toMotion(X));

    st.expect(I, "Adjoint", "Transpose - MotionInverse(X) == Force(X)^T");
    st.expect(J, "Adjoint", "Transpose - ForceInverse(X)^T == Motion(X)");

    // Modern Robotics Prop 3.21, pg 100 : Ad[T1]*Ad[T2] == Ad[T1*T2]
    BTransform T1 = arb::rndTransform();
    BTransform T2 = arb::rndTransform();

    bool K = arb::nearZero((arb::toForce(T1) * arb::toForce(T2)) - arb::toForce(T1 * T2));
    bool L = arb::nearZero((arb::toMotion(T1) * arb::toMotion(T2)) - arb::toMotion(T1 * T2));

    st.expect(K, "Adjoint", "Prop 3.21 - composition chain");
    st.expect(L, "Adjoint", "Prop 3.21 - dual composition chain");

    // power invariance (RBDA Section 2.6, page 17)
    BScalar p_orig = arb::dot(f, v);
    BScalar p_tran = arb::dot(arb::applyForce(X, f), arb::applyMotion(X, v));

    st.expect(arb::nearZero(p_orig - p_tran), "Adjoint", "Physics - power invariance under X");
}

void
run_inertia_tests(BSpatialChecks &st)
{
    st.section("3D Rotational Inertia");

    BInertia I3 = arb::rndInertia();
    BTransform X = arb::rndTransform();

    // symmetry check
    bool SYM = arb::nearZero(BMatrix3(I3) - arb::transpose(I3));
    st.expect(SYM, "Inertia", "I is symmetric");
         
    // check inertia at origin matches spatial inertia at origin
    BRBInertia I6(I3.mass(), I3.h(), I3.I());

    st.expect(arb::nearZero(I6.I() - BMatrix3(I3.I())), "Inertia", "Rotational and spatial inertia at origin match");

    // check inetia transform matches spatial transform
    I6 = X.apply(I6);
    I3.transform(X.E(), X.r());
    st.expect(arb::nearZero(I6.Icom() - BMatrix3(I3.Icom())), "Inertia", "Rotational and spatial transform match");

    // shift test - shift to some r and then back again
    BVector3 r = arb::rndVec3();
    BInertia tmp = I3;

    I3.shift( r );
    I3.shift( -r );

    st.expect(arb::nearZero(I3 - tmp), "Inertia", "Shift test");
}

void
run_rbinertia_tests(BSpatialChecks &st)
{
    st.section("Rigid Body Inertia");

    BRBInertia I = arb::rndInertia();
    BTransform X = arb::rndTransform();

    // symmetry check
    bool SYM = arb::nearZero(BMatrix6(I) - arb::transpose(I));
    st.expect(SYM, "RBInertia", "I is symmetric");
         
    // basic inverse
    BMatrix6 I_mat(I);

    bool R = arb::nearZero((I_mat * arb::inverse(I)) - B_IDENTITY_6x6);
    bool S = arb::nearZero((arb::inverse(I) * I_mat) - B_IDENTITY_6x6);

    st.expect(R, "RBInertia", "I * I^{-1} == Identity");
    st.expect(S, "RBInertia", "I^{-1} * I == Identity");

    // world inverse
    BMatrix6 I_w  = arb::transpose(X) * I * X; // inertia in world coords
    BMatrix6 invI_w = arb::inverse(X) * arb::inverse(I) * arb::toForce(X); // inverse inertia in world coords

    bool T = arb::nearZero((I_w * invI_w) - B_IDENTITY_6x6);
    st.expect(T, "RBInertia", "I_w * I_w^{-1} == Identity");

    BVector6 v1 = arb::rndVec6();
    BVector6 rhs1 = (I * v1);
    BVector6 lhs1 = (BMatrix6(I) * v1);
    bool test1 = arb::nearZero(lhs1 - rhs1);
    st.expect(test1, "RBInertia", "I * v == BMatrix6(I) * v");

    BMatrix63 V1 = arb::rndMat63();
    BMatrix63 rhs2 = (I * V1);
    BMatrix63 lhs2 = (BMatrix6(I) * V1);
    bool test2 = arb::nearZero(lhs2 - rhs2);
    st.expect(test2, "RBInertia", "I * m63 == BMatrix6(I) * m63");

    // apply: I' = X^* * I * X^{-1}
    BRBInertia I_apply   = X.apply(I);
    BMatrix6  I_expected = arb::toForce(X) * BMatrix6(I) * arb::inverse(X);
    bool testn = arb::nearZero(BMatrix6(I_apply) - I_expected);
    st.expect(testn, "RBInertia", "I' = X^* * I * X^{-1} (a)");

    // variants : I' = X^* * I * X^{-1}
    BMatrix6 A = arb::transpose(BMatrix6(arb::inverse(X))) * BMatrix6(I) * BMatrix6(arb::inverse(X));
    BMatrix6 B = arb::toForce(X) * BMatrix6(I) * BMatrix6(arb::inverse(X));
    BMatrix6 C = arb::toForce(X) * I * arb::inverse(X);
    BMatrix6 D = arb::transpose(arb::inverse(X)) * BMatrix6(I) * arb::inverse(X);
    BMatrix6 E = BMatrix6(I_apply);

    st.expect(arb::nearZero(A - E), "RBInertia", "I' = X^* * I * X^{-1} (b)");
    st.expect(arb::nearZero(B - E), "RBInertia", "I' = X^* * I * X^{-1} (c)");
    st.expect(arb::nearZero(C - E), "RBInertia", "I' = X^* * I * X^{-1} (d)");
    st.expect(arb::nearZero(D - E), "RBInertia", "I' = X^* * I * X^{-1} (e)");

    // apply transpose : X^T * I * X
    BRBInertia I_trans = X.applyTranspose(I);
    BMatrix6 I_expected2 = arb::transpose(X) * BMatrix6(I) * X;
    st.expect(arb::nearZero(BMatrix6(I_trans) - I_expected2), "RBInertia", "I' = X^T * I * X (a)");

    // variants : X^T * I * X
    BMatrix6 F = arb::transpose(BMatrix6(X)) * BMatrix6(I) * BMatrix6(X);
    BMatrix6 G = arb::transpose(X) * I * X;
    BMatrix6 H = BMatrix6(I_trans);

    st.expect(arb::nearZero(F - H), "RBInertia", "I' = X^T * I * X (b)");
    st.expect(arb::nearZero(G - H), "RBInertia", "I' = X^T * I * X (c)");
 
}

void
run_abinertia_tests(BSpatialChecks &st)
{
    st.section("Articulated Body Inertia");

    // symmetry of ABI projection
    BABInertia I = arb::rndABInertia();
    BTransform X = arb::rndTransform();
    BVector6 S = arb::rndVec6();
    BVector6 U = BMatrix6(I) * S;
    BScalar  d = arb::dot(S, U);

    if (abs(d) > 1E-6)
    {
        BMatrix6 I_next = BMatrix6(I) - (arb::outer(U, U) / d);
        st.expect(arb::nearZero(I_next - arb::transpose(I_next)), "ABInertia", "Projection Symmetry");
    }
         
    // symmetry check
    bool SYM = arb::nearZero(BMatrix6(I) - arb::transpose(I));
    st.expect(SYM, "ABInertia", "I is symmetric");
         
    // basic inverse
    BMatrix6 I_mat(I);
    st.expect(arb::nearZero((I_mat * arb::inverse(I)) - B_IDENTITY_6x6), "ABInertia", "I * I^{-1} == Identity");
    st.expect(arb::nearZero((arb::inverse(I) * I_mat) - B_IDENTITY_6x6), "ABInertia", "I^{-1} * I == Identity");

    // world inverse
    BMatrix6 I_w  = arb::transpose(X) * I * X; // inertia in world coords
    BMatrix6 invI_w = arb::inverse(X) * arb::inverse(I) * arb::toForce(X); // inverse inertia in world coords
    st.expect(arb::nearZero((I_w * invI_w) - B_IDENTITY_6x6), "ABInertia", "I_w * I_w^{-1} == Identity");

    BVector6 v1 = arb::rndVec6();
    BVector6 rhs1 = (I * v1);
    BVector6 lhs1 = (BMatrix6(I) * v1);
    bool test1 = arb::nearZero(lhs1 - rhs1);
    st.expect(test1, "ABInertia", "I * v == BMatrix6(I) * v");

    BMatrix63 V1 = arb::rndMat63();
    BMatrix63 rhs2 = (I * V1);
    BMatrix63 lhs2 = (BMatrix6(I) * V1);
    bool test2 = arb::nearZero(lhs2 - rhs2);
    st.expect(test2, "ABInertia", "I * m63 == BMatrix6(I) * m63");

    // apply - X^* * I * X^{-1}
    BABInertia I1 = X.apply( I );

    BMatrix6 A = (arb::toForce(X) * I) * arb::inverse(X);
    BMatrix6 B = (arb::transpose(arb::inverse(X)) * I) * arb::inverse(X);
    BMatrix6 C = (arb::transpose(BMatrix6(arb::inverse(X))) * BMatrix6(I)) * BMatrix6(arb::inverse(X));
    BMatrix6 D = BMatrix6(I1);

    st.expect(arb::nearZero(A - D), "ABInertia", "I' = X^* * I * X^{-1} (a)");
    st.expect(arb::nearZero(B - D), "ABInertia", "I' = X^* * I * X^{-1} (b)");
    st.expect(arb::nearZero(C - D), "ABInertia", "I' = X^* * I * X^{-1} (c)");

    // apply transpose -  X^T * I * X
    BABInertia I2 = X.applyTranspose( I );
    BMatrix6 E = arb::transpose(X) * I * X;
    BMatrix6 F = arb::transpose(BMatrix6(X)) * BMatrix6(I) * BMatrix6(X);
    BMatrix6 G = arb::transpose(X) * BMatrix6(I) * BMatrix6(X);
    BMatrix6 H = BMatrix6(I2);

    st.expect(arb::nearZero(E - H), "ABInertia", "I' = X^T * I * X (a)");
    st.expect(arb::nearZero(F - H), "ABInertia", "I' = X^T * I * X (b)");
    st.expect(arb::nearZero(G - H), "ABInertia", "I' = X^T * I * X (c)");
}

void
run_transform_tests(BSpatialChecks &st)
{
    st.section("Transform Test");


    BTransform X = arb::rndTransform();
    BTransform Y = arb::rndTransform();

    // BTransform Identities 1,2,3
    BMatrix6 A = X * arb::inverse(X);
    BMatrix6 B = arb::inverse(X) * X;
    BMatrix6 C = arb::transpose(X) * arb::toForce(X);

    st.expect(arb::nearZero(A - B_IDENTITY_6x6), "Transform", "Inverse - X * X^{-1} == Identity");
    st.expect(arb::nearZero(B - B_IDENTITY_6x6), "Transform", "Inverse - X^{-1} * X == Identity");
    st.expect(arb::nearZero(C - B_IDENTITY_6x6), "Transform", "Dual identity - X^T * X^* == Identity");

    // transform BVector6
    BVector6 v = arb::rndVec6();

    BVector6 res1 =  X.apply(v);
    BVector6 res2 =  BMatrix6(X) * v;
    st.expect(arb::nearZero(res2 - res1), "Transform", "X.apply(v6) == BMatrix6(X) * v6");

    BVector6 res3 =  X.applyTranspose(v);
    BVector6 res4 =  arb::transpose(X) * v;
    st.expect(arb::nearZero(res4 - res3), "Transform", "X.applyTranspose(v6) == arb::transpose(X) * v6");

    // transform BMatrix63
    BMatrix63 m = arb::rndMat63();
    BMatrix63 res5 =  X.apply(m);
    BMatrix63 res6 =  BMatrix6(X) * m;
    st.expect(arb::nearZero(res6 - res5), "Transform", "X.apply(m63) == BMatrix6(X) * m63");

    BMatrix63 res7 =  X.applyTranspose(m);
    BMatrix63 res8 =  arb::transpose(X) * m;
    BMatrix63 res9 =  arb::toForceInverse(X) * m;
    st.expect(arb::nearZero(res7 - res8), "Transform", "X.applyTranspose(m63) == arb::transpose(X) * m63");
    st.expect(arb::nearZero(res7 - res9), "Transform", "X.applyTranspose(m63) == arb::toForceInverse(X) * m63");

    BMatrix6 res10 = BMatrix6(X) * BMatrix6(Y);
    BTransform res11 = (X * Y);
    st.expect(arb::nearZero(res10 - res11), "Transform", "BMatrix6(X * Y) == BMatrix6(X) * BMatrix6(Y)");

    // transform Vector3 - 3D points
    BVector3 p = arb::rndVec3();

    // point composition: (X*Y) body->base is Y's map applied after X's
    bool test12 = arb::nearZero((X * Y).applyTranspose(p) - Y.applyTranspose(X.applyTranspose(p)));
    st.expect(test12, "Transform", "3D (X*Y).applyTranspose(p) == Y.applyTranspose(X.applyTranspose(p))");

    // and the base->body direction, in the opposite order
    bool test13 = arb::nearZero((X * Y).apply(p) - X.apply(Y.apply(p)));
    st.expect(test13, "Transform", "3D (X*Y).apply(p) == X.apply(Y.apply(p))");

    bool test14 = arb::nearZero(arb::inverse(Y).apply(Y.apply(p)) - p);
    st.expect(test14, "Transform", "3D point round trip within BTransform (1)");

    bool test15 = arb::nearZero(arb::inverse(Y).applyTranspose(Y.applyTranspose(p)) - p);
    st.expect(test15, "Transform", "3D point round trip within BTransform (2)");

    bool test16 = arb::nearZero(Y.apply(Y.applyTranspose(p)) - p);
    st.expect(test16, "Transform", "3D point round trip within BTransform (3)");

    bool test17 = arb::nearZero(Y.applyTranspose(Y.apply(p)) - p);
    st.expect(test17, "Transform", "3D point round trip within BTransform (4)");

    // transform Vector6 - 6D points
    BVector6 q = arb::rndVec6();
    BVector6 r = arb::rndVec6();

    bool test20 = arb::nearZero(arb::inverse(Y).apply(Y.apply(q)) - q);
    st.expect(test20, "Transform", "6D point round trip within BTransform (1)");

    bool test21 = arb::nearZero(arb::inverse(Y).applyTranspose(Y.applyTranspose(q)) - q);
    st.expect(test21, "Transform", "6D point round trip within BTransform (2)");

    bool test22 = arb::nearZero( arb::dot(q, X.apply(r)) - arb::dot(X.applyTranspose(q), r));
    st.expect(test22, "Transform", "Transpose / adjoint duality");

    BTransform Z = arb::rndTransform();

    bool test23 = arb::nearZero( ((X * Y) * Z).apply(p) - (X * (Y * Z)).apply(p));
    st.expect(test23, "Transform", "3D Composition associativity - ((X * Y) * Z) == (X * (Y * Z)) - apply(p)");
    bool test24 = arb::nearZero( ((X * Y) * Z).applyTranspose(p) - (X * (Y * Z)).applyTranspose(p));
    st.expect(test24, "Transform", "3D Composition associativity - ((X * Y) * Z) == (X * (Y * Z)) - applyTranspose(p)");

    bool test25 = arb::nearZero( ((X * Y) * Z).apply(q) - (X * (Y * Z)).apply(q));
    st.expect(test25, "Transform", "6D Composition associativity - ((X * Y) * Z) == (X * (Y * Z)) - apply(q)");
    bool test26 = arb::nearZero( ((X * Y) * Z).applyTranspose(q) - (X * (Y * Z)).applyTranspose(q));
    st.expect(test26, "Transform", "6D Composition associativity - ((X * Y) * Z) == (X * (Y * Z)) - applyTranspose(q)");

    BRBInertia I = arb::rndRBInertia();
    bool test27 = arb::nearZero(Y.applyTranspose(Y.apply(I)) - I);
    st.expect(test27, "Transform", "RBInertia round trip within BTransform (1)");
    
    bool test28 = arb::nearZero(Y.apply(Y.applyTranspose(I)) - I);
    st.expect(test28, "Transform", "RBInertia round trip within BTransform (2)");
    
    BABInertia Ia = arb::rndABInertia();
    bool test29 = arb::nearZero(Y.applyTranspose(Y.apply(Ia)) - Ia);
    st.expect(test29, "Transform", "ABInertia round trip within BTransform (1)");
    
    bool test30 = arb::nearZero(Y.apply(Y.applyTranspose(Ia)) - Ia);
    st.expect(test30, "Transform", "ABInertia round trip within BTransform (2)");
    
    
    // physics tests
    BTransform X_w = arb::rndTransform();
    BVector6 h_w = arb::rndVec6();  // recall momentum is a force vector

    // body coords momentum and velocity
    BVector6 h_b = arb::toForce(X_w) * h_w;
    BVector6 v_b = arb::inverse(I) * h_b;  // RBDA, eqn 2.61, page 32.

    // world coords velocity
    BVector6 v_w    = arb::inverse(X_w) * v_b;
    BMatrix6 invI_w = arb::inverse(X_w) * arb::inverse(I) * arb::toForce(X_w);  // RBDA, Table 2.5, page 34
    BVector6 my_v_w = invI_w * h_w;
    BMatrix6 invI_b = (X_w * invI_w * arb::transpose(X_w));

    st.expect(arb::nearZero(my_v_w - v_w), "Transform", "World coords and velocity");

    // if a force f acts on a rigid body having a velocity v, then
    // the power delivered by the force is f \dot v (RDBA, Scalar Products, page 19).
    bool power_test = arb::nearZero(arb::dot(h_w, v_w) - arb::dot(h_b, v_b));
    st.expect(power_test, "Transform", "Power Identity - arb::dot(h_w, v_w) == arb::dot(h_b, v_b)");

    st.expect(arb::nearZero(invI_b - arb::inverse(I)), "Transform", "Inverse inertia transform");

    // generate a new random body velocity and a valid spatial rigid-body inertia
    v_b = arb::rndVec6();
    BRBInertia I_b = arb::rndInertia();

    // transform velocity to world coordinates: v_w = X_w * v_b (where X_w is body-to-world transform)
    v_w = X_w * v_b;

    // transform spatial inertia to world coordinates using the contravariant congruence rule:
    // I_w = X_w^{-T} * I_b * X_w^{-1}  (or using library transform utilities)
    BMatrix6 X_inv = arb::inverse(X_w);
    BMatrix6 I_w   = arb::transpose(X_inv) * I_b * X_inv;

    // compute momentum in both frames: h = I * v
    h_b = I_b * v_b;
    h_w = I_w * v_w;

    // compute kinetic energy: K = 0.5 * v^T * h  (since h = I*v, this is 0.5 * v^T * I * v)
    BScalar K_b = B_HALF * arb::dot(v_b, h_b);
    BScalar K_w = B_HALF * arb::dot(v_w, h_w);

    // assert that kinetic energy is invariant across coordinate frames
    bool kinetic_energy_test = arb::nearZero(K_w - K_b);
    st.expect(kinetic_energy_test, "Transform", "Kinetic Energy Invariance - 0.5 * v_w^T * I_w * v_w == 0.5 * v_b^T * I_b * v_b");
}

void
run_lie_group_tests(BSpatialChecks &st)
{
    st.section("Lie Theory (exp/log)");

    //
    // 3D log/exp identity
    //

    BVector3 w = arb::rndNormal3();

    // log(exp(v)) == v identity
    BScalar theta = arb::rndFloat(0, B_PI - 0.01);
    BVector3 x = w * theta;
    BMatrix3 R = arb::exp( x );
    BVector3 y = arb::log(R);
    bool test1 = arb::nearZero(x - y);
    st.expect(test1, "Lie", "3D - log(exp(v)) == v");

    // exp(log(T)) == T identity
    BMatrix3 T = arb::rndRot();
    y = arb::log(T);
    BMatrix3 S = arb::exp(y);
    st.expect(arb::nearZero(T - S), "Lie", "3D - exp(log(X)) == X");

    // Jacobian test
    // note Euler vector wv - where length |wv| < pi is angle of rotation,
    // and direction axis = arb::normalize(wv) is the axis of rotation.
    // log is the inverse of exp only for rotation angle |wv| < pi (larger angles wrap)
    BScalar angle = arb::rndFloat();
    BVector3 wv = angle * BScalar(B_PI - 0.01) * arb::rndNormal3();   // |wv| in [0, pi - 0.05)
    BVector6 v(wv, arb::rndVec3());

    bool testA = arb::nearZero(arb::leftJacobian(wv) * arb::leftJacobianInverse(wv) - B_IDENTITY_3x3);
    st.expect(testA, "Lie", "Jacobian test : J_l(v) * inv_J_l(v) == Identity");

    // Angles near to pi
    BVector3 npAxis = arb::rndNormal3();
    BScalar  npTheta = arb::rndFloat(B_PI - 0.01, B_PI);
    BMatrix3 Rnp = arb::exp(npAxis * npTheta);
    BVector3 wnp = arb::log(Rnp);

    bool testB = arb::nearZero(Rnp - arb::exp(wnp));
    st.expect(testB, "Lie", "3D - near pi, exp(log(R)) == R");

    bool testC = arb::nearZero(arb::length(wnp) - npTheta, 1E-8);
    st.expect(testC, "Lie", "3D - near pi, |log(R)| == theta");

    BVector6 vnp;
    vnp.ang(npTheta * npAxis);
    vnp.lin(arb::rndVec3());

    BTransform Xnp = arb::exp(vnp);
    BTransform Ynp = arb::exp(arb::log(Xnp));
    bool testD = arb::nearZero(BMatrix6(Ynp) - BMatrix6(Xnp));
    st.expect(testD, "Lie", "6D Transform - near pi, exp(log(X)) == X");

    //
    // 6D log/exp identity
    //

    // log(exp(v)) == v identity
    BTransform X = arb::exp(v);
    BVector6 v_recovered = arb::log(X);
    st.expect(arb::nearZero(v - v_recovered), "Lie", "6D Transform - log(exp(v)) == v");

    // exp(log(X)) == X identity
    BTransform W = arb::rndTransform();
    BVector6 h = arb::log(W);
    BTransform Y = arb::exp(h);
    st.expect(arb::nearZero(BMatrix6(Y) - BMatrix6(W)), "Lie", "6D Transform - exp(log(X)) == X");

    BMatrix6 M_alg = arb::crossm(v); // This is the Generator (Algebra)
    BVector6 v2 = arb::uncross(M_alg);
    st.expect(arb::nearZero(v - v2), "Lie", "6D Matrix - uncross(arb::crossm(v)) == v");

    BMatrix6 rhs = arb::logm(arb::expm(M_alg));
    // logm(expm(m)) == v identity
    st.expect(arb::nearZero(rhs - M_alg), "Lie", "6D Matrix - logm(expm(M)) == M");

    BMatrix6 m = BMatrix6(X);
    BMatrix6 lhs = arb::expm(arb::logm(X));
    // exp(log(X)) == X identity
    st.expect(arb::nearZero(lhs - m), "Lie", "6D Matrix - expm(logm(X)) == X");

    // exp(-v) == inverse(exp(v))
    st.expect(arb::nearZero(BMatrix6(arb::exp(-v)) - BMatrix6(arb::inverse((arb::exp(v))))), "Lie", "6D exp mapping: exp(-v) == inverse(exp(v))");

    // The Adjoint Identity is a fundamental properties of Lie theory
    // In Lie group theory, the identity
    //     exp(Ad_X * u) == X * exp(u) * X^{-1}
    // is defined for motion vectors (twists).
    BVector6 v1 = arb::log(X);
    BMatrix6 rhs4 =  BMatrix6(arb::exp(arb::toMotion(X) * v1));
    BMatrix6 lhs4 = BMatrix6(X * arb::exp(v1) * arb::inverse(X));
    st.expect(arb::nearZero(lhs4 - rhs4), "Lie", "Adjoint Identity (a)");

    BTransform Z = arb::rndTransform();
    BVector6 u   = arb::rndVec6();

    // Note RBDL methods follow Featherstone's definitions,
    // The arb::toMotion() and BTransform classes match
    // toMatrixAdjoint() and SpatialTransform (from RBDL) numerically.
    BMatrix6 AdZ = arb::toMotion(Z);
    BTransform lhs1 = arb::exp(AdZ * u);
    BTransform rhs1 = Z * arb::exp(u) * arb::inverse(Z);
    bool match = arb::nearZero(BMatrix6(lhs1) - BMatrix6(rhs1));

    st.expect(match, "Lie", "Adjoint Identity (b)");

    // toHomogeneous(exp(v)) vs the standard SE(3) exponential, summed as a 4x4 series.
    // Reference uses the standard skew matrix [w]x (column j = w x e_j), built from glm::cross.
    // toHomogeneous(exp(v)) is the standard SE(3) exponential of (-w, -v_lin)
    BMatrix4 m4 = arb::toHomogeneous(arb::exp(v));
    BMatrix4 n4 = arb::std_exp(-v);
    bool test21 = arb::nearZero(m4 - n4);
    st.expect(test21, "Lie", "toHomogeneous(exp(v)) == std_exp(-w, -v_lin)");

    // equivalently, with the sign flipped on the argument
    bool test22 = arb::nearZero(arb::toHomogeneous(arb::exp(-v)) - arb::std_exp(v));
    st.expect(test22, "Lie", "toHomogeneous(exp(-v)) == std_exp(w, v_lin)");
}

void
run_homogeneous_tests(BSpatialChecks &st)
{
    st.section("Homogeneous Conversions");

    BTransform X = arb::rndTransform();
    BTransform Y = arb::rndTransform();
    BMatrix4 M = arb::toHomogeneous(X);
    BVector3 p = arb::rndVec3();

    bool test1 = arb::nearZero(arb::toHomogeneous(X) * arb::toHomogeneousInverse(X) - B_IDENTITY_4x4);
    st.expect(test1, "Homogeneous", "Homogeneous inverse (a)");

    bool test2 = arb::nearZero(arb::toHomogeneousInverse(X) - glm::inverse(arb::toHomogeneous(X)));
    st.expect(test2, "Homogeneous", "Homogeneous inverse (b)");

    BTransform X_recovered = arb::fromHomogeneous(M);
    bool test3 = arb::nearZero(X_recovered.E() - X.E());
    bool test4 = arb::nearZero(X_recovered.r() - X.r());
    st.expect(test3 && test4, "Homogeneous", "Homogeneous round trip X -> M -> X");

    BVector3 out1 = X.applyTranspose(p);
    BVector3 out2 = arb::toHomogeneous(X) * BVector4(p,1.0);
    bool test5 = arb::nearZero(out1 - out2);

    st.expect(test5, "Homogeneous", "X.applyTranspose() * p ==  toHomogeneous(X) * p");

    BVector3 out3 = X.apply(p);
    BVector3 out4 = arb::toHomogeneousInverse(X) * BVector4(p,1.0);
    bool test6 = arb::nearZero(out3-out4);
    st.expect(test6, "Homogeneous", "X.apply() * p ==  toHomogeneousInverse(X) * p");

    bool test7 = arb::nearZero(arb::fromHomogeneousInverse(arb::toHomogeneousInverse(X)).E() - X.E());
    bool test8 = arb::nearZero(arb::fromHomogeneousInverse(arb::toHomogeneousInverse(X)).r() - X.r());
    st.expect(test7 && test8, "Homogeneous", "fromHomogeneousInverse(toHomogeneousInverse(X)) == X");

    bool test9 = arb::nearZero(arb::toHomogeneous(arb::fromHomogeneous(M)) - M);
    st.expect(test9, "Homogeneous", "toHomogeneous(fromHomogeneous(M)) == M");

    BMatrix4 invM = arb::toHomogeneousInverse(X);
    bool test10 = arb::nearZero(arb::toHomogeneousInverse(arb::fromHomogeneousInverse(invM)) - invM);
    st.expect(test10, "Homogeneous", "toHomogeneousInverse(fromHomogeneousInverse(X)) == X");

    // composition (this operand order; it follows from operator* giving (Ey Ex, ry + Ey rx))
    bool test11 = arb::nearZero(arb::toHomogeneous(X * Y) - arb::toHomogeneous(Y) * arb::toHomogeneous(X));
    st.expect(test11, "Homogeneous", "Composition: toHomogeneous(X * Y) == toHomogeneous(Y) * toHomogeneous(X)");

    // round trips
    bool test12 = arb::nearZero(BMatrix6(arb::fromHomogeneous(arb::toHomogeneous(X))) - BMatrix6(X));
    st.expect(test12, "Homogeneous", "fromHomogeneous(toHomogeneous(X)) == X");
         
    bool test13 = arb::nearZero(BMatrix6(arb::fromHomogeneousInverse(arb::toHomogeneousInverse(X))) - BMatrix6(X));
    st.expect(test13, "Homogeneous", "fromHomogeneousInverse(toHomogeneousInverse(X)) == X (via BMatrix6)");
}

void
run_cross_tests(BSpatialChecks &st)
{
    st.section("Cross Products");

    // 3D
    BVector3 a = arb::rndVec3();
    BVector3 b = arb::rndVec3();
    BVector3 c = arb::rndVec3();
    BVector3 d = arb::rndVec3();

    // 3D triple product (the Jacobi identity)
    // https://en.wikipedia.org/wiki/Jacobi_identity
    BVector3 test1 = arb::cross(a, arb::cross(b, c)) +
                     arb::cross(b, arb::cross(c, a)) +
                     arb::cross(c, arb::cross(a, b));

    st.expect(arb::nearZero(test1), "Cross", "3D triple product: u×(v×w) + v×(w×u) + w×(u×v) == 0 (the Jacobi identity)");

    bool test2 = arb::nearZero(arb::cross(arb::cross(a,b)) - (arb::cross(a) * arb::cross(b) - arb::cross(b) * arb::cross(a)));
    st.expect(test2, "Cross", "3D cross(cross(a,b)) == (cross(a) * cross(b) - cross(b) * cross(a)) (Identity)");

    bool test3 = (arb::nearZero(arb::uncross(arb::cross(a)) - a));
    st.expect(test3, "Cross", "3D uncross(cross(a)) == a (Identity)");

    bool test4 = (arb::nearZero(arb::cross2t(a) - (arb::cross(a) * arb::cross(-a))));
    st.expect(test4, "Cross", "3D crosst(a) == cross(a) * cross(-a) (Identity)");

    bool test4a = arb::nearZero(arb::cross( arb::cross( arb::cross( a, b ), c ), d )
                                + arb::cross( arb::cross( arb::cross( b, a ), d ), c )
                                + arb::cross( arb::cross( arb::cross( c, d ), a ), b )
                                + arb::cross( arb::cross( arb::cross( d, c ), b ), a ));
    st.expect(test4a, "Cross", "3D Higher-order Jacobi 4-element identity");

    
    bool testA =  arb::nearZero(arb::outer(a,b) - arb::transpose(arb::outer(b,a)));
    st.expect(testA, "Cross", "3D outer product identity (arb::outer(a,b) == arb::transpose(arb::outer(b,a))");
   
    
    // 6D
    BVector6 u = arb::rndVec6();
    BVector6 v = arb::rndVec6();
    BVector6 w = arb::rndVec6();

    bool test5 = (arb::nearZero(arb::uncross(arb::crossm(u)) - u));
    st.expect(test5, "Cross", "6D uncross(crossm(u)) == u (Identity)");

    // (v \cross v) == 0 (use [u \cross v = - v \cross u] - Table 2.3, page 25, RBDA)
    bool test6 = arb::nearZero(arb::crossm(v, v));
    st.expect(test6, "Cross", "crossm(v, v) == 0");

    // vx* == -vx^T (Table 2.3, page 25, RBDA)
    BMatrix6 vx   = BMatrix6(arb::crossm(v));
    BMatrix6 vxf  = BMatrix6(arb::crossf(v));
    bool test7    = arb::nearZero(vxf + arb::transpose(vx));
    st.expect(test7, "Cross", "vx^* == -vx^T (1)");

    bool test7a    = arb::nearZero(arb::transpose(vxf) + vx);
    st.expect(test7a, "Cross", "(vx^*)^T == -vx (2)");

    // scalar product derivative identity: d/dt(dot(f, v))
    // arb::dot(vxf * f, v) + dot(f, vx * v) == 0 (since vx * v is 0)
    bool test8 = arb::nearZero(arb::dot(arb::crossf(v, w), v));
    st.expect(test8, "Cross", "Derivative identity");

    // spatial triple product (the Jacobi identity)
    // https://en.wikipedia.org/wiki/Jacobi_identity
    BVector6 res = arb::crossm(u, arb::crossm(v, w)) +
                   arb::crossm(v, arb::crossm(w, u)) +
                   arb::crossm(w, arb::crossm(u, v));
    bool test9 = arb::nearZero(res);
    st.expect(test9, "Cross", "6D Spatial triple product: u×(v×w) + v×(w×u) + w×(u×v) == 0 (the Jacobi identity)");

    BMatrix6 res2 = arb::crossm(u+v) - (arb::crossm(u) + arb::crossm(v));
    bool test10 = arb::nearZero(res2);
    st.expect(test10, "Cross", "6D Spatial product: arb::crossm(u+v) == (arb::crossm(u) + arb::crossm(v)");

    BMatrix6 res3 = arb::crossf(u+v) - (arb::crossf(u) + arb::crossf(v));
    bool test11 = arb::nearZero(res3);
    st.expect(test11, "Cross", "6D Spatial product: arb::crossf(u+v) == (arb::crossf(u) + arb::crossf(v)");

    BTransform X = arb::rndTransform();

    BMatrix6 res4 = arb::crossm(X*v) - X * arb::crossm(v) * arb::inverse(X);
    bool test12 = arb::nearZero(res4);
    st.expect(test12, "Cross", "6D Spatial product: arb::crossm(X*v) == X * arb::crossm(v) * arb::inverse(X)");

    BMatrix6 res5 = arb::crossf(X*v) - arb::toForce(X) * arb::crossf(v) * arb::toForceInverse(X);
    bool test13 = arb::nearZero(res5);
    st.expect(test13, "Cross", "6D Spatial product: arb::crossf(X*v) == X^* * arb::crossf(v) * arb::inverse(X^*)");

    BVector6 res6 = arb::crossm(u,v) + arb::crossm(v,u);
    bool test14 = arb::nearZero(res6);
    st.expect(test14, "Cross", "6D Spatial product: arb::crossm(u,v) = -arb::crossm(v,u)");

    // Matrix-vector consistency for spatial force cross product: crossf(v, w) == crossf(v) * w
    BVector6 res_f_mat = arb::crossf(v, w) - (arb::crossf(v) * w);
    st.expect(arb::nearZero(res_f_mat), "Cross", "6D Spatial force product: arb::crossf(v,w) == arb::crossf(v) * w");

    // Additivity in the second argument: crossf(u, v + w) == crossf(u, v) + crossf(u, w)
    BVector6 res_f_add = arb::crossf(u, v + w) - (arb::crossf(u, v) + arb::crossf(u, w));
    st.expect(arb::nearZero(res_f_add), "Cross", "6D Spatial force product: arb::crossf(u, v+w) == crossf(u,v) + crossf(u,w)");

    // Scalar-product duality with crossm: dot(crossf(v, f), w) == -dot(f, crossm(v, w))
    BScalar lhs_dual = arb::dot(arb::crossf(v, w), u);
    BScalar rhs_dual = -arb::dot(w, arb::crossm(v, u));
    bool test17 = arb::nearZero(lhs_dual - rhs_dual);
    st.expect(test17, "Cross", "6D Spatial force product: arb::dot(arb::crossf(v, w), u) ==  -arb::dot(w, arb::crossm(v, u))");

    const BVector6 x1 = arb::rndVec6();
    const BVector6 x2 = arb::rndVec6();
    const BVector6 x3 = arb::rndVec6();
    const BVector6 x4 = arb::rndVec6();
    bool test15a = arb::nearZero( arb::crossm( arb::crossm( arb::crossm( x1, x2 ), x3 ), x4 )
                                + arb::crossm( arb::crossm( arb::crossm( x2, x1 ), x4 ), x3 )
                                + arb::crossm( arb::crossm( arb::crossm( x3, x4 ), x1 ), x2 )
                                + arb::crossm( arb::crossm( arb::crossm( x4, x3 ), x2 ), x1 ));
    st.expect(test15a, "Cross", "6D Higher-order Jacobi 4-element identity");
}

//
//
//

void
arithmetic_check(BSpatialChecks &st)
// check basic vector-matrix arithmetic on pre-computed numerical values. Run once.
{

    st.section("Row-Major Vector/Matrix Arithmetic Checks");
    

    // 3D matrix vector mult
    BMatrix3 m3 = arb::iotaMat3();
    BVector3 v3 = arb::iotaVec3();
    const BVector3 ans1( 30.0,36.0,42.0 );
    BVector3 out1 =  m3 * v3;
    bool test1 = arb::nearZero(out1 - ans1);
    st.expect(test1, "Arithmetic", "3D matrix vector multiplication");
    
    // 3D matrix matrix mult - note column-major input
    const BMatrix3 ans2(
         30.0,  36.0,  42.0,
         66.0,  81.0,  96.0,
         102.0,  126.0,  150.0 );
    BMatrix3 out2 = m3 * m3;
    bool test2 = arb::nearZero(out2 - ans2);
    st.expect(test2, "Arithmetic", "3D matrix matrix multiplication");
    
    // 6D matrix vector mult
    BMatrix6 m6 = arb::iotaMat6();
    BVector6 v6 = arb::iotaVec6();
    const BVector6 ans3( 91.0, 217.0, 343.0, 469.0, 595.0, 721.0 );
    BVector6  out3 =  m6 * v6;
    bool test3 = arb::nearZero(out3 - ans3);
    st.expect(test3, "Arithmetic", "6D matrix vector multiplication");
    
    // 6D matrix matrix mult
    const BMatrix6 ans4(
         441.0,  462.0,  483.0,  504.0,  525.0,  546.0,
         1017.0,  1074.0,  1131.0,  1188.0,  1245.0,  1302.0,
         1593.0,  1686.0,  1779.0,  1872.0,  1965.0,  2058.0,
         2169.0,  2298.0,  2427.0,  2556.0,  2685.0,  2814.0,
         2745.0,  2910.0,  3075.0,  3240.0,  3405.0,  3570.0,
         3321.0,  3522.0,  3723.0,  3924.0,  4125.0,  4326.0 );
    BMatrix6  out4 =  m6 * m6;
    bool test4 = arb::nearZero(out4 - ans4);
    st.expect(test4, "Arithmetic", "6D matrix matrix multiplication");
    

    //
    // BMatrix63
    //
    BMatrix63 m63 = arb::iotaMat63();

    // matrix6 matrix36 mult
    const BMatrix63 ans6( 231.0, 252.0, 273.0,
                          537.0, 594.0, 651.0,
                          843.0, 936.0, 1029.0,
                          1149.0, 1278.0, 1407.0,
                          1455.0, 1620.0, 1785.0,
                          1761.0, 1962.0, 2163.0 );
    BMatrix63 out6 = m6 * m63;
    bool test6 = arb::nearZero(out6 - ans6);
    st.expect(test6, "Arithmetic", "BMatrix6 BMatrix63 multiplication");
    
    const BVector6 ans7(14.0, 32.0, 50.0, 68.0, 86.0, 104.0  );
    BVector6 out7 = m63 * v3;

    bool test7 = arb::nearZero(out7 - ans7);
    st.expect(test7, "Arithmetic", "BMatrix63 BVector3 multiplication");
    
    const BMatrix63 ans8(14.0, 32.0, 50.0,
                         32.0, 77.0, 122.0,
                         50.0, 122.0, 194.0,
                         68.0, 167.0, 266.0,
                         86.0, 212.0, 338.0,
                         104.0, 257.0, 410.0);
    
    BMatrix63 out8 = m63 * m3;
    bool test8 = arb::nearZero(out8 - ans8);
    st.expect(test8, "Arithmetic", "BMatrix63 BMatrix3 multiplication");
    
    
    
    //
    //  BMatrix36
    //
    BMatrix36 m36 = arb::iotaMat36();
    

    BVector3 ans9(231.0, 252.00, 273.0);
    BVector3 out9 = m36 * v6;
    bool test9 = arb::nearZero(out9 - ans9);
    st.expect(test9, "Arithmetic", "BMatrix36 BVector6 multiplication");

    BMatrix3 ans10(591.0, 642.0, 693.0,
                   642.0, 699.0, 756.0,
                   693.0, 756.0, 819.0);
    BMatrix3 out10 = m36 * m63;
    bool test10 = arb::nearZero(out10 - ans10);
    st.expect(test10, "Arithmetic", "BMatrix36 BVector63 multiplication");
    
    // matrix63 matrix36 mult
    const BMatrix6 ans5( 14.0, 32.0, 50.0, 68.0, 86.0, 104.0,
                        32.0, 77.0, 122.0, 167.0, 212.0, 257.0,
                        50.0, 122.0, 194.0, 266.0, 338.0, 410.0,
                        68.0, 167.0, 266.0, 365.0, 464.0, 563.0,
                        86.0, 212.0, 338.0, 464.0, 590.0, 716.0,
                        104.0, 257.0, 410.0, 563.0, 716.0, 869.0 );
    BMatrix6 out5 = m63 * m36;
    bool test5 = arb::nearZero(out5 - ans5);
    st.expect(test5, "Arithmetic", "BMatrix63 BMatrix36 multiplication");
    
    

    /*
     //
     // Checks against RBDL v3.4.0
     //
     
     SpatialTransform X;
     X   = Xrot(M_PI_4, Vector3d(1.0, 0.0, 0.0));
     X.r = Vector3d(1.0, 2.0, 3.0);
     SpatialVector v6(1.0, 2.0, 3.0, 4.0, 5.0, 6.0);
     */
    
     // std::cout << X.apply(v6).transpose() << std::endl;
    const BVector6 ans11(1.0, 3.53553391, 0.70710678, 4.0, 7.77817459, 0.70710678 );
    BTransform X;
    X.E(arb::rot(B_PI_4, B_XAXIS));
    X.r(BVector3(1.0,2.0,3.0));
    BVector6 out11 = X * v6;
    bool test11 = arb::nearZero(out11 - ans11);
    st.expect(test11, "Arithmetic", "BTransform BVector6 apply checks with RBDL 3.4.0");
    // std::cout << X.applyTranspose(v6).transpose() << std::endl;
    const BVector6 ans12(18.67766953,  3.51471863, -5.17157288,  4.00000000, -0.70710678,  7.77817459);
    BVector6 out12 = X.applyTranspose(v6);
    bool test12 = arb::nearZero(out12 - ans12);
    st.expect(test12, "Arithmetic", "BTransform BVector6 applyTranspose checks with RBDL 3.4.0");
  
    // basic BTransform X
    v6 = arb::iotaVec6();
    BVector3 translate = arb::iotaVec3();
    BScalar angle = glm::radians(-145.0);
    
    BVector6 ansX = BVector6(1.00000000, -3.35903340, -1.31030326, 4.00000000, -7.53721884, -2.04703008 );
    BVector6 ansY = BVector6(0.90157726, 2.00000000, -3.03103257, 0.16485044, 5.00000000, -7.20921801 );
    BVector6 ansZ = BVector6(-1.96630492, -1.06472765, 3.00000000, -6.14449036, -1.80145448, 6.00000000);

    BVector3 axis = B_XAXIS;
    BMatrix3 Rot = arb::rot(angle, axis);
    X = BTransform (Rot, translate);
    BVector6 outX = X.apply(v6);
    
    axis = B_YAXIS;
    Rot = arb::rot(angle, axis);
    X = BTransform (Rot, translate);
    BVector6 outY = X.apply(v6);
    
    axis = B_ZAXIS;
    Rot = arb::rot(angle, axis);
    X = BTransform (Rot, translate);
    BVector6 outZ = X.apply(v6);
    
    bool testX = arb::nearZero(outX - ansX);
    bool testY = arb::nearZero(outY - ansY);
    bool testZ = arb::nearZero(outZ - ansZ);
    
    st.expect(testX, "Arithmetic", "BTransform BVector6 apply X-AXIS");
    st.expect(testY, "Arithmetic", "BTransform BVector6 apply Y-AXIS");
    st.expect(testZ, "Arithmetic", "BTransform BVector6 apply Z-AXIS");
    

    
}


int
check(int count, int seed)
{
    std::cout << "ARB: Performing consistency " << count << " checks... (seed " << seed << ")\n" << std::endl;
    arb::rndSeed(seed);

    bool verbose = (count == 1);
    BSpatialChecks runner(verbose);


    arithmetic_check(runner); //these are row-major
    
    for (int i = 0; i < count; ++i)
    {
        run_cross_tests(runner);
        run_transform_tests(runner);
        run_adjoint_tests(runner);
        run_homogeneous_tests(runner);
        run_inertia_tests(runner);
        run_rbinertia_tests(runner);
        run_abinertia_tests(runner);
        run_lie_group_tests(runner);

        if (runner.failedTests > 0)
            break;
    }

    if (!runner.summary())
    {
        exit(13);
        return 1; // failure
    }
    return 0; // success
}
