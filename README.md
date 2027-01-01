[![Build Status](https://img.shields.io/github/actions/workflow/status/wbyates777/Articulated-Rigid-Body/ci.yml?branch=main&style=for-the-badge&labelColor=%23131519&label=CI)](https://github.com/wbyates777/Articulated-Rigid-Body/actions)
[![Documentation](https://img.shields.io/badge/docs-Doxygen-%230F79AA?style=for-the-badge&labelColor=%23131519)](https://wbyates777.github.io/Articulated-Rigid-Body/)
[![Release](https://img.shields.io/github/v/release/wbyates777/Articulated-Rigid-Body?style=for-the-badge&labelColor=%23131519&color=%230F79AA)](https://github.com/wbyates777/Articulated-Rigid-Body/releases)
[![License](https://img.shields.io/github/license/wbyates777/Articulated-Rigid-Body?style=for-the-badge&labelColor=%23131519&color=%230F79AA)](https://github.com/wbyates777/Articulated-Rigid-Body/blob/main/LICENSE)
[![C++23](https://img.shields.io/badge/C%2B%2B-23-%230F79AA?style=for-the-badge&labelColor=%23131519&logo=c%2B%2B&logoColor=white)](https://en.cppreference.com/w/cpp/23)


# <img width="80" height="80" alt="icon" src="https://github.com/user-attachments/assets/7e7f598c-a0b1-47de-a18c-6572527ed229" />  Articulated Rigid Body (ARB) 

## Rigid body dynamics for GLM

**Compact C++ articulated rigid body dynamics library implementing:**

* Articulated-body algorithm (ABA) - $O(N_B)$ forward dynamics for kinematic trees.
* Composite Rigid-Body Algorithm (CRBA) - $O(N_B^2)$ joint-space inertia matrix $M(q)$ for kinematic trees.
* Recursive Newton-Euler algorithm (RNEA) - $O(N_B)$ inverse dynamics for kinematic trees.
* Spatial algebra implementation (header-only).
* End-to-end automatic differentiability using autodiff (header-only).
* Collision Resolution –  spatial impulses, GJK/EPA, and 4-point persistent contact manifolds.
* Unified Robot Description Format (URDF) import and export.
  
  
**End-to-end automatic differentiation** enables derivatives  to propagate through the physics pipeline supporting  system identification, gradient based optimisation, and machine learning applications.

Dependencies: STL, GLM, libccd, TinyXML2, autodiff (openGJK optional).

![Platform](https://img.shields.io/badge/platform-Linux%20%7C%20macOS%20%7C%20Windows-%230F79AA?style=for-the-badge&labelColor=%23131519)
---

### Visual Demos


**Simulating a simple real-world robot - the UR5:**

https://youtu.be/73GBdCj8eXg

**Rigid body simulation - stable stacking and resting contacts:**

https://youtu.be/N8p0sYgtOSg

**Rigid body simulation - using collision detection and impulse resolution:**

https://youtu.be/g1jMEpu1sl8

https://youtu.be/R9WmyyQPwlE

**Example of simulating doors with revolute and prismatic joints:**

https://youtu.be/O9h_phDP_tk



---



## ⚡ Quick Start ⚡

If you have CMake and a C++23 compliant compiler, you can clone, download all dependencies, and build ARB with a single command:

```bash
git clone https://github.com/wbyates777/Articulated-Rigid-Body.git && cd Articulated-Rigid-Body && mkdir build && cd build && cmake .. && make -j6
```

---


## Introduction

ARB is a compact implementation of a _differentiable spatial algebra_, designed for use in computer graphics, simulation, and robotics. 

It combines:
- Spatial algebra (6D motion and force vectors),
- Automatic differentiation (AD) across the full simulation pipeline (including contacts),    
- Efficient rigid body dynamics algorithms (ABA, CRBA, RNEA), 
- Collision detection (GJK/EPA), impulse based resolution (PGS solver, 4-point persistent manifolds), and
- URDF text file parser for model import and export.

This allows simulation of articulated systems ranging from simple mechanisms to fully-jointed characters, with support for advanced applications such as system identification and model-based control.


The spatial algebra is used to implement three important rigid body dynamics algorithms: articulated-body algorithm (ABA),
the composite rigid body algorithm (CRBA), 
and the recursive Newton-Euler algorithm (RNEA)  (see Featherstone 2008).
The algebra is also used to implement a _spatial impulse_ based, collision resolution algorithm.
All the algorithms have been tested extensively in a graphical environment.

The implementations of ABA, CRBA, and RNEA presented here are based on those in the well known robotics library RBDL, but are intended for use in computer graphics.
They allow a programmer to handle, in a physically consistent manner, rigid bodies and articulated rigid bodies.
In the context of graphics these articulated bodies could range from a fully-jointed humanoid character, 
to a simple hinged mechanism such as a door. 
 
 Spatial algebra combines the 3D-linear and 3D-angular components of rigid body physics
 and provides a compact notation that significantly reduces the 
"volume of algebra by at least a factor of 4 compared with standard 3D vector notation" (Featherstone 2008).
 Spatial algebra also significantly reduces the complexity of the implementation.


Automatic differentiation is provided by the header-only autodiff library. The spatial algebra, ABA, CRBA, and RNEA are fully differentiable, and so derivatives can propagate from joint states and model parameters through to accelerations, torques and the joint-space inertia matrix. This end-to-end differentiability supports gradient-based optimisation, machine learning, and System Identification (SI). Differentiating across contacts is also possible with the openGJK backend (see Collision Detection below).
  

  The BContactManager class can detect collisions between (pairs of) rigid bodies and can resolve multiple 'contacts' 
 by employing the physical concept of spatial impulse.  

 
This code is written in C++23 and depends primarily on STL and the header-only GLM. 
The header-only autodiff library is required for automatic differentiability, and 
 the openGJK or libccd library for collision detection. The TinyXML2 library is also included to handle URDF files.





## Implementation 

 The implementations presented here, are intended for use in computer graphics, and are 
 based on those in the RBDL library.
 Alternative implementations can be found in the RBDyn library, and the Pinocchio library (see below for links).
 We intentionally use similar variable names and the same object structure and hierarchy as RBDL. 
 This facilitates numerical comparison testing. 
 Some variables have been moved to their appropriate classes and accessor methods 
 have been added throughout. This improves encapsulation and readability.
 

 RBDL, RBDyn, and Pinocchio employ the Eigen3 linear algebra library. Eigen3 supports all matrix sizes, from small 
 fixed-size matrices to arbitrarily large dense matrices, and even sparse matrices.
 This code does not depend on Eigen3, and instead relies on the light-weight, header-only GLM library. 
 GLM (OpenGL Mathematics) is  based on the OpenGL Shading Language (GLSL) specifications, and
 provides a highly optimised implementation of 3D linear algebra primitives. 
 
 The spatial algebra implementation (though not the algorithms) is also header-only, and depends solely on STL and the 3D GLM types: 
 ```
     glm::vec3, glm::mat3, glm::quat,
 ``` 
 and the GLM functions:
 ```
     glm::cross(u,v), glm::dot(u,v), glm::outerProduct(u,v), glm::transpose(m), glm::inverse(m), glm::mat3_cast(q).
 ```

 Given the small number of 3D functions and types employed, it is straightforward to convert back to Eigen3 (although see 
 the note on Eigen3's and GLM's row-major, column-major differences), or 
 replace GLM with a high(er)-performance alternative, such as a custom std::simd 
 linear algebra library. The design goal here is to appropriate GLM's clean and intuitive  syntax,
 while remaining (mostly) agnostic about the underlying implementation.

 In order to implement automatic differentiation it is sufficient to #include "BAutodiff.h" in the BSpatialTypes.h file.
 BAutodiff.h is a wrapper for the header-only autodiff library (see below).
 This enables the automatic computation of derivatives in an efficient and intuitive manner.
 It should be noted that the calculated derivatives are
 more accurate than is the case for finite difference methods.

The collision detection component depends on two external libraries _libccd_ and _openGJK_ (see below).
Libccd is a C library that implements a variant 
of the Gilbert–Johnson–Keerthi algorithm and the Expanded Polytope Algorithm (EPA). OpenGJK is a more modern and efficient C++ implementation of GJK/EPA. 
The OpenGJK used here has been rewritten to use GLM types in order to 
support  autodiff types, and  automatic  differentiation.

 The URDFManager class embeds TinyXML2 (see below). TinyXML2 is a simple, small, and efficient open-source C++ XML parser that can be easily integrated into other programs. It is a rewrite of the original TinyXML, designed to be more memory-efficient, use fewer allocations, and run faster. As TinyXML2 consists of only two files, for simplicity these are included in this codebase.

 
 ## Validation
 
 This implementation has been numerically validated against RBDL v3.4.0 and tested extensively in a graphics environment. 
ARB has been tested against standard industrial robot models including: 
  
    ur5.urdf,  iiwa7.urdf,  iiwa14.urdf,  r1.urdf,  go1.urdf,  atlas_v4.urdf, and  tiago_dual-test.urdf.
  
 The results of testing tiago_dual-test.urdf, a robotic arm with 74 components and 33 degrees of freedom (taken from the RBDL documentation) are shown
 in the table below. The table shows the accelerations for each component calculated using the ABA by RBDL and ARB.
 Notice that the maximum difference across all components is **0.00004228**.

<details>

<summary>Table: Accuracy - RBDL versus ARB </summary>


   | Component  | RBDL | ARB  | Error |
| :---       | ---: | ---: | ---:  |
 | arm_left_1_link (RevoluteZ) | 1.13334594  | 1.13334587 | 0.00000007 | 0.00004228 
 | arm_left_2_link (RevoluteZ) | 1.33469597  | 1.33469690 | 0.00000093 |  
 | arm_left_3_link (RevoluteZ) | 6.03906027  | 6.03905926 | 0.00000101 |  
 | arm_left_4_link (RevoluteZ) | -0.48494582 | -0.48494217 | 0.00000365 |  
 | arm_left_5_link (RevoluteZ) | -14.81612088  | -14.81615380 | 0.00003292 |  
 | arm_left_6_link (RevoluteZ) | 7.32885147  | 7.32883392 | 0.00001755 |  
 | arm_left_7_link (RevoluteZ) | 20.14656743  | 20.14659509 | 0.00002766 |  
 | arm_right_1_link (RevoluteZ) | -0.93252818  | -0.93252727 | 0.00000091 |  
 | arm_right_2_link (RevoluteZ) | -1.47084100  | -1.47084152 | 0.00000052 |  
 | arm_right_3_link (RevoluteZ) | -5.38877947 | -5.38877411 | 0.00000536 |  
 | arm_right_4_link (RevoluteZ) | 0.29798950  | 0.29798830 | 0.00000120 |  
 | arm_right_5_link (RevoluteZ) | 9.84282851  | 9.84286743 | 0.00003892 |  
 | arm_right_6_link (RevoluteZ) | -4.25062650  | -4.25058422 | **0.00004228** |  
 | arm_right_7_link (RevoluteZ) | -15.98574725 | -15.98578116 | 0.00003391 |  
 | caster_back_left_1_link (RevoluteZ) | 326.76781224  | 326.76781224 | 0.00000000 |  
 | caster_back_left_2_link (RevoluteZ) | -0.00172242  | -0.00172242 | 0.00000000 |  
 | caster_back_right_1_link (RevoluteZ) | 326.76781224  | 326.76781224 | 0.00000000 |  
 | caster_back_right_2_link (RevoluteZ) | -0.00172242 | -0.00172242 | 0.00000000 |  
 | caster_front_left_1_link (RevoluteZ) | 326.76781224  | 326.76781224 | 0.00000000 |  
 | caster_front_left_2_link (RevoluteZ) | -0.00172242  | -0.00172242 | 0.00000000 |  
 | caster_front_right_1_link (RevoluteZ) | 326.76781224 | 326.76781224 | 0.00000000 |  
 | caster_front_right_2_link (RevoluteZ) | -0.00172242  | -0.00172242 | 0.00000000 |  
 | gripper_left_left_finger_link (Prismatic) | 0.96888746 | 0.96888319 | 0.00000427 |  
 | gripper_left_right_finger_link (Prismatic) | -0.96066978  | -0.96066551 | 0.00000427 |  
 | gripper_right_left_finger_link (Prismatic) | 1.06607904  | 1.06607951 | 0.00000047 |  
 | gripper_right_right_finger_link (Prismatic) | -1.05786136  | -1.05786183 | 0.00000047 |  
 | head_1_link (RevoluteZ) | -50.00053072  | -50.00053072 | 0.00000000 |  
 | head_2_link (RevoluteZ) | 6.14592839  | 6.14592835 | 0.00000004 |  
 | suspension_left_link (Prismatic) | 0.00000000  | 0.00000000 | 0.00000000 |  
 | suspension_right_link (Prismatic) | 0.00000000  | 0.00000000 | 0.00000000 |  
 | torso_lift_link (Prismatic) | -0.01603243  | -0.01603242 | 0.00000001 |  
 | wheel_left_link (RevoluteZ) | 0.00000000 | 0.00000000 | 0.00000000 |  
 | wheel_right_link (RevoluteZ) | 0.00000000  | 0.00000000 | 0.00000000 |

 #### Notes
  * Some of the observed numerical differences are due to floating-point rounding errors which occur when reading floating-point numbers from text URDF files.
  The loss of precision can cause problems. For example, joint axis vectors can lose mathematical normality, that is  `arb::length(axis) != 1.0`.

  
</details>

The file BSpatialChecks.cpp includes **141** consistency checks, tested on random examples, that verify basic analytical relationships and identities. These checks cover spatial transforms, cross products and inertia operations, ensuring algebraic self-consistency.
 For example, in Lie group theory, for any given transform $X$ and twist $u$, the _Adjoint Identity_
 
         exp(Adjoint(X) * u) == X * exp(u) * X^{-1}  
         
is a fundamental property that links adjoints, spatial transforms, inverses, and the exp mapping.

 The RNEA is an affine mapping from accelerations to torques, while the ABA is the inverse mapping, 
 and so, given some joint  accelerations _qddot_, their composition should satisfy the identity:

         ABA(q, qdot, RNEA(q, qdot, qddot)) ==  qddot  
 
The test example 5 in `arb_demo` (see main.cpp) demonstrates this.


 ## Performance

To measure  performance ARB has been benchmarked against RBDL v3.4.0. 

The  table below shows a comparison of the execution times in milliseconds between ARB and RBDL. Performance was evaluated on the forward (ABA/CRBA) and inverse (RNEA) dynamics algorithms over **100,000 iterations** across **12** URDF models. Timings were averaged over **40** trials.

<details>


<summary>Table: Performance - RBDL versus ARB </summary>

|	Robot	|	Algorithm	|	RBDL	|	Std. Dev.	|	ARB 	|	Std. Dev.	|	Diff(%) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: |
| **ur5 (6)** 	| ABA 	|	99.23	|	1.45	|	93.33	|	0.42	|	**-5.95** | 
|  	| CRBA 	|	53.01	|	0.62	|	54.69	|	0.62	|	3.17 | 
|  	| RNEA 	|	38.85	|	0.46	|	45.08	|	0.44	|	16.04 | 
|  |  |  |  |  |  |  |
| **z1 (6)** 	| ABA 	|	100.09	|	0.72	|	91.96	|	0.64	|	**-8.12** | 
|  	| CRBA 	|	52.62	|	0.53	|	52.67	|	0.36	|	0.10 | 
|  	| RNEA 	|	38.36	|	0.29	|	43.38	|	0.43	|	13.07 | 
|  |  |  |  |  |  |  |
| **kuka_iiwa14 (7)** 	| ABA 	|	116.83	|	0.83	|	109.92	|	0.73	|	**-5.91** | 
|  	| CRBA 	|	66.25	|	0.79	|	66.08	|	0.46	|	**-0.24** | 
|  	| RNEA 	|	44.05	|	0.43	|	51.74	|	0.49	|	17.46 | 
|  |  |  |  |  |  |  |
| **BarrettHand (8)** 	| ABA 	|	112.88	|	0.68	|	103.98	|	0.53	|	**-7.88** | 
|  	| CRBA 	|	48.88	|	0.34	|	57.68	|	0.60	|	18.02 | 
|  	| RNEA 	|	49.49	|	0.41	|	56.99	|	0.45	|	15.15 | 
|  |  |  |  |  |  |  |
| **a1 (12)** 	| ABA 	|	170.76	|	1.62	|	158.58	|	1.41	|	**-7.14** | 
|  	| CRBA 	|	72.94	|	0.57	|	86.06	|	1.26	|	17.99 | 
|  	| RNEA 	|	70.45	|	0.50	|	81.42	|	0.77	|	15.57 | 
|  |  |  |  |  |  |  |
| **aliengo (12)** 	| ABA 	|	176.97	|	1.13	|	160.91	|	1.59	|	**-9.07** | 
|  	| CRBA 	|	76.62	|	0.47	|	88.11	|	1.71	|	14.99 | 
|  	| RNEA 	|	74.87	|	0.90	|	82.77	|	1.11	|	10.55 | 
|  |  |  |  |  |  |  |
| **b1 (12)** 	| ABA 	|	170.40	|	1.39	|	157.99	|	4.01	|	**-7.28** | 
|  	| CRBA 	|	72.80	|	0.51	|	85.08	|	1.77	|	16.88 | 
|  	| RNEA 	|	70.05	|	0.46	|	80.64	|	0.60	|	15.13 | 
|  |  |  |  |  |  |  |
| **go1 (12)** 	| ABA 	|	170.68	|	1.05	|	158.11	|	1.16	|	**-7.37** | 
|  	| CRBA 	|	73.46	|	0.40	|	85.83	|	1.42	|	16.83 | 
|  	| RNEA 	|	70.61	|	0.47	|	81.10	|	0.70	|	14.84 | 
|  |  |  |  |  |  |  |
| **allegro_rh (16)** 	| ABA 	|	246.60	|	1.64	|	214.22	|	5.12	|	**-13.13** | 
|  	| CRBA 	|	112.99	|	0.90	|	115.00	|	3.64	|	1.78 | 
|  	| RNEA 	|	101.72	|	1.20	|	100.98	|	1.08	|	**-0.72** | 
|  |  |  |  |  |  |  |
| **h1 (19)** 	| ABA 	|	308.18	|	1.71	|	276.87	|	2.52	|	**-10.16** | 
|  	| CRBA 	|	152.50	|	1.09	|	158.57	|	2.47	|	3.98 | 
|  	| RNEA 	|	115.50	|	0.82	|	127.95	|	1.46	|	10.78 | 
|  |  |  |  |  |  |  |
| **atlas_v4 (28)** 	| ABA 	|	486.29	|	1.69	|	415.53	|	2.68	|	**-14.55** | 
|  	| CRBA 	|	289.10	|	1.05	|	277.25	|	5.10	|	**-4.10** | 
|  	| RNEA 	|	186.99	|	1.86	|	184.72	|	1.60	|	**-1.22** | 
|  |  |  |  |  |  |  |
| **tiago_dual-test (33)** 	| ABA 	|	519.64	|	5.68	|	472.69	|	5.57	|	**-9.04** | 
|  	| CRBA 	|	305.57	|	5.49	|	301.82	|	12.38	|	**-1.23** | 
|  	| RNEA 	|	207.66	|	3.05	|	219.77	|	3.06	|	5.83 | 
|  |  |  |  |  |  |  |
|  |  |  |  |  |  |  |
|	**Overall** |	All	|	426.99	|	416.62	|	**-2.43**	|



#### Notes
* **Zero Run-Time Allocations:** Tests conducted on pre-allocated data structures. 
* **Compilation Environment:** C++23 clang optimised with flags: `-O3 -DNDEBUG -DGLM_FORCE_INTRINSICS -DGLM_FORCE_DEFAULT_ALIGNED_GENTYPES -march=native`. Autodiff is OFF and BScalar is double.
* **Processor:** 3.3 GHz 12-Core Intel Xeon W.
* **Overall** score is mean of per-robot totals.
</details>

The results show that ARB consistently outperforms RBDL for ABA across all tested degrees of freedom (DoF). This improvement in performance is attributable to the articulated inertia class BABInertia (which RBDL currently lacks). However 
for CRBA and RNEA, ARB  is generally slower. 
Despite ARB's lightweight footprint, when intrinsics (SIMD) is enabled, it achieves results approaching those  of a heavily vectorized (Eigen3) and highly optimised industry standard - RBDL. 
Having established these benchmark timings future development cycles will focus on closing the remaining  performance gap. Specifically, profiling shows that the main critical paths all flow through blocks of linear algebra (glm) code. Suggestions for further algebraic optimisations can be found in Featherstone, Appendix A5.


 ## Build Instructions
 

On a platform that supports CMake you can use the CMakeLists.txt file included in this project. Simply cd to the directory where you have saved this project and enter:

  ``` mkdir build ; cd build ; cmake .. ; make -j6 ```
 
CMake will take care of installing the GLM and autodiff libraries, and building the executable 'arb_demo'. 
If you are not using CMake these libraries can be downloaded directly from github (see links below).

The minimum compiler requirement is now C++23. This is due to the improved constexpr handling in C++23 which improve performance. If you do not use GLM_FORCE_INTRINSICS you can use C++20.
If you remove (some) constexpr definitions, then the code will compile with GLM_FORCE_INTRINSICS under C++20, and 'almost' compile under C++17. GLM and autodiff are both C++17 compliant.  See the source for details on the remaining minor C++17 changes (i.e replace std::format with std::snprintf). 

### Integrating via CMake

You can easily include Articulated Rigid Body (ARB) in your own CMake project without manual installation by using CMake's built-in FetchContent module.
Add the following snippet to your CMakeLists.txt:

```cmake
include(FetchContent)

FetchContent_Declare(
    ArticulatedRigidBody
    GIT_REPOSITORY https://github.com/wbyates777/Articulated-Rigid-Body.git
    GIT_TAG        main
)
FetchContent_MakeAvailable(ArticulatedRigidBody)

# Add your executable or library
add_executable(my_app main.cpp)

# Link against ARB targets as needed
target_link_libraries(my_app PRIVATE URDF Model Collisions Solver Checks)
```

## Documentation

The Doxygen API reference for this library is hosted on GitHub Pages:

👉 **[API Documentation](https://wbyates777.github.io/Articulated-Rigid-Body/)**

or, if you have doxygen installed on your platform, in the directory where you have saved this project, enter:

   ```doxygen Doxyfile```

to generate the HTML documentation locally in ./Docs.


 ## Libraries
 
### Dependencies
   
 GLM       - https://github.com/g-truc/glm
 
 autodiff  - https://github.com/autodiff/autodiff
 
 libccd    - https://github.com/danfis/libccd (embedded locally `CCD`)
 
 openGJK   - https://github.com/MattiaMontanari/openGJK (embedded locally `OpenGJK`)

 TinyXML2  - https://github.com/leethomason/tinyxml2 (embedded locally `URDF`)
 
  ### External 
  
 RBDL      - https://github.com/rbdl/rbdl
 
 RBDyn     - https://github.com/jrl-umi3218/RBDyn
 
 Pinocchio - https://stack-of-tasks.github.io/pinocchio/

 [forward kinematics]: https://en.wikipedia.org/wiki/Forward_kinematics
 [inverse kinematics]: https://en.wikipedia.org/wiki/Inverse_kinematics
 [Separating Axis Theorem]: https://en.wikipedia.org/wiki/Hyperplane_separation_theorem
 [ur5]: https://www.youtube.com/watch?v=35KhfiAmE4o
 [GJK algorithm]: https://en.wikipedia.org/wiki/Gilbert–Johnson–Keerthi_distance_algorithm
 [R. Featherstone]:  https://royfeatherstone.org
 [Robot Operating System]: https://en.wikipedia.org/wiki/Robot_Operating_System
 [Newton-Euler]: https://en.wikipedia.org/wiki/Newton–Euler_equations
 [inertial force]:  https://en.wikipedia.org/wiki/Fictitious_force
 [Automatic Differentiation]: https://en.wikipedia.org/wiki/Automatic_differentiation 
 [chain rule]: https://en.wikipedia.org/wiki/Chain_rule
 [System Identification]:  https://en.wikipedia.org/wiki/System_identification
 [Model Predictive Control]: https://en.wikipedia.org/wiki/Model_predictive_control
 [TinyXML2]: https://github.com/leethomason/tinyxml2
 
## Notes

This project is licensed under the MIT License. 

The codebase is documented using Doxygen-compliant comments.
 

