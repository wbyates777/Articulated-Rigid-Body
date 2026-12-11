/*!
 * @defgroup Checks Spatial Checks
 * @brief A set of consistency checks, tested on random examples, that verify basic analytical relationships and identities.
 */

/*! 

         $$$$$$$$$$$$$$$$$$$$$$$$
         $   BSpatialChecks.h   $
         $$$$$$$$$$$$$$$$$$$$$$$$

 @file BSpatialChecks.h
 @ingroup Checks
 date 07/04/2026

 by W.B. Yates
 
 ---
 
 @brief A test framework; a set of consistency checks.
 
*/


#ifndef BSPATIALCHECKS_H
#define BSPATIALCHECKS_H


///  return 0 for success and 1 for failure
int
check( int count = 1, int seed = 123 );


#endif


