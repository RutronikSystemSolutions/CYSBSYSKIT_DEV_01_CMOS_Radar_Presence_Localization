/*
 * math_utils.h
 *
 *  Created on: Aug 27, 2026
 *      Author: jorda
 *
 * Rutronik Elektronische Bauelemente GmbH Disclaimer: The evaluation board
 * including the software is for testing purposes only and,
 * because it has limited functions and limited resilience, is not suitable
 * for permanent use under real conditions. If the evaluation board is
 * nevertheless used under real conditions, this is done at one’s responsibility;
 * any liability of Rutronik is insofar excluded
 */

#ifndef MATH_UTILS_H_
#define MATH_UTILS_H_

#include "radar_motion_detection.h" // For definition of q_exponent_t

float q0_to_float(int x, q_exponent_t e);

#endif /* MATH_UTILS_H_ */
