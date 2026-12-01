/*
 * time_utils.h
 *
 *  Author: jorda
 *
 * Rutronik Elektronische Bauelemente GmbH Disclaimer: The evaluation board
 * including the software is for testing purposes only and,
 * because it has limited functions and limited resilience, is not suitable
 * for permanent use under real conditions. If the evaluation board is
 * nevertheless used under real conditions, this is done at one’s responsibility;
 * any liability of Rutronik is insofar excluded
 */

#ifndef TIME_UTILS_H_
#define TIME_UTILS_H_

#include <stdint.h>

void time_utils_start(void);
void time_utils_reset();
uint32_t time_utils_get_count(void);
float time_utils_get_ms(void);



#endif /* TIME_UTILS_H_ */
