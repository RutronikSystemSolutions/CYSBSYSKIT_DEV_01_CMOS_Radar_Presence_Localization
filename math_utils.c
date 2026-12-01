/*
 * math_utils.c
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

#include "math_utils.h"
#include <stdlib.h> // abs
#include <math.h> // pow
#include <limits.h>

/*
    Helper to convert fixed point signed numbers into float.

        Args:
            x (uint32_t): input fixed number which is of integer datatype
            e (q_exponent_t): number of fractional bits, e.g. Q0.15, e = 15

        Usage example:
 # Q0.31 fixed point to float conversion
            val_float = q0_to_float(np.int32(45456543), 31)

 # Q0.15 fixed point to float conversion
            val_float = q0_to_float(np.int16(65523), 15)
 */

float q0_to_float(int x, q_exponent_t e)
{
    float f;
    int c;
    float sign = 1.0f;

    // Check for INT_MIN to avoid undefined behavior in abs()
    if (x == INT_MIN)
    {
        // Handle INT_MIN as a special case
        c = INT_MAX;
        sign = -1.0f;
    }
    else
    {
        c = abs(x);

        if (x < 0)
        {
            // Convert back from two's complement
            c = x - 1;
            c = ~c;
            sign = -1.0f;
        }
    }

    f = (sign * (float)c) / (float)(pow(2, e));

    return f;
}
