/*
 * time_utils.c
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

#include "cybsp.h"
#include "time_utils.h"
#include "cyhal.h"

// Timer object used
cyhal_timer_t timer_obj;

void time_utils_start(void)
{
    cyhal_timer_cfg_t timer_cfg = {
        .compare_value = 0,
        .period        = 0xFFFFFFFFUL, // Max period for free-running count
        .direction     = CYHAL_TIMER_DIR_UP,
        .is_compare    = false,
        .is_continuous = true,
        .value         = 0
    };

    cyhal_timer_init(&timer_obj, NC, NULL);
    cyhal_timer_configure(&timer_obj, &timer_cfg);
    cyhal_timer_set_frequency(&timer_obj, CYHAL_TIMER_DEFAULT_FREQ); // 1 MHz -> 1 tick = 1 us

    cyhal_timer_reset(&timer_obj);
    cyhal_timer_start(&timer_obj);
}

void time_utils_reset()
{
	cyhal_timer_reset(&timer_obj);
}

uint32_t time_utils_get_count(void)
{
    return cyhal_timer_read(&timer_obj);
}

float time_utils_get_ms(void)
{
    return cyhal_timer_read(&timer_obj) / 1000.f;
}
