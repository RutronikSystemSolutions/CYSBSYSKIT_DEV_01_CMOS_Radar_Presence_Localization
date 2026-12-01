/*
 * main.c
 *
 * Description: Demonstrate how to use the BGT60CUTR13AIP radar sensor to detect motion and presence of objects.
 *
 *
 * Related Document: See README.md
 *
 ********************************************************************************
 * Copyright (c) (2016-2022), Cypress Semiconductor Corporation (an Infineon company) or
 * an affiliate of Cypress Semiconductor Corporation.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * Rutronik Elektronische Bauelemente GmbH Disclaimer: The evaluation board
 * including the software is for testing purposes only and,
 * because it has limited functions and limited resilience, is not suitable
 * for permanent use under real conditions. If the evaluation board is
 * nevertheless used under real conditions, this is done at one’s responsibility;
 * any liability of Rutronik is insofar excluded
 *******************************************************************************/

#include "cyhal.h"
#include "cy_retarget_io.h"
#include <stdbool.h>
#include <stdlib.h>
#include "resource_map.h"

#define ISR_TYPE_ULP	1
#define ISR_TYPE_RD		2

#ifdef RFFT_CONFIGURATION
// This configuration forward the content of the ULP range FFT to the FIFO
#include "radar_config/enhanced_detection_rfft.h"
#elif defined(CFFT_CONFIGURATION)
// This configuration forward the content of the RD Doppler FFT to the FIFO
#include "radar_config/enhanced_detection_cfft.h"
#elif defined(MD_CONFIGURATION)
// This configuration does not use the FIFO
#include "radar_config/enhanced_detection_md.h"
#else
#error "Wrong configuration"
#endif

#include "xensiv_bgt60cutrxx_mtb.h"
#include "xensiv_bgt60cutrxx_regs.h"
#include "radar_motion_detection.h" // Needed for BGT60CUTR13_MD_TARGET_REGISTERS and BGT60CUTR13_PROCESSED_MD_TARGET_MAX
#include "radar_fifo_read.h"
#include "crc.h"
#include "math_utils.h"
#include "time_utils.h"

/** baud rate for the UART communication
 * The baudrate must be high enough to transmit the data before the next interrupt occurs.
 */
#define UART_BAUDRATE 2000000

/** Default SPI speed for the XENSIV BGT60CUTRxx sensor, which is used during startup */
#define SPI_FREQUENCY               (18750000UL) // 18.75MHz

// Communication protocol
#define START_COMMAND	0x42
#define STOP_COMMAND	0x63

static void xensiv_bgt60cutrxx_irq_handler(void* callback_arg, cyhal_gpio_event_t event);
static int32_t xensiv_bgt60cutrxx_board_init(void);
static int32_t initialize_board_leds(void);

/** Radar sensor object */
static xensiv_bgt60cutrxx_mtb_t sensor;

/** Helper variable used by IRQ handler to indicate data events to main loop */
static volatile bool radar_event_irq = false;

/** Platform interface configuration */
static xensiv_bgt60cutrxx_mtb_iface_config_t mcu_iface_config =
{
    .selpin       = PIN_XENSIV_BGT60CUTRXX_SPI_CSN,
    .rstpin       = PIN_XENSIV_BGT60CUTRXX_RSTN,
    .irqpin       = PIN_XENSIV_BGT60CUTRXX_IRQ,
    .irq_priority = CYHAL_ISR_PRIORITY_DEFAULT,
    .spi_mosi     = CYBSP_SPI_MOSI,
    .spi_miso     = CYBSP_SPI_MISO,
    .spi_clk      = CYBSP_SPI_CLK,
    .spi_speed_hz = SPI_FREQUENCY,
};

/**
 * @brief Interrupt handler for the XENSIV BGT60CUTRxx radar sensor.
 *
 * This function is called when a radar interrupt occurs. It sets the radar_event_irq
 * flag to signal the main loop that radar data is ready for processing.
 *
 * @param[in] callback_arg User-defined callback argument (unused).
 * @param[in] event GPIO event that triggered the interrupt.
 */
static void xensiv_bgt60cutrxx_irq_handler(void* callback_arg, cyhal_gpio_event_t event)
{
    (void)callback_arg;
    (void)event;

    // toggle GPIO
    cyhal_gpio_toggle(SHIELD_XENSIV_RADAR_LED_GREEN);

    // flag to indicate radar event
    radar_event_irq = true;
}


/** Helper function to initialize board specific settings */
static int32_t xensiv_bgt60cutrxx_board_init(void)
{
    cy_rslt_t result = CY_RSLT_SUCCESS;

    /* Enable LDO */
    result |= cyhal_gpio_init(PIN_XENSIV_BGT60CUTRXX_LDO_EN, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, 1);

    /* Set specific pins to disable BGT60CUTRxx bootloader */
    result |= cyhal_gpio_init(PIN_XENSIV_BGT60CUTRXX_DIO2, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, 1);
    result |= cyhal_gpio_init(PIN_XENSIV_BGT60CUTRXX_DIO3, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, 1);

    /* Set level shifter direction */
    result |= cyhal_gpio_init(SHIELD_XENSIV_DIR4_EN, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, 1);

    if (result != CY_RSLT_SUCCESS)
    {
        return -1;
    }

    return XENSIV_BGT60CUTRXX_STATUS_OK;
}


/** Helper function to initialize board LEDs */
static int32_t initialize_board_leds(void)
{
    cy_rslt_t result = CY_RSLT_SUCCESS;

    result |= cyhal_gpio_init(CYBSP_USER_LED, CYHAL_GPIO_DIR_OUTPUT,
                              CYHAL_GPIO_DRIVE_STRONG, CYBSP_LED_STATE_OFF);
    result |= cyhal_gpio_init(SHIELD_XENSIV_RADAR_LED_RED, CYHAL_GPIO_DIR_OUTPUT,
                              CYHAL_GPIO_DRIVE_STRONG, SHIELD_XENSIV_RADAR_LED_RED_OFF);
    result |= cyhal_gpio_init(SHIELD_XENSIV_RADAR_LED_GREEN, CYHAL_GPIO_DIR_OUTPUT,
                              CYHAL_GPIO_DRIVE_STRONG, SHIELD_XENSIV_RADAR_LED_GREEN_OFF);

    if (result != CY_RSLT_SUCCESS)
    {
        return -1;
    }

    return XENSIV_BGT60CUTRXX_STATUS_OK;
}

/**
 * @brief Main application entry point for radar motion detection code example.
 *
 * This function performs the following operations:
 * - Initializes the device, board peripherals, and UART for debug output
 * - Configures GPIO pins and SPI interface for the XENSIV BGT60CUTRxx radar sensor
 * - Sets up the radar sensor with interrupt-driven data acquisition
 * - Initializes motion detection with range-doppler and ultra-low-power sequences
 * - Enters an infinite loop processing radar interrupts, detecting motion

 *
 * @return int This function never returns under normal operation due to infinite loop.
 */
int main(void)
{
    cy_rslt_t result;

    // Initialize MCU and board peripherals
    result = cybsp_init();
    result |= initialize_board_leds();
    if (result != CY_RSLT_SUCCESS)
    {
        // MCU and board init failed. Stop program execution
        CY_ASSERT(0);
        return 1;
    }

    // Enable global interrupts
    __enable_irq();

    // Initialize UART port used for logging
    // Baud rate set to 2MBps (to transfer radar data)
    result = cy_retarget_io_init_fc(CYBSP_DEBUG_UART_TX, CYBSP_DEBUG_UART_RX, NC, NC, UART_BAUDRATE);
    if (result != CY_RSLT_SUCCESS)
    {
        // retarget-io init failed. Stop program execution
        CY_ASSERT(0);
        return 1;
    }

    // wait until UART is ready
    cyhal_system_delay_ms(5000);
    printf("\r\n------------------------- \r\n");
    printf("Rutronik BGT60CUTR13AIP Presence Detection Localization example.\r\n");
	printf("This software example initializes the BGT60CUTR13AIP and streams the data over the UART interface.\r\n");

    result = xensiv_bgt60cutrxx_board_init();
    result |= xensiv_bgt60cutrxx_platform_open(&sensor.iface, &mcu_iface_config);
    if (XENSIV_BGT60CUTRXX_STATUS_OK != result)
    {
    	printf("Error initializing platform interfaces\r\n");
        CY_ASSERT(0);
        return 1;
    }

    // Radar sensor initialization
    xensiv_bgt60cutrxx_power_mode_t power_mode = DEEP_SLEEP_MODE;
    bool deep_sleep_after_calibration = false;
    result = xensiv_bgt60cutrxx_platform_init(&sensor, &mcu_iface_config, register_list,
    		ARRAY_SIZE(register_list), power_mode, deep_sleep_after_calibration);
    if (XENSIV_BGT60CUTRXX_STATUS_OK != result)
    {
    	printf("Error initializing radar sensor\r\n");
        CY_ASSERT(0);
        return 1;
    }

    // Interrupt initialization
    // An interrupt will be generated after each frame (containing MTI or RFFT)
    // interrupt can also be there to specify that a presence has been detected
    result = xensiv_bgt60cutrxx_platform_irq_init(&sensor, &mcu_iface_config,
    		&xensiv_bgt60cutrxx_irq_handler, NULL);
    if (XENSIV_BGT60CUTRXX_STATUS_OK != result)
    {
    	printf("Error initializing radar IRQ handler\r\n");
        CY_ASSERT(0);
        return 1;
    }

    // Clear interrupt to start measurement
	uint32_t irq_status = 0;
    xensiv_bgt60cutrxx_get_irq_status(&sensor.dev, &irq_status);
    xensiv_bgt60cutrxx_set_irq_clear(&sensor.dev, BGT60CUTR13B_IR_CLEAR_FOR_STARTUP_MSK);

	// See page 112/157 of BGT60CUTR13AIP_User_Guide_v0.2.0.pdf
	// The width of the forwarded data is always 32-bit. The 24-bit of the processed data in the RX_BUFFER is
	// extended by a zero padded byte on LSB or MSB side, selected by SPI_CTRL.MSB_ALIGN_EN.
	// FIFO_THRESHOLD + 1: because ISR generated when > to FIFO_THRESHOLD (so equal FIFO_THRESHOLD + 1)
	int32_t fifo_content_s32[(FIFO_THRESHOLD + 1)] = {0};

#ifdef SEND_FIFO_SIGNALS
#ifdef RFFT_CONFIGURATION
	size_t comm_buffer_size = sizeof(uint8_t)				// 0x55
			+ (sizeof(int32_t) * (FIFO_THRESHOLD + 1))		// Data
			+ sizeof(uint8_t);								// CRC
#elif defined(CFFT_CONFIGURATION)
	// Only send 1 antenna!
	size_t cfft_antenna_size = sizeof(int32_t)
			* 2	// Complex number (real,imag) per sample
			* (RD_SAMPLES_PER_CHIRP / 2) * RD_NUMBER_OF_CHIRPS;

	// We want only the Doppler FFT (or CFFT) of one antenna
	size_t comm_buffer_size = sizeof(uint8_t)				// 0x55
			+ cfft_antenna_size		// Data
			+ sizeof(uint8_t);								// CRC
#endif
#elif MD_CONFIGURATION
	size_t comm_buffer_size = sizeof(uint8_t)				// 0x55
			+ sizeof(uint32_t)								// Timestamp in ms
			+ sizeof(uint8_t)								// Type: 1: ULP / 2: RD
			+ sizeof(uint8_t)								// Range bin
			+ sizeof(uint8_t)								// Velocity bin
			+ sizeof(float)									// Magnitude
			+ sizeof(float)									// Azimuth
			+ sizeof(float)									// Elevation
			+ sizeof(uint8_t);								// CRC
#endif

	const int _RX_BUFFER_MAX_SIZE_BYTES = 0x6000; // As defined inside xensiv_bgt60cutrxx.c
	uint32_t * rx_buffer_content = malloc(_RX_BUFFER_MAX_SIZE_BYTES);
	if (rx_buffer_content == NULL)
	{
		printf("Error allocating memory rx_buffer_content.\r\n");
		CY_ASSERT(0);
		return 1;
	}

	uint8_t * comm_buffer = malloc(comm_buffer_size);
	if (comm_buffer == NULL)
	{
    	printf("Error allocating memory comm_buffer.\r\n");
        CY_ASSERT(0);
        return 1;
	}
	
	printf("Radar initialized.\r\nSequence started automatically.\r\nSend start command to start the streaming.\r\n");

	// Switch enabling to stream data or not (synchronisation of the communication)
	uint8_t send_data = 0;

	time_utils_start();

    while (true)
    {
    	// Check if a command is available in buffer
		if (cyhal_uart_readable(&cy_retarget_io_uart_obj) > 0)
		{
			// Attempt non-blocking read (timeout = 0)
			uint8_t byte = 0;
			cy_rslt_t result = cyhal_uart_getc(&cy_retarget_io_uart_obj, &byte, 0);
			if (result != CY_RSLT_SUCCESS)
			{
				// No data available or error
				break;
			}

			// Send data or not
			if (byte == STOP_COMMAND)
			{
				send_data = 0;
			}
			else if (byte == START_COMMAND)
			{
				send_data = 1;
			}
		}

        if (radar_event_irq)
        {
            //clear internal interrupt flag
            radar_event_irq = false;

			// Deep-sleep -> wake-up
			result = xensiv_bgt60cutrxx_wakeup(&sensor.dev);
	        if (result != XENSIV_BGT60CUTRXX_STATUS_OK)
	        {
	            printf("Cannot wake-up radar\r\n");
	            break;
	        }

			// Get status to verify fifo interrupt
			if (xensiv_bgt60cutrxx_get_irq_status(&sensor.dev, &irq_status) != XENSIV_BGT60CUTRXX_STATUS_OK)
			{
				printf("Cannot get IRQ status\r\n");
	            break;
			}

			if (irq_status & BGT60CUTR13B_IR_STAT_FIFO_TH_MSK)
			{
				// Read FIFO content
				if (xensiv_bgt60cutrxx_get_fifo(&(sensor.dev), (fifo_entry_t*)fifo_content_s32, (FIFO_THRESHOLD + 1)) != XENSIV_BGT60CUTRXX_STATUS_OK)
				{
					printf("Cannot get FIFO\r\n");
		            break;
				}

				// If communication link requires it, forward the data
				if (send_data)
				{
#ifdef SEND_FIFO_SIGNALS
					comm_buffer[0] = 0x55;
#ifdef RFFT_CONFIGURATION
					memcpy(&comm_buffer[1], fifo_content_s32, (FIFO_THRESHOLD + 1) * sizeof(int32_t));
#elif defined(CFFT_CONFIGURATION)
					memcpy(&comm_buffer[1], fifo_content_s32, cfft_antenna_size);
#endif
					// CRC
					comm_buffer[comm_buffer_size - 1] = crc_compute(comm_buffer, comm_buffer_size - 1);

					// Send
					size_t to_send = comm_buffer_size;
					int offset = 0;
					for(;;)
					{
						size_t chunk_size = to_send;
						cyhal_uart_write(&cy_retarget_io_uart_obj, &comm_buffer[offset], &chunk_size);
						to_send -= chunk_size;
						offset += chunk_size;
						if (to_send == 0) break;
					}
#endif
				}

			
				// Format if you want to deal with the data manually
				// Data are not interleaved (i.e first all data of antenna 1, then antenna 2, ...
				// According to page 114/157 of BGT60CUTR13AIP_User_Guide_v0.2.0.pdf
				// MTI data are sorted in bit-reverse ordering: 0, 1, 64, 65, 32, 33, ...
				// For RFFT: format is Real / Imag pairs
				// In case 64 samples per chirp -> 32 complex numbers will be available
			}
			
			if (irq_status & BGT60CUTR13B_IR_STAT_SEQ1_DONE_MSK) {}

			if (irq_status & BGT60CUTR13B_IR_STAT_SEQ2_DONE_MSK) {}


			if ((irq_status & BGT60CUTR13B_IR_STAT_ULP_EVENT_MSK)
					&& (irq_status & BGT60CUTR13B_IR_STAT_RD_EVENT_MSK))
			{
				printf("Both ISR - should not happen....\r\n");
				for(;;){}
			}

			if ((irq_status & BGT60CUTR13B_IR_STAT_ULP_EVENT_MSK)
					|| (irq_status & BGT60CUTR13B_IR_STAT_RD_EVENT_MSK))
			{
				cyhal_gpio_toggle(SHIELD_XENSIV_RADAR_LED_RED);

#ifdef MD_CONFIGURATION
				uint8_t isr_type = 0;
				if (irq_status & BGT60CUTR13B_IR_STAT_ULP_EVENT_MSK)	isr_type = ISR_TYPE_ULP;
				if (irq_status & BGT60CUTR13B_IR_STAT_RD_EVENT_MSK)		isr_type = ISR_TYPE_RD;

				uint32_t md_target_reg_content[BGT60CUTR13_MD_TARGET_REGISTERS] = {0};
				result = xensiv_bgt60cutrxx_get_md_targets(&sensor.dev, md_target_reg_content,
												BGT60CUTR13_MD_TARGET_REGISTERS);
				if (result != XENSIV_BGT60CUTRXX_STATUS_OK)
				{
					printf("Cannot read motion detection detected targets\r\n");
					break;
				}

				uint32_t timestamp_ms = (uint32_t) time_utils_get_ms();

				// Format of md_target_reg_content:
				// uint32_t magnitude;
				// uint32_t location;
				// uint32_t angle;
				// uint32_t empty;
				for(int i = 0; i < BGT60CUTR13_PROCESSED_MD_TARGET_MAX; ++i)
				{
					int start_index = i * 4;
					int mag_index = start_index;
					int location_index = start_index + 1;
					int angle_index = start_index + 2;

					uint8_t rx_antenna_index =
							(md_target_reg_content[location_index] & BGT60CUTR13B_MD_TARGET0_LOC_RX_msk)
							>> BGT60CUTR13B_MD_TARGET0_LOC_RX_pos;
					if (rx_antenna_index != 0)
					{
						uint8_t range_bin = (md_target_reg_content[location_index] & BGT60CUTR13B_MD_TARGET0_LOC_RBIN_msk);
						uint8_t velocity_bin = (md_target_reg_content[location_index] & BGT60CUTR13B_MD_TARGET0_LOC_DBIN_msk) >>
			                       BGT60CUTR13B_MD_TARGET0_LOC_DBIN_pos;

						int16_t azimuth_raw = (md_target_reg_content[angle_index] & BGT60CUTR13B_MD_TARGET0_ANGLE_E_PLANE_msk) >>
											  BGT60CUTR13B_MD_TARGET0_ANGLE_E_PLANE_pos;
						float azimuth_deg = q0_to_float(azimuth_raw, Q15) * 360;

						float magnitude = q0_to_float(md_target_reg_content[mag_index], 23);

						int16_t elevation_raw = (md_target_reg_content[angle_index] & BGT60CUTR13B_MD_TARGET0_ANGLE_H_PLANE_msk);
						float elevation_deg = q0_to_float(elevation_raw, Q15) * 360;

						if (send_data)
						{
							comm_buffer[0] = 0x55;
							memcpy(&comm_buffer[1], (uint8_t*)&timestamp_ms, sizeof(uint32_t));
							comm_buffer[5] = isr_type;
							comm_buffer[6] = range_bin;
							comm_buffer[7] = velocity_bin;
							memcpy(&comm_buffer[8], (uint8_t*)&magnitude, sizeof(float));
							memcpy(&comm_buffer[12], (uint8_t*)&azimuth_deg, sizeof(float));
							memcpy(&comm_buffer[16], (uint8_t*)&elevation_deg, sizeof(float));
							// CRC
							comm_buffer[comm_buffer_size - 1] = crc_compute(comm_buffer, comm_buffer_size - 1);

							// Send
							size_t to_send = comm_buffer_size;
							int offset = 0;
							for(;;)
							{
								size_t chunk_size = to_send;
								cyhal_uart_write(&cy_retarget_io_uart_obj, &comm_buffer[offset], &chunk_size);
								to_send -= chunk_size;
								offset += chunk_size;
								if (to_send == 0) break;
							}
						}
					}
				}
#endif
			}


			// Clear all IRQs
			result = xensiv_bgt60cutrxx_set_irq_clear(&sensor.dev, BGT60CUTR13B_IR_CLEAR_ALL);
	        if (result != XENSIV_BGT60CUTRXX_STATUS_OK)
	        {
	            printf("Cannot clear IRQ\r\n");
	            break;
	        }

			// Put device to sleep again
			result = xensiv_bgt60cutrxx_set_xosc(&sensor.dev, XENSIV_BGT60CUTRXX_XOSC_POWER_DOWN);
	        if (result != XENSIV_BGT60CUTRXX_STATUS_OK)
	        {
	            printf("Cannot power-down radar\r\n");
	            break;
	        }
        }
    }
}


/* [] END OF FILE */
