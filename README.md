# KIT_CSK_BGT60CUTR13 - BGT60CUTR13AIP Presence and Localization

This project is intended to help you to start and understand the processing block (motion detection) of the BGT60CUTR13AIP.

The project enables to collect data at multiple stage of the signal processing chain, to understand how the motion detection block works internally.

It also enables to display in a live chart, the computed coordinates of a motion (ULP mode and RD mode)

The project uses both ULP and RD mode.

## How to mount the sensor

To get the best performances when computing the coordinates, use following orientation for the sensor (The "E" plane arrow should be horizontal).

<img src="images/board_orientation.png" />

## Sequences and timings

<img src="images/configuration_timers.png" />

Remark: for ULP, MTI is computed on the sequences of the same frame.

## ULP mode configuration

<img src="images/ulp_configuration.png" />


## RD mode configuration

<img src="images/rd_configuration.png"/>


## Requirements

- [ModusToolbox&trade;](https://www.infineon.com/modustoolbox) v3.8 or later (tested with v3.8)
- Board support package (BSP) minimum required version: 1.0.0
- Programming language C
- [KIT_CSK_BGT60CUTR13](https://www.rutronik24.com/product/infineon/kitcskbgt60cutr13tobo1/32992200.html)

<img src="images/dev_kit.png" style="zoom:50%;" />

## Supported kits (make variable 'TARGET')

- [APP_CYSBSYSKIT-DEV-01](https://www.rutronik24.com/product/infineon/kitcskbgt60cutr13tobo1/32992200.html)

## Supported toolchains (make variable 'TOOLCHAIN')

- GNU Arm&reg; Embedded Compiler v11.3.1 (`GCC_ARM`) - Default value of `TOOLCHAIN`

## Hardware setup

This project uses the board's default configuration.

## Operation

1. Import the project into Modus Toolbox, and build it.

<img src="images/project_creator_bsp.png" style="zoom:50%;" />

<img src="images/project_creator_import.png" style="zoom:50%;" />

2. Connect the board to your PC using the provided USB cable through the KitProg3 USB connector.

3. After programming, the application starts automatically

4. Confirm that the green LED is flashing.

5. Open a terminal program and select the KitProg3 COM port. Set the serial port parameters to 8N1 and 2000000 baud

6. You should see something like the screenshot below:

<img src="images/terminal_output.png" style="zoom:50%;" />

7. You can use the Python scripts available in the python_scripts directory to visualize the data:


Small pseudo static motion            |  Someone moving
:-------------------------:|:-------------------------:
<img src="images/python_md_mode_ulp.png" />  |  <img src="images/python_md_mode_ulp_rd.png" />

- Violet points: ULP detections, i.e. someone breathing
- Yellow points: RD detections, i.e. macro motions, someone walking


## Visualization of the processing steps

Edit the Makefile to get access to following steps:
- debug-rfft (Result of the ULP Range FFT) -> Use continuous_rfft.py
- debug-cfft (Result of the Doppler FFT) -> Use continuous_cfft.py
- debug-md (Coordinates computed by the motion detection block) -> Use continuous_md.py

<img src="images/makefile_configuration.png" />

### Example for RFFT:
Someone breathing at around 2 meters of the sensor.
<img src="images/rfft_someone_breathing.png" />

No presence in the room.
<img src="images/rfft_no_presence.png" />

### Example for CFFT:
No motion:
<img src="images/python_cfft_no_motion.png" />

Someone moving:
<img src="images/python_cfft_motion.png" />


## Legal Disclaimer

The evaluation board including the software is for testing purposes only and, because it has limited functions and limited resilience, is not suitable for permanent use under real conditions. If the evaluation board is nevertheless used under real conditions, this is done at one’s responsibility; any liability of Rutronik is insofar excluded. 

<img src="images/rutronik.png" style="zoom:50%;" />