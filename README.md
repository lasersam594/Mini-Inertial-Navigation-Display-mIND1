# Mini Inertial Navigation Display (mIND1)
Mini Inertial Navigation Display for the Honeywell GG1320AN Digital Ring Laser Gyro

mIND1 is a compact low cost instrument for testing the Honeywell GG1320AN ring laser gyro including a realistic heading display and readouts of relevant gyro parameters.  However, much of it could be adapted to other inertial navigation sensors like FOG or MEMS devices, or even mechanical gyros, if an interface can be devised to provide accumulated rotation information.  So connecting this to a 42.5 pound HG1075 Honeywell Laseref system is not out of the question. ;-)

mIND1 consists of:

* Modified mLMA1 PCB: This involves fewer than a half dozen cuts and jumpers.  Only the 5 pin J3 header is required for the cable to the GG1320AN.

* Atmega 328 Nano 3.0: This Arduino-compatible board is the brains including capturing the 1 MBaud GG1320AN data and managing the display.  It should have enough horsepower to easily accomodate 3 axes.

* One inch 240x240 pixel IPS LCD display: This is a full color (5,6,5 RGB) back-lit LCD using the ST7789 and GFX libraries.

* Display screen formats: Include options for navigation heading with text or compass graphic; diagnostics for monitoring GG1320AN serial data, documented parameters related to its functioning and health, and dump of all other parameters whose functions are not documented.

* Firmware: Written in C and does the real-time data capture with a software UART, drives the 240x240 color display, and handles the Three Button Interface (TBI), among others.

* Modes: Real-time navigation using GG1320AN and simulation to exercise display screen formats.

* Power: Regulated source of 5 VDC.  This can be a USB port or a separate 5 VDC power supply.  The GG1320AN requires its own source of 15 VDC and 5 VDC.

A complete pocket-size Nav display based on mIND1 could be built into a 1x2x4 inch case (excluding the RLG, though a MEMS-based sensor would perhaps fit). :-)

The document [Mini Inertial Navigation Display 1 (mIND1)] (https://repairfaq.org/sam/mIND1/mIND1.htm) provides a general descriptions of the mIND1 hardware and firmware along with a wiring diagram and schematic, documentation, parts list, construction guidelines, operation, and firmware revision history.

However, before you read any further, I can pretty much guarantee that this is really probably NOT of interest.  Using a GG1320AN - or 3 of them - for bicycle navigation would be rather silly. ;-)
