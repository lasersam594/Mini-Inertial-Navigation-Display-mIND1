/*****************************************************************************************************************/
/*   Mini Inertial Navigation Display (mIND) Firmware using Atmega 328 Nano 3.0 and minimal external hardware.   */
/*     Copyright (c) 1994-2026 by Samuel M. Goldwasser / Sam's Laser FAQ at https://www.repairfaq.org/sam/       */
/*  This code may be used for non-commerical purposes as long as the above notice is included in its entirety.   */
/*                 Please see https://repairfaq.org/sam/mIND1/mIND1.htm for more information.                    */
/*****************************************************************************************************************/

// ============================================================================
// Firmware reversion history
// ============================================================================

// V0.00 First version.  The only difference from mLMA1 is the banner text and stipping of code. ;-)
// V0.02 Updated pin assignments.
// V0.03 Formatted welcome screen and GG1320AN Yaw (Z Axis) display screen.
// V0.04 ChatGPT cleanup. ;-)
// V0.05 Changed name.
// V0.06 More fine tuning of display format.
// V0.07 Place holder.
// V0.08 Scope display working with simulated data.
// V0.09 Some cleanup and more cleanup.
// V0.10 Added selection for Yaw (Nav) and Sim axes.
// V0.11 Cleanup.
// V0.12 First live version with GG1320AN!
// V1.00 First released version.
// V1.01 Separate Sim and Yaw navigation data.
// V1.02 Minor reset BT3 fixes.
// V1.03 Use explicit Gyro Sample Requets instead of the 555.
// V1.04 Format Data screen.
// V1.05 Cleanup.
// V1.06 Added adjustable sample rate and exponential moving average (EMA) filter.
// V1.07 Added dynamic button labels. 
// V1.08 Implement Status screen.
// V1.09 Added Earth rotation compoensation option to BT3 reset function.
// V1.10 Interrupt-driven sampling to eliminate LCD update delays.
// V1.11 Live Status screen implemented.
// V1.12 Minor Status display refinements and dynamic simulated Up Time and Run Time.
// V1.14 Add Nav 2 display with Crackerjack&trade; compass needle. ;-)
// V1.15 Added diagnostic dump option via USB serial of GG1320AN tag values.
// V1.16 Added Dump screen for values whose functions we have taken guesses.
// V1.17 Skipped / unchanged.
// V1.18 ChatGPT housekeeping cleanup and minor teaks with some comments added. ;-)

// ============================================================================
// Firmware version and compile-time options
// ============================================================================

#define FirmwareVersion 1.18

#define DARK // Reserved theme selector; display colors are mostly explicit.

// #define TAG_DEBUG                 // Enable USB monitor of GG1320AN diagnostic values
#define TAG_DEBUG_KNOWN_ONLY      // Dump documented and tentatively identified tags only.
#define TAG_DEBUG_NO_LCD          // Disable LCD refresh during USB tag monitoring.

// #define Eight_Color // Enable 8 color theme for brain dead LCDs. :)

// #define COMPATIBILITY_MODE       // May improve performance if not on Atmega 328
// #define CS_ALWAYS_LOW

// ============================================================================
// Display color definitions
// ============================================================================

// Custom colors     RRRRRGGGGGGBBBBB
#define RUBY       0b1110000010001100
#define EMERALD    0b0100011100010000
#define TOPAZ      0b1000011011111111
#define ORANGE     0b1111110011100000
#define DARKRUBY   0b0111000001000110
#define BROWN      0b0110001100000000
#define LIGHTBROWN 0b1101100110100000
#define DARKWHITE  0b1100011000011000
#define GRAY       0b1010010100010100
#define MIDGRAY    0b0110001100001100
#define DARKGRAY   0b0010000100000100
#define DARKRED    0b1101000000000000
#define DARKGREEN  0b0000011000001000
#define LIGHTGREEN 0b0110011110010011
#define DARKBLUE   0b0000000000011000
#define DARKYELLOW 0b1100011000000000
#define DARKCYAN   0b0000011110011011
#define PINK       0b1111110010111001
#define LIGHTBLUE  0b1100011000011111

// Default palette: retained for reference; individual screens also use explicit colors.
#define BG_Color             BLACK
#define FG_Color             WHITE
#define Documentation_Color  YELLOW
#define Banner_Color         BLUE
#define Border_Color         LIGHTBROWN
#define Axis_Color           WHITE
#define Heading_Color        YELLOW
#define Ruler_Color          CYAN
#define Pointer_Color        YELLOW
#define Yaw_Rate_Color       RED
#define Total_Rotation_Color GREEN
#define Elapsed_Color        BLUE
#define Data_Color           YELLOW
#define Gyro_OK_Color        GREEN
#define Gyro_Fault_Color     RED
#define Version_Color        MAGENTA

// ============================================================================
// Libraries
// ============================================================================

#include <Arduino.h>
#include "src/PDQ_GFX.h"             // Core graphics library by Adafruit
#include "src/Arduino_ST7789_Fast.h" // Hardware-specific library for ST7789
#include <SPI.h>
#include <EEPROM.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

// ============================================================================
// Hardware pin assignments - Arduino Nano ATmega328P
// ============================================================================

// D0/D1 are reserved for USB serial. The live gyro uses the Z (Yaw) channel.
// SPI pins for LCD
#define TFT_DC    9   // D9: DC for LCD
#define TFT_MOSI  11  // D11: SDA for LCD
#define TFT_SCLK  13  // D13 (also Nano LED): SCL for LCD
#define TFT_RST   19  // D19: RES for LCD

// Buttons and gyro data/OK inputs have pullups. Sample Request pins are outputs.
#define BT1 2                         // D2 (SW1,BT1): Function_Select0
#define BT2 3                         // D3 (SW2,BT2): Function_Select1
#define BT3 4                         // D4 (SW3,BT3): Function_Select2
#define Gyro_Roll_Data 5              // D5 Data input from X gyro
#define Gyro_Pitch_Data 6             // D6 Data input from Y gyro
#define Gyro_Yaw_Data 7               // D7 Data input from Z gyro
#define Gyro_Roll_OK 8                // D8 Valid data from X gyro
#define Spare1 10                     // D10 (Reserved SPI)
#define Gyro_Pitch_OK 12              // D12 Valid data from Y gyro
#define Gyro_Roll_Sample_Request 14   // D14 (A0) X gyro sample request
#define Gyro_Pitch_Sample_Request 15  // D15 (A1) Y gyro sample request
#define Gyro_Yaw_Sample_Request 16    // D16 (A2) Z gyro sample request
#define Gyro_Yaw_OK 17                // D17 Valid data from Z gyro
#define Ready_LED 18                  // D18 Ready LED (all axes)

// AVR port masks for the timing-critical Yaw interface: PD7 Data, PC2 Request, PC3 OK.
#define GYRO_DATA_MASK    0x80
#define GYRO_SAMPLE_MASK  0x04
#define GYRO_OK_MASK      0x08

// ============================================================================
// Operating parameters and display configuration
// ============================================================================

// Acquisition rate (Timer1), degrees per count and exponential filter coefficient.
#define GYRO_DEGREES_PER_COUNT (360.0 / 1164352.0)

#define GYRO_SAMPLE_RATE  200
#define GYRO_AVERAGE_ALPHA 0.125
#define GYRO_SAMPLE_INTERVAL (1000000UL / GYRO_SAMPLE_RATE)
#define DISPLAY_INTERVAL 100  // LCD refresh interval in ms

// Screen IDs: BT2 cycles the first four, BT3 enters/leaves Dump.
#define NAV_MODE     0
#define NAV2_MODE    1
#define SCOPE_MODE   2
#define STATUS_MODE  3
#define DUMP_MODE    4  // Accessed from Status with BT3 only.

#define SIM_AXIS    0
#define ROLL_AXIS   1
#define PITCH_AXIS  2
#define YAW_AXIS    3
#define ALL_AXIS    4

// Compass geometry and palette.
#define NAV2_CX             120
#define NAV2_CY             115
#define NAV2_RADIUS          62
#define NAV2_NEEDLE_LENGTH   52
#define NAV2_NEEDLE_WIDTH     3  // Half width
#define NAV2_HUB_RADIUS       4

#define NAV2_DIAL_COLOR     CYAN
#define NAV2_FORWARD_COLOR  RED
#define NAV2_REVERSE_COLOR  WHITE
#define NAV2_HUB_COLOR      GRAY

// Scope definitions

#define SCOPE_BIT_WIDTH     11
#define SCOPE_TRACE_HEIGHT  18

#define SCOPE_BINARY_COLOR  YELLOW
#define SCOPE_FRAME_COLOR   RED
#define SCOPE_HEX_COLOR     YELLOW
#define SCOPE_LABEL_COLOR   GREEN
#define SCOPE_TRACE_COLOR   MAGENTA

// Calibration timing in ms: hold time, stationary measurement, flash and timeout.
#define CAL_HOLD_TIME       1000UL
#define CAL_TIME            1000UL
#define CAL_FLASH_TIME       200UL
#define CAL_DATA_TIMEOUT 500UL

#define CAL_UNCORRECTED_COLOR  ORANGE
#define CAL_IN_PROGRESS_COLOR  ORANGE
#define CAL_COMPLETE_COLOR     GREEN
#define CAL_FAULT_COLOR        RED

#define CAL_OFF        0
#define CAL_WAIT       1
#define CAL_MEASURING  2
#define CAL_ACTIVE     3

// Simulation scale: deliberately different from the real gyro.
#define SIMULATED_COUNTS_PER_DEGREE  10.0

// Documented diagnostic value indices.
#define DIAG_TEMP     0
#define DIAG_DITHER   1
#define DIAG_SERIAL   2
#define DIAG_UPTIME   3
#define DIAG_RUNTIME  4

// Additional diagnostic tags for the Dump screen (all two-byte values).
// These are tentative interpretations, not documented engineering units.
// Order: 04, 05, 06, 07, 08, 0A, 0D, 2F, 47, 51, 52.
#define DUMP_FIELD_BASE   5
#define DUMP_FIELD_COUNT 11

// Diagnostic buffer
#define TAG_BUFFER_SIZE 32        // do NOT touch

// ============================================================================
// Timing-critical AVR receiver macros
// ============================================================================

// At 16 MHz each serial bit is 16 clock cycles (1 us).
// SAMPLE_BIT uses 3 cycles, BIT_DELAY adds 13 NOPs. Do not alter the spacing.
#define SAMPLE_BIT(Reg, Bit)       \
  "in r18, %[Port]       \n\t"     \
  "bst r18, 7            \n\t"     \
  "bld " #Reg ", " #Bit "\n\t"

#define BIT_DELAY                  \
  ".rept 13              \n\t"     \
  "nop                   \n\t"     \
  ".endr                 \n\t"

// ============================================================================
// Data structures
// ============================================================================

// Separate navigation records for the live and simulated channels.
typedef struct {

  float Heading;
  float Total_Rotation;
  float Previous_Rotation;
  float Rate;

  unsigned long Start_Time;
  unsigned long Previous_Time;
  unsigned long Elapsed_Time;

} NAV_DATA;

// Published diagnostic values, freshness timestamp, validity bits and status byte.
typedef struct {
  uint32_t Value[5];
  uint32_t Last_Packet_Time;
  uint8_t Valid;
  uint8_t Status_Byte;
  uint8_t Seen;
} GYRO_DIAGNOSTICS;

#ifdef TAG_DEBUG
// One record per received diagnostic byte.
typedef struct {
  uint32_t Time;
  uint8_t ID;
  uint8_t Index;
  uint8_t Data;
} TAG_RECORD;
#endif

// ============================================================================
// Global state
// ============================================================================

// Declaration for 240x240 TFT LCD
Arduino_ST7789 tft = Arduino_ST7789(TFT_DC, TFT_RST);

// Display selection and geometry.
uint8_t Selected_Axis = SIM_AXIS;
uint8_t Display_Mode = NAV_MODE;
int Center = 120;
int Y = 100;
int16_t Nav2_Prev_DX, Nav2_Prev_DY;
int16_t Nav2_Prev_BX, Nav2_Prev_BY;

uint8_t Nav2_Needle_Valid = 0;

// Navigation data and pointer to the selected display source.
NAV_DATA Sim_Nav;
NAV_DATA Yaw_Nav;

NAV_DATA *Nav = &Sim_Nav;

// Stationary-rate calibration and sample freshness.
uint8_t Cal_State = CAL_OFF;

float Null_Rate = 0.0;
float Yaw_Zero_Rotation = 0.0;

unsigned long Last_Yaw_Sample_Time = 0;

// Gyro count unwrapping, angle conversion and packet counters.
int64_t Total_Yaw_Count = 0;

uint16_t Previous_Yaw_Count = 0;

volatile uint8_t Yaw_Count_Valid = 0;

uint32_t Good_Packets = 0;
uint32_t Bad_Packets = 0;
float Real_Yaw_Rotation = 0.0;

// ISR-to-foreground handoff. ISR publishes the latest sample; Service_Gyro
// copies it while interrupts are disabled. Scope and Nav have separate flags.
volatile uint16_t ISR_Scope_Data[6];
volatile float ISR_Filtered_Yaw_Rotation = 0.0;

volatile uint8_t Scope_Pending = 0;
volatile uint8_t Yaw_Pending = 0;
uint16_t Scope_Data[6];
float Filtered_Yaw_Rotation = 0.0;

// Independent simulator state.
float Simulated_Yaw_Increment = 0.345;
uint16_t Sim_Scope_Data[6];

uint8_t Simulated_Scope_Data[6] = {0x34, 0x12, 0x00, 0xFF, 0x05, 0xA2};

// Diagnostic snapshots shared by the interrupt and display code.
volatile GYRO_DIAGNOSTICS Gyro_Diagnostics;
volatile uint16_t Dump_Value[DUMP_FIELD_COUNT];
volatile uint16_t Dump_Valid = 0;

// Optional serial debug ring buffer (ISR producer, foreground consumer).
#ifdef TAG_DEBUG
volatile TAG_RECORD Tag_Buffer[TAG_BUFFER_SIZE];

volatile uint8_t Tag_Head = 0;
volatile uint8_t Tag_Tail = 0;
volatile uint8_t Tag_Lost = 0;
#endif

// ============================================================================
// Function declarations
// ============================================================================

// Gyro acquisition and interrupt handling
void Setup_Gyro_Timer(void);
uint8_t Acquire_Nav_Data(void);
uint8_t Acquire_Scope_Data(void);
uint8_t Capture_Gyro_Data(uint16_t *Buffer);
uint8_t Decode_Yaw_Data(void);
void Decode_Gyro_Diagnostics(const uint8_t *Data);
void Service_Gyro(void);

// Navigation and Earth-rate calibration
void Update_Nav_Data(NAV_DATA *N, float Rotation);
void Zero_Nav_Data(NAV_DATA *N);
bool Yaw_Data_OK(void);
void Zero_Yaw_Nav(void);
void Toggle_Yaw_Cal(void);
void Update_Yaw_Nav(void);
void Check_Yaw_Cal(void);
void Reset_Nav_Data(void);

// Simulation
void Simulate_Nav_Data(void);
void Simulate_Scope_Data(void);

// Button management
void Check_Buttons(void);

// Common display routines
void Draw_Welcome_Screen(void);
void Clearout(uint16_t color);
void delay_Millis (uint16_t d);
void Draw_Display(void);
void Draw_Common_Display(void);
void Draw_Button_Labels(void);
void Update_Status_Indicator(void);

// Nav1 - heading ruler and numerical navigation data
void Draw_Nav_Display(void);
void Update_Nav_Display(void);
void Draw_Heading_Ruler(float Heading);
void Display_Nav_Data(void);

// Nav2 - compass dial and needle
void Draw_Nav2_Display(void);
void Draw_Nav2_Labels(void);
void Draw_Nav2_Needle(int16_t DX, int16_t DY,
                      int16_t BX, int16_t BY,
                      uint16_t Forward_Color,
                      uint16_t Reverse_Color);
void Update_Nav2_Display(float Heading);

// Scope - six captured serial characters
void Draw_Scope_Display(void);
void Update_Scope_Display(void);
void Draw_Scope_Byte(uint16_t Frame, int X, int Y);

// Status - gyro state and documented diagnostic values
void Draw_Status_Display(void);
void Update_Status_Display(void);
void Display_BIT_Status(uint8_t Status, uint8_t Mask,
                        uint8_t Fresh, int X, int Y);
void Display_Status_Value(const char *Buf, uint8_t Width, int Y);

// Dump - additional, tentatively identified diagnostic values
void Draw_Dump_Display(void);
void Draw_Dump_Label(uint8_t Row, const __FlashStringHelper *Tag,
                     const __FlashStringHelper *Label);
void Update_Dump_Display(void);
void Display_Dump_Value(uint16_t Raw, uint8_t Valid,
                        uint8_t Signed, int X, int Y, uint8_t Width);

// Optional USB diagnostic tag monitor
#ifdef TAG_DEBUG
void Capture_Tag(const uint8_t *Data);
uint8_t Tag_Size(uint8_t ID);
void Print_Tag_Hex(uint32_t Value, uint8_t Digits);
void Print_Decoded_Tag(uint32_t Time, uint8_t ID,
                       uint32_t Value);
void Dump_Tags(void);
#endif

// ============================================================================
// Main program
// ============================================================================

void setup()
{
  // Configure the installed Yaw channel and the reserved Roll/Pitch pins.

  pinMode(BT1, INPUT_PULLUP);
  pinMode(BT2, INPUT_PULLUP);
  pinMode(BT3, INPUT_PULLUP);
  pinMode(Gyro_Roll_Data, INPUT_PULLUP);
  pinMode(Gyro_Pitch_Data, INPUT_PULLUP);
  pinMode(Gyro_Yaw_Data, INPUT_PULLUP);

  pinMode(Gyro_Roll_OK, INPUT_PULLUP);
  pinMode(Gyro_Pitch_OK, INPUT_PULLUP);
  pinMode(Gyro_Yaw_OK, INPUT_PULLUP);

  pinMode(Gyro_Roll_Sample_Request, OUTPUT);
  pinMode(Gyro_Pitch_Sample_Request, OUTPUT);
  pinMode(Gyro_Yaw_Sample_Request, OUTPUT);

  pinMode(Ready_LED, INPUT);
  pinMode(Spare1, INPUT_PULLUP);

  digitalWrite(Gyro_Roll_Sample_Request, LOW);
  digitalWrite(Gyro_Pitch_Sample_Request, LOW);
  digitalWrite(Gyro_Yaw_Sample_Request, LOW);


  Serial.begin(115200);
  Serial.print(F("Mini Inertial Measurement Unit Display"));
  Serial.print(F(" Version: "));
  Serial.println(FirmwareVersion);

  tft.init(240, 240);   // initialize ST7789 chip, 240x240 pixels

  Serial.println(F("Display Initialized"));

  Draw_Welcome_Screen();

  delay_Millis(1000); // Banner visibility delay

  Clearout(BG_Color);
  Draw_Common_Display();
  Draw_Nav_Display();

  // Outer perimeter
  tft.drawRect(0, 0, 240, 240, LIGHTBROWN);

  Zero_Nav_Data(&Sim_Nav);
  Zero_Nav_Data(&Yaw_Nav);

  // Start asynchronous acquisition only after the screen and Nav states are initialized.

  Setup_Gyro_Timer();

  return;
}

void loop()
{
  static unsigned long Previous_Display_Time = 0;

  unsigned long Now;

  // Consume the most recent samples produced by Timer1; acquisition itself is in the ISR.

  Service_Gyro();

  Check_Yaw_Cal();
  Check_Buttons();

#if defined(TAG_DEBUG) && defined(TAG_DEBUG_NO_LCD)
  Dump_Tags();
  return;
#endif

  // Refresh the LCD and advance the simulation independently of the sample rate.

  Now = millis();

  if (Now - Previous_Display_Time >= DISPLAY_INTERVAL)
  {
    Previous_Display_Time = Now;

    if (Selected_Axis == SIM_AXIS)
    {
      Nav = &Sim_Nav;
      Simulate_Nav_Data();
      Simulate_Scope_Data();
    }
    else
      Nav = &Yaw_Nav;

    switch (Display_Mode)
    {
      case NAV_MODE:
        Update_Nav_Display();
        break;

      case NAV2_MODE:
        Update_Nav2_Display(Nav->Heading);
        break;

      case SCOPE_MODE:
        Update_Scope_Display();
        break;

      case STATUS_MODE:
        Update_Status_Display();
        break;

      case DUMP_MODE:
        Update_Dump_Display();
        break;
    }

    Update_Status_Indicator();

    if (Yaw_Data_OK())
      DDRC |= _BV(PC4);
    else
      DDRC &= ~_BV(PC4);
  }

#ifdef TAG_DEBUG
  Dump_Tags();
#endif
}

// ============================================================================
// Gyro acquisition and interrupt handling
// ============================================================================

void Setup_Gyro_Timer(void)
{
  uint8_t Saved_SREG = SREG;
  cli();

  TCCR1A = 0;
  TCCR1B = 0;
  TIMSK1 = 0;
  TCNT1 = 0;

  // CTC mode, prescaler = 8.

  OCR1A = (F_CPU / 8UL / GYRO_SAMPLE_RATE) - 1;

  TIFR1 = _BV(OCF1A);
  TIMSK1 = _BV(OCIE1A);

  TCCR1B = _BV(WGM12) | _BV(CS11);

  SREG = Saved_SREG;
}

ISR(TIMER1_COMPA_vect)
{
  // Don't issue a request if the gyro isn't ready.

  if (!(PINC & GYRO_OK_MASK))
  {
    Yaw_Count_Valid = 0;
    return;
  }

  if (Acquire_Nav_Data())
    Yaw_Pending = 1;
}

uint8_t Acquire_Nav_Data(void)
{
  if (!Acquire_Scope_Data())
    return 0;

  return Decode_Yaw_Data();
}

uint8_t Acquire_Scope_Data(void)
{
  uint8_t Saved_SREG;
  uint8_t Result;
  uint16_t Buffer[6];

  // Disable interrupts before requesting data.

  Saved_SREG = SREG;
  cli();

  // Assert Sample Request and pulse Ready LED.

  PORTC |= GYRO_SAMPLE_MASK | _BV(PC4);

  Result = Capture_Gyro_Data(Buffer);

  // Deassert Sample Request and Ready LED.

  PORTC &= ~(GYRO_SAMPLE_MASK | _BV(PC4));

  SREG = Saved_SREG;

  // Called by the timer ISR; publish a snapshot for the foreground Scope display.

  // Transfer only a complete packet.

  if (Result)
  {
    for (uint8_t i = 0; i < 6; i++)
      ISR_Scope_Data[i] = Buffer[i];

    Scope_Pending = 1;
  }

  return Result;
}

uint8_t Capture_Gyro_Data(uint16_t *Buffer)
{
  uint8_t Remaining;

  // 16 MHz AVR, 1 Mbaud, 8N1, LSB first. Sample PD7 directly.
  // Each received character is packed into a uint16_t: start bit at bit 0,
  // eight data bits at bits 1-8, stop bit at bit 9. Six characters per packet.
  // The polling loop times out if the next start bit does not arrive.
  // WARNING: instruction spacing and register clobbers are timing-critical.

  asm volatile (

    "ldi r21, 6          \n\t"
    "ldi r24, 0x00       \n\t"
    "ldi r25, 0x04       \n\t"

    // Wait for start bit

    "1:                  \n\t"
    "sbis %[Port], 7     \n\t"
    "rjmp 2f             \n\t"
    "sbiw r24, 1         \n\t"
    "brne 1b             \n\t"
    "rjmp 3f             \n\t"

    "2:                  \n\t"
    "clr r20             \n\t"

    // Start bit and first seven data bits

    SAMPLE_BIT(r19, 0) BIT_DELAY
    SAMPLE_BIT(r19, 1) BIT_DELAY
    SAMPLE_BIT(r19, 2) BIT_DELAY
    SAMPLE_BIT(r19, 3) BIT_DELAY
    SAMPLE_BIT(r19, 4) BIT_DELAY
    SAMPLE_BIT(r19, 5) BIT_DELAY
    SAMPLE_BIT(r19, 6) BIT_DELAY
    SAMPLE_BIT(r19, 7) BIT_DELAY

    // Last data bit

    SAMPLE_BIT(r20, 0)

    // Housekeeping during the bit interval

    "st X+, r19          \n\t"
    "ldi r24, 0x00       \n\t"
    "ldi r25, 0x04       \n\t"
    "dec r21             \n\t"

    ".rept 8             \n\t"
    "nop                 \n\t"
    ".endr               \n\t"

    // Stop bit

    SAMPLE_BIT(r20, 1)

    "st X+, r20          \n\t"

    // Return immediately to start-bit polling

    "breq 3f             \n\t"
    "rjmp 1b             \n\t"

    "3:                  \n\t"
    "mov %[Left], r21    \n\t"

    : [Left] "=&r" (Remaining),
      "+x" (Buffer)

    : [Port] "I" (_SFR_IO_ADDR(PIND))

    : "r18", "r19", "r20", "r21",
      "r24", "r25", "cc", "memory"
  );

  return (Remaining == 0);
}

uint8_t Decode_Yaw_Data(void)
{
  uint8_t Data[6];
  uint8_t Checksum = 0;
  uint16_t Count;
  int16_t Delta_Count;

  // Validate framing and the modulo-256 packet checksum before using the data.
  // Diagnostics can still be useful when the gyro is not in NORMAL status.

  for (uint8_t i = 0; i < 6; i++) {

    // Verify start and stop bits

    if ((ISR_Scope_Data[i] & 0x0201) != 0x0200) {
      Bad_Packets++;
      return 0;
    }

    Data[i] = (ISR_Scope_Data[i] >> 1) & 0xFF;

    Checksum += Data[i];
  }

  // Verify checksum

  if (Checksum != 0xFF) {
    Bad_Packets++;
    return 0;
  }

#ifdef TAG_DEBUG
  Capture_Tag(Data);
#endif

  Good_Packets++;

  Decode_Gyro_Diagnostics(Data);

  // Require NORMAL gyro status

  if ((Data[0] & 0xC0) != 0xC0)
    return 0;

  // Extract unsigned 16-bit cumulative count

  Count = ((uint16_t)Data[3] << 8) | Data[2];

  if (Yaw_Count_Valid) {

    // Subtract modulo 65536 and interpret as signed. This unwraps the counter
    // provided the change between valid samples is less than half its range.

    Delta_Count = (int16_t)(Count - Previous_Yaw_Count);

    Total_Yaw_Count += Delta_Count;

  } else {

    Yaw_Count_Valid = 1;
  }

  Previous_Yaw_Count = Count;
  Real_Yaw_Rotation = Total_Yaw_Count * GYRO_DEGREES_PER_COUNT;

  // One-pole exponential smoothing of accumulated angle (not individual counts).

  ISR_Filtered_Yaw_Rotation +=
    GYRO_AVERAGE_ALPHA *
    (Real_Yaw_Rotation - ISR_Filtered_Yaw_Rotation);

  return 1;
}

void Decode_Gyro_Diagnostics(const uint8_t *Data)
{
  static uint8_t Previous_Tag = 0xFF;
  static uint8_t Next_Byte = 0;
  static uint32_t Value = 0;

  // One diagnostic byte per packet. Byte 2 is the tag ID, low two bits
  // of byte 1 give its byte index, and byte 5 carries the value byte.
  // Complete 16- or 32-bit values arrive least-significant byte first.

  uint8_t Tag = Data[1];
  uint8_t Index = Data[0] & 0x03;
  uint8_t Field, Length = 2;

  // Discard old diagnostic data after loss of communication.

  uint32_t Now = millis();

  if (Now - Gyro_Diagnostics.Last_Packet_Time > 1000UL) {
    Gyro_Diagnostics.Valid = 0;
    Dump_Valid = 0;
    Next_Byte = 0;
  }

  Gyro_Diagnostics.Status_Byte = Data[0];
  Gyro_Diagnostics.Last_Packet_Time = Now;
  Gyro_Diagnostics.Seen = 1;

  switch (Tag) {

    case 0x14:
      Field = DIAG_TEMP;
      Length = 2;
      break;

    case 0x36:
      Field = DIAG_DITHER;
      Length = 2;
      break;

    case 0x22:
      Field = DIAG_SERIAL;
      Length = 4;
      break;

    case 0x2C:
      Field = DIAG_UPTIME;
      Length = 4;
      break;

    case 0x29:
      Field = DIAG_RUNTIME;
      Length = 4;
      break;

    // Additional two-byte parameters for the Dump screen.
    case 0x04: Field = DUMP_FIELD_BASE + 0;  break;
    case 0x05: Field = DUMP_FIELD_BASE + 1;  break;
    case 0x06: Field = DUMP_FIELD_BASE + 2;  break;
    case 0x07: Field = DUMP_FIELD_BASE + 3;  break;
    case 0x08: Field = DUMP_FIELD_BASE + 4;  break;
    case 0x0A: Field = DUMP_FIELD_BASE + 5;  break;
    case 0x0D: Field = DUMP_FIELD_BASE + 6;  break;
    case 0x2F: Field = DUMP_FIELD_BASE + 7;  break;
    case 0x47: Field = DUMP_FIELD_BASE + 8;  break;
    case 0x51: Field = DUMP_FIELD_BASE + 9;  break;
    case 0x52: Field = DUMP_FIELD_BASE + 10; break;

    default:
      Next_Byte = 0;
      return;
  }

  // Start assembling a new diagnostic value.

  if (Index == 0) {
    Value = 0;
    Previous_Tag = Tag;
    Next_Byte = 0;
  }

  // Reject incomplete or out-of-sequence values.

  if (Tag != Previous_Tag ||
      Index != Next_Byte ||
      Index >= Length) {

    Next_Byte = 0;
    return;
  }

  Value |= (uint32_t)Data[4] << (8 * Index);

  Next_Byte++;

  // Save only a complete diagnostic value.

  if (Next_Byte == Length) {

    if (Field < DUMP_FIELD_BASE) {
      Gyro_Diagnostics.Value[Field] = Value;
      Gyro_Diagnostics.Valid |= (1 << Field);
    }
    else {
      Field -= DUMP_FIELD_BASE;
      Dump_Value[Field] = (uint16_t)Value;
      Dump_Valid |= ((uint16_t)1 << Field);
    }

    Next_Byte = 0;
  }
}

void Service_Gyro(void)
{
  uint8_t New_Yaw;
  uint8_t Saved_SREG;

  // Copy multi-byte ISR values with interrupts disabled; a flag denotes
  // a new snapshot. Intermediate snapshots may be superseded by newer ones.

  Saved_SREG = SREG;
  cli();

  if (Scope_Pending)
  {
    for (uint8_t i = 0; i < 6; i++)
      Scope_Data[i] = ISR_Scope_Data[i];

    Scope_Pending = 0;
  }

  New_Yaw = Yaw_Pending;

  if (New_Yaw)
  {
    Filtered_Yaw_Rotation = ISR_Filtered_Yaw_Rotation;
    Yaw_Pending = 0;
  }

  SREG = Saved_SREG;

  // Calibration and Nav math are performed in the foreground, outside the ISR.

  if (New_Yaw)
    Update_Yaw_Nav();
}

// ============================================================================
// Navigation and Earth-rate calibration
// ============================================================================

void Update_Nav_Data(NAV_DATA *N, float Rotation)
{
  unsigned long Now;
  unsigned long Delta_Time;

  Now = millis();

  // The same routine updates independent Sim and Yaw navigation records.

  N->Total_Rotation = Rotation;
  N->Elapsed_Time = (Now - N->Start_Time) / 1000;

  Delta_Time = Now - N->Previous_Time;

  // Calculate yaw rate every 200 ms.

  if (Delta_Time >= 200)
  {
    N->Rate = (N->Total_Rotation - N->Previous_Rotation)
               * 1000.0 / Delta_Time;

    N->Previous_Rotation = N->Total_Rotation;
    N->Previous_Time = Now;
  }

  // Display heading is signed (-180 to +180 degrees), independent of total rotation.

  N->Heading = fmod(N->Total_Rotation, 360.0);

  if (N->Heading < -180.0)
    N->Heading += 360.0;

  if (N->Heading >= 180.0)
    N->Heading -= 360.0;
}

void Zero_Nav_Data(NAV_DATA *N)
{
  N->Rate = 0.0;
  N->Total_Rotation = 0.0;
  N->Previous_Rotation = 0.0;
  N->Heading = 0.0;

  N->Start_Time = millis();
  N->Previous_Time = N->Start_Time;
  N->Elapsed_Time = 0;
}

bool Yaw_Data_OK(void)
{
  return digitalRead(Gyro_Yaw_OK) &&
         Yaw_Count_Valid &&
         (millis() - Last_Yaw_Sample_Time
                    < CAL_DATA_TIMEOUT);
}

void Zero_Yaw_Nav(void)
{
  // Zero the displayed angle relative to the filtered count; leave the receiver
  // and its accumulated hardware count undisturbed.

  Yaw_Zero_Rotation = Filtered_Yaw_Rotation;
  Zero_Nav_Data(&Yaw_Nav);
}

void Toggle_Yaw_Cal(void)
{
  // Disable compensation or cancel calibration.

  if (Cal_State != CAL_OFF)
  {
    Cal_State = CAL_OFF;
    Null_Rate = 0.0;
    Zero_Yaw_Nav();
    return;
  }

  // Start calibration on next valid sample.

  if (Yaw_Data_OK())
  {
    Cal_State = CAL_WAIT;
    Zero_Yaw_Nav();
  }
}

void Update_Yaw_Nav(void)
{
  unsigned long Now = millis();
  unsigned long Delta_Time;

  float Rotation;

  Last_Yaw_Sample_Time = Now;

  if (Cal_State == CAL_WAIT)
  {
    Zero_Yaw_Nav();
    Cal_State = CAL_MEASURING;
    return;
  }

  Delta_Time = Now - Yaw_Nav.Start_Time;

  Rotation = Filtered_Yaw_Rotation - Yaw_Zero_Rotation;

  // Determine average stationary rotation rate.

  if (Cal_State == CAL_MEASURING)
  {
    if (Delta_Time >= CAL_TIME)
    {
      Null_Rate = Rotation * 1000.0 / Delta_Time;

      Cal_State = CAL_ACTIVE;

      Zero_Yaw_Nav();
      return;
    }
  }

  // Apply Earth rotation compensation.

  if (Cal_State == CAL_ACTIVE)
    Rotation -= Null_Rate * (Delta_Time * 0.001);

  Update_Nav_Data(&Yaw_Nav, Rotation);
}

void Check_Yaw_Cal(void)
{
  // Cancel compensation if gyro data is lost.

  if (Cal_State != CAL_OFF && !Yaw_Data_OK())
  {
    Cal_State = CAL_OFF;
    Null_Rate = 0.0;
    Zero_Yaw_Nav();
  }
}

void Reset_Nav_Data(void)
{
  if (Selected_Axis == SIM_AXIS)
    Zero_Nav_Data(&Sim_Nav);
  else
  {
    if (Cal_State == CAL_WAIT ||
        Cal_State == CAL_MEASURING)
      Cal_State = CAL_OFF;

    Zero_Yaw_Nav();
  }
}

// ============================================================================
// Simulation
// ============================================================================

void Simulate_Nav_Data(void)
{
  // Sweep the independent simulated angle back and forth for display testing.

  Sim_Nav.Total_Rotation += Simulated_Yaw_Increment;

  if (Sim_Nav.Total_Rotation > 900.0)
    Simulated_Yaw_Increment = -Simulated_Yaw_Increment;

  if (Sim_Nav.Total_Rotation < -900.0)
    Simulated_Yaw_Increment = -Simulated_Yaw_Increment;

  Update_Nav_Data(&Sim_Nav, Sim_Nav.Total_Rotation);
}

void Simulate_Scope_Data(void)
{
  int16_t Count;
  uint16_t Raw_Count;

  Count = (int16_t)(Sim_Nav.Total_Rotation *
                    SIMULATED_COUNTS_PER_DEGREE);

  Raw_Count = (uint16_t)Count;

  for (uint8_t i = 0; i < 6; i++)
    Simulated_Scope_Data[i] = random(256);

  Simulated_Scope_Data[2] = Raw_Count & 0xFF;
  Simulated_Scope_Data[3] = Raw_Count >> 8;

  for (uint8_t i = 0; i < 6; i++)
    Sim_Scope_Data[i] =
      ((uint16_t)Simulated_Scope_Data[i] << 1) | 0x0200;
}

// ============================================================================
// Button management
// ============================================================================

void Check_Buttons(void)
{

  static uint8_t Previous_State1 = HIGH,
                 Previous_State2 = HIGH,
                 Previous_State3 = HIGH;

  uint8_t State1, State2, State3;

  static unsigned long BT3_Down_Time = 0;
  static uint8_t BT3_Axis = SIM_AXIS;
  static uint8_t BT3_Mode = NAV_MODE;

  // BT3: short press zeros Nav; a long Yaw press toggles stationary-rate calibration.
  // Status/Dump use BT3 for navigation instead.

  State3 = digitalRead(BT3);

  if (State3 != Previous_State3)
  {
    delay(20);
    State3 = digitalRead(BT3);

    if (State3 != Previous_State3)
    {
      Previous_State3 = State3;

      if (State3 == LOW)
      {
        BT3_Down_Time = millis();
        BT3_Axis = Selected_Axis;
        BT3_Mode = Display_Mode;

        // Status and Dump use BT3 for navigation, not Zero/Cal.
        // On other screens Sim operates exactly as before.

        if (BT3_Axis == SIM_AXIS && BT3_Mode != STATUS_MODE &&
            BT3_Mode != DUMP_MODE)
          Reset_Nav_Data();
      }
      else
      {
        // Enter or leave Dump on release, without a Zero or Cal action.

        if (BT3_Mode == STATUS_MODE || BT3_Mode == DUMP_MODE)
        {
          if (Display_Mode == BT3_Mode && Selected_Axis == BT3_Axis)
          {
            Display_Mode = (BT3_Mode == STATUS_MODE) ? DUMP_MODE : STATUS_MODE;
            Draw_Display();
          }
        }

        // For Yaw on the other screens, act when button is released.

        else if (BT3_Axis == YAW_AXIS &&
                 Selected_Axis == YAW_AXIS)
        {
          if (millis() - BT3_Down_Time >= CAL_HOLD_TIME)
            Toggle_Yaw_Cal();
          else
            Reset_Nav_Data();
        }
      }
    }
  }

  // BT2: cycle Nav1, Nav2, Scope and Status, or return from Dump to Nav1.

  State2 = digitalRead(BT2);

  if (State2 != Previous_State2) {

    delay(20);                     // Debounce
    State2 = digitalRead(BT2);

    if (State2 != Previous_State2) {

      Previous_State2 = State2;

      if (State2 == LOW) {

        // Dump is not part of the normal four-screen cycle.
        Display_Mode = (Display_Mode == DUMP_MODE)
                     ? NAV_MODE : (Display_Mode + 1) % 4;

        Draw_Display();
      }
    }
  }

  // BT1: return to Nav1 first; change Sim/Yaw only when already there.

  State1 = digitalRead(BT1);

  if (State1 != Previous_State1) {

    delay(20);                     // Debounce
    State1 = digitalRead(BT1);

    if (State1 != Previous_State1) {

      Previous_State1 = State1;

      if (State1 == LOW) {

        // Change axis only if already in Nav mode

        if (Display_Mode == NAV_MODE) {

          if (Selected_Axis == SIM_AXIS)
            Selected_Axis = YAW_AXIS;
          else
            Selected_Axis = SIM_AXIS;
        }

        Display_Mode = NAV_MODE;
        Draw_Display();
      }
    }
  }
}

// ============================================================================
// Common display routines
// ============================================================================

void Draw_Welcome_Screen(void)
{
  tft.fillScreen(BG_Color);
  tft.setTextColor(Banner_Color);
  tft.setTextSize(3);
  tft.setCursor(5, 70);
  tft.println(F("Mini Inertial"));
  tft.setCursor(20, 100);
  tft.println(F("Nav Display"));
  tft.setTextSize(2);
  tft.setTextColor(Documentation_Color);
  tft.setCursor(23, 10);
  tft.println(F("Documentation at"));
  tft.setCursor(17, 35);
  tft.println(F("www.RepairFaq.Org"));
  tft.setCursor(33, 185);
  tft.print(F("Sam's Laser FAQ"));
  tft.setCursor(10, 210);
  tft.print(F("Copyright 1994-2026"));
  tft.setTextColor(Version_Color);
  tft.setCursor(44, 150);
  tft.print(F("Version: "));
  tft.print(FirmwareVersion);
}

void Clearout(uint16_t color)
{
  for(int16_t x = tft.width(); x>0; x--) {
    tft.drawRect((tft.width()-x)>>1, (tft.height()-x)>>1, x, x, color);
    delay_Millis (2);
  }
}

void delay_Millis (uint16_t d)
{
  uint16_t k = 0;
  for (k = 0;k < d; k++) {
    delayMicroseconds (996);
  }
}

void Draw_Display(void)
{

  tft.fillScreen(BLACK);

  switch (Display_Mode) {

    case NAV_MODE:
      Draw_Nav_Display();
      break;

    case NAV2_MODE:
      Draw_Nav2_Display();
      break;

    case SCOPE_MODE:
      Draw_Scope_Display();
      break;

    case STATUS_MODE:
      Draw_Status_Display();
      break;

    case DUMP_MODE:
      Draw_Dump_Display();
      break;

  }
}

void Draw_Common_Display(void)
{
  tft.fillScreen(BG_Color);

  // Top
  tft.setTextColor(DARKWHITE);
  tft.setTextSize(2);
  tft.setCursor(7, 7);
  tft.println(F("mIND1"));
  tft.setCursor(175, 7);
  tft.print(F("V"));
  tft.print(FirmwareVersion);

  // Bottom for buttons

  Draw_Button_Labels();

  tft.drawRect(2,   215, 60, 21, CYAN);
  tft.drawRect(72,  215, 86, 21, CYAN);
  tft.drawRect(168, 215, 69, 21, CYAN);

  tft.drawRect(0, 0, 240, 240, LIGHTBROWN);
}

void Draw_Button_Labels(void)
{
  const char *Label1;
  const char *Label2;
  const char *Label3 = "Zero";

  if (Display_Mode == NAV_MODE)
  {
    if (Selected_Axis == SIM_AXIS)
      Label1 = "Yaw";
    else
      Label1 = "Sim";
  }
  else
    Label1 = "Nav";

  switch (Display_Mode) {

    case NAV_MODE:
      Label2 = "Nav2";
      break;

    case NAV2_MODE:
      Label2 = "Scope";
      break;

    case SCOPE_MODE:
      Label2 = "Status";
      break;

    case STATUS_MODE:
      Label2 = "Nav1";
      Label3 = "Dump";
      break;

    case DUMP_MODE:
      Label2 = "Nav1";
      Label3 = "Back";
      break;
  }
  tft.setTextSize(2);
  tft.setTextColor(CYAN, BLACK);

  tft.setCursor(32 - 6 * strlen(Label1), 218);
  tft.print(Label1);

  tft.setCursor(116 - 6 * strlen(Label2), 218);
  tft.print(Label2);

  tft.setCursor(203 - 6 * strlen(Label3), 218);
  tft.print(Label3);
}

void Update_Status_Indicator(void)
{
  uint16_t Color;

  if (Selected_Axis == SIM_AXIS)
    Color = YELLOW;

  else if (!Yaw_Data_OK())
    Color = CAL_FAULT_COLOR;

  else if (Cal_State == CAL_WAIT ||
           Cal_State == CAL_MEASURING)
  {
    if ((millis() / CAL_FLASH_TIME) & 1)
      Color = CAL_IN_PROGRESS_COLOR;
    else
      Color = BG_Color;
  }

  else if (Cal_State == CAL_ACTIVE)
    Color = CAL_COMPLETE_COLOR;

  else
    Color = CAL_UNCORRECTED_COLOR;

  tft.fillRect(105, 6, 30, 3, Color);
}

// ============================================================================
// Nav1 - heading ruler and numerical navigation data
// ============================================================================

void Draw_Nav_Display(void)
{
  Draw_Common_Display();

  // Navigation screen
  tft.setTextSize(3);
  tft.setTextColor(CYAN );
  tft.setCursor(93, 20);

  if (Selected_Axis == SIM_AXIS)
    tft.print(F("Sim"));
  else
    tft.print(F("Yaw"));

  tft.fillCircle(212, 62, 7, YELLOW);
  tft.fillCircle(212, 62, 4, BLACK);

  tft.setTextSize(2);
  tft.setCursor(7, 146);
  tft.setTextColor(RED);
  tft.print(F("Yaw Rate"));
  tft.setCursor(7, 168);
  tft.setTextColor(GREEN);
  tft.print(F("Total Rot"));
  tft.setCursor(7, 190);
  tft.setTextColor(BLUE);
  tft.print(F("Elapsed"));

  tft.fillCircle(228, 150, 4, YELLOW);
  tft.fillCircle(228, 150, 2, BLACK);

  tft.fillCircle(228, 172, 4, YELLOW);
  tft.fillCircle(228, 172, 2, BLACK);

  // Horizontal baseline.
  tft.drawFastHLine(2, 100, 236, CYAN);

  // Fixed yellow pointer
  tft.fillTriangle(Center-6, Y-11,
                   Center+6, Y-11,
                   Center,   Y-2, YELLOW);

  tft.fillTriangle(Center-4, Y-10,
                   Center+4, Y-10,
                   Center,   Y-4, BLACK);
}

void Update_Nav_Display(void)
{
  tft.setTextSize(4);
  tft.setTextColor(YELLOW, BLACK);
  tft.setCursor(13, 55);

  char buf[12];

  dtostrf(Nav->Heading, 8, 3, buf);

  // If positive or zero, place '+' right before the first digit.

  if (Nav->Heading >= 0) {

    char *p = buf;
    while (*p == ' ') p++;
    if (p > buf) *(p - 1) = '+';
  }

  tft.print(buf);

  Draw_Heading_Ruler(Nav->Heading);
  Display_Nav_Data();
}

void Draw_Heading_Ruler(float Heading)
{
  int x, a, label,  h;
  int First;

  // Normalize heading to 0-360 degrees.
  while (Heading < 0.0) Heading += 360.0;
  while (Heading >= 360.0) Heading -= 360.0;

  // Erase previous ruler ticks.
  tft.fillRect(1, Y+1, 238, 32, BLACK);

  // Work in units of half a degree.
  First = (int)floor((Heading-30.0)*2.0/5.0)*5;

  tft.setTextSize(2);
  tft.setTextColor(CYAN, BLACK);

  for (a = First; a <= First+125; a += 5)
  {
    x = Center + (int)round((a*0.5-Heading)*4.0);

    if (x < 8 || x > 235) continue;

    if      (a % 30 == 0) h = 14;
    else if (a % 10 == 0) h = 9;
    else                  h = 5;

    tft.drawFastVLine(x, Y + 1, h, CYAN);

    // Label major ticks every 15 degrees.
    if (a % 30 == 0)
    {
      label = ((a/2)%360+360)%360;

      // Center a three-digit label.
      if (x >= 20 && x <= 221)
      {
        tft.setCursor(x-18, Y+19);

        if (label < 100) tft.print('0');
        if (label < 10)  tft.print('0');

        tft.print(label);
      }
    }
  }
}

void Display_Nav_Data(void)
{
  char Buf[24];
  unsigned long HH, MM, SS;

  tft.setTextSize(2);
  tft.setTextColor(YELLOW, BLACK);

  // Yaw rate in degrees/sec.

  tft.setCursor(116, 146);

  dtostrf(Nav->Rate, 9, 3, Buf);

  if (Nav->Rate >= 0) {

    char *p = Buf;
    while (*p == ' ') p++;
    if (p > Buf) *(p - 1) = '+';
  }

  tft.print(Buf);

  // Total signed rotation in degrees.

  tft.setCursor(116, 168);

  dtostrf(Nav->Total_Rotation, 9, 3, Buf);

  if (Nav->Total_Rotation >= 0) {

    char *p = Buf;
    while (*p == ' ') p++;
    if (p > Buf) *(p - 1) = '+';
  }

  tft.print(Buf);

  // Elapsed time in HH:MM:SS.

  HH = Nav->Elapsed_Time / 3600;
  MM = (Nav->Elapsed_Time / 60) % 60;
  SS = Nav->Elapsed_Time % 60;

  sprintf(Buf, "%4lu:%02lu:%02lu", HH, MM, SS);

  tft.setCursor(114, 190);
  tft.print(Buf);
}

// ============================================================================
// Nav2 - compass dial and needle
// ============================================================================

void Draw_Nav2_Display(void)
{
  Draw_Common_Display();

  tft.setTextSize(3);
  tft.setTextColor(CYAN, BLACK);
  tft.setCursor(94, 20);

  if (Selected_Axis == SIM_AXIS)
    tft.print(F("Sim"));
  else
    tft.print(F("Yaw"));

  // Compass outline

  tft.drawCircle(NAV2_CX, NAV2_CY,
                 NAV2_RADIUS, NAV2_DIAL_COLOR);

  // Tick marks every 10 degrees

  for (int A = 0; A < 360; A += 10) {

    float Angle = A * DEG_TO_RAD;
    float S = sin(Angle);
    float C = cos(Angle);

    int R = NAV2_RADIUS - ((A % 30 == 0) ? 8 : 4);

    tft.drawLine(
      NAV2_CX + (int)round(R * S),
      NAV2_CY - (int)round(R * C),
      NAV2_CX + (int)round(NAV2_RADIUS * S),
      NAV2_CY - (int)round(NAV2_RADIUS * C),
      NAV2_DIAL_COLOR);
  }

  Draw_Nav2_Labels();

  // Degree symbol for digital heading

  tft.fillCircle(193, 191, 5, YELLOW);
  tft.fillCircle(193, 191, 3, BLACK);

  // New screen, no previous needle to erase

  Nav2_Needle_Valid = 0;
}

void Draw_Nav2_Labels(void)
{
  tft.setTextSize(1);
  // Transparent text preserves the dial beneath the labels.
  tft.setTextColor(NAV2_DIAL_COLOR);

  tft.setCursor(NAV2_CX - 3, NAV2_CY - 51);
  tft.print(F("0"));

  tft.setCursor(NAV2_CX + 33, NAV2_CY - 4);
  tft.print(F("+90"));

  tft.setCursor(NAV2_CX - 9, NAV2_CY + 44);
  tft.print(F("180"));

  tft.setCursor(NAV2_CX - 50, NAV2_CY - 4);
  tft.print(F("-90"));
}

void Draw_Nav2_Needle(int16_t DX, int16_t DY,
                      int16_t BX, int16_t BY,
                      uint16_t Forward_Color,
                      uint16_t Reverse_Color)
{
  // Forward half

  tft.fillTriangle(
    NAV2_CX + DX, NAV2_CY + DY,
    NAV2_CX + BX, NAV2_CY + BY,
    NAV2_CX - BX, NAV2_CY - BY,
    Forward_Color);

  // Reverse half

  tft.fillTriangle(
    NAV2_CX - DX, NAV2_CY - DY,
    NAV2_CX + BX, NAV2_CY + BY,
    NAV2_CX - BX, NAV2_CY - BY,
    Reverse_Color);
}

void Update_Nav2_Display(float Heading)
{
  float Angle = Heading * DEG_TO_RAD;
  float S = sin(Angle);
  float C = cos(Angle);

  int16_t DX = round(NAV2_NEEDLE_LENGTH * S);
  int16_t DY = round(-NAV2_NEEDLE_LENGTH * C);

  int16_t BX = round(NAV2_NEEDLE_WIDTH * C);
  int16_t BY = round(NAV2_NEEDLE_WIDTH * S);

  // Redraw needle only if its pixel coordinates change.

  if (!Nav2_Needle_Valid ||
      DX != Nav2_Prev_DX ||
      DY != Nav2_Prev_DY ||
      BX != Nav2_Prev_BX ||
      BY != Nav2_Prev_BY) {

    // Erase previous needle.

    if (Nav2_Needle_Valid) {

      Draw_Nav2_Needle(Nav2_Prev_DX, Nav2_Prev_DY,
                       Nav2_Prev_BX, Nav2_Prev_BY,
                       BLACK, BLACK);

      Draw_Nav2_Labels();
    }

    // Draw new needle and hub.

    Draw_Nav2_Needle(DX, DY, BX, BY,
                     NAV2_FORWARD_COLOR,
                     NAV2_REVERSE_COLOR);

    tft.fillCircle(NAV2_CX, NAV2_CY,
                   NAV2_HUB_RADIUS, NAV2_HUB_COLOR);

    Nav2_Prev_DX = DX;
    Nav2_Prev_DY = DY;
    Nav2_Prev_BX = BX;
    Nav2_Prev_BY = BY;

    Nav2_Needle_Valid = 1;
  }

  // Digital heading with opaque rendering.

  char Buf[16];

  dtostrf(Heading, 8, 3, Buf);

  if (Heading >= 0.0) {

    char *P = Buf;

    while (*P == ' ') P++;

    if (P > Buf && *P != '-')
      *(P - 1) = '+';
  }

  tft.setTextSize(3);
  tft.setTextColor(YELLOW, BLACK);
  tft.setCursor(42, 186);
  tft.print(Buf);
}

// ============================================================================
// Scope - six captured serial characters
// ============================================================================

void Draw_Scope_Display(void)
{

  Draw_Common_Display();

  tft.setTextSize(3);
  tft.setTextColor(CYAN, BLACK);
  tft.setCursor(93, 20);

  if (Selected_Axis == SIM_AXIS)
    tft.print(F("Sim"));
  else
    tft.print(F("Yaw"));

  tft.setTextSize(2);
  tft.setTextColor(SCOPE_LABEL_COLOR, BLACK);

  tft.setCursor(8, 54);
  tft.print(F("Count"));

  tft.setCursor(8, 108);
  tft.print(F("B1"));

  tft.setCursor(128, 108);
  tft.print(F("B2"));

  tft.setCursor(8, 162);
  tft.print(F("B5"));

  tft.setCursor(128, 162);
  tft.print(F("B6"));

  tft.drawFastHLine(5, 102, 230, LIGHTBROWN);
  tft.drawFastHLine(5, 156, 230, LIGHTBROWN);
}

void Update_Scope_Display(void)
{
  uint8_t Data[6];
  uint16_t Count;
  char Buf[24];

  uint16_t *Frames;

  if (Selected_Axis == SIM_AXIS)
    Frames = Sim_Scope_Data;
  else
    Frames = Scope_Data;

  // The displayed count is the raw cumulative word, shown in both hex and
  // signed decimal; the navigation decoder separately uses signed differences.

  // Extract the eight data bits from each frame

  for (uint8_t i = 0; i < 6; i++)
    Data[i] = (Frames[i] >> 1) & 0xFF;

  // Assemble 16-bit count, assuming LSB byte first

  Count = ((uint16_t)Data[3] << 8) | Data[2];

  // Display count in hexadecimal and decimal

  tft.setTextSize(2);
  tft.setTextColor(SCOPE_HEX_COLOR, BLACK);

  sprintf(Buf, "0x%04X %+6d", Count, (int16_t)Count);

  tft.setCursor(78, 54);
  tft.print(Buf);

  // Display count waveforms

  Draw_Scope_Byte(Frames[2], 5, 72);
  Draw_Scope_Byte(Frames[3], 125, 72);

  // Display remaining four bytes

  const uint8_t Byte_Index[4] = {0, 1, 4, 5};

  for (uint8_t i = 0; i < 4; i++) {

    uint8_t j = Byte_Index[i];

    int X = 5 + (i % 2) * 120;
    int Y = 126 + (i / 2) * 54;

    Draw_Scope_Byte(Frames[j], X, Y);
  }

  // Bottom horizontal separator

  tft.drawFastHLine(5, 210, 230, RED);
}

void Draw_Scope_Byte(uint16_t Frame, int X, int Y)
{
  uint8_t Bit, Previous_Bit;
  int Bit_X, Bit_Y;

  tft.fillRect(X, Y,
               10 * SCOPE_BIT_WIDTH,
               SCOPE_TRACE_HEIGHT + 12, BLACK);

  Previous_Bit = Frame & 1;

  for (uint8_t i = 0; i < 10; i++) {

    Bit = (Frame >> i) & 1;

    Bit_X = X + i * SCOPE_BIT_WIDTH;
    Bit_Y = Bit ? Y : Y + SCOPE_TRACE_HEIGHT;

    // Horizontal portion of waveform

    tft.drawFastHLine(Bit_X, Bit_Y,
                      SCOPE_BIT_WIDTH,
                      SCOPE_TRACE_COLOR);

    // Vertical transition between bits

    if ((i != 0) && (Bit != Previous_Bit)) {

      tft.drawFastVLine(Bit_X, Y,
                        SCOPE_TRACE_HEIGHT + 1,
                        SCOPE_TRACE_COLOR);
    }

    // Binary digit below waveform

    tft.setTextSize(1);

    if ((i == 0) || (i == 9))
      tft.setTextColor(SCOPE_FRAME_COLOR, BLACK);
    else
      tft.setTextColor(SCOPE_BINARY_COLOR, BLACK);

    tft.setCursor(Bit_X + (SCOPE_BIT_WIDTH - 6) / 2,
                  Y + SCOPE_TRACE_HEIGHT + 4);

    tft.print(Bit);

    Previous_Bit = Bit;
  }
}

// ============================================================================
// Status - gyro state and documented diagnostic values
// ============================================================================

void Draw_Status_Display(void)
{
  Draw_Common_Display();

  // Selected axis

  tft.setTextSize(3);
  tft.setTextColor(CYAN, BLACK);
  tft.setCursor(93, 20);

  if (Selected_Axis == SIM_AXIS)
    tft.print(F("Sim"));
  else
    tft.print(F("Yaw"));

  tft.drawFastHLine(5, 71, 230, RED);

  // Subsystem status labels

  tft.setTextSize(2);
  tft.setTextColor(CYAN, BLACK);

  tft.setCursor(7, 75);
  tft.print(F("READ"));

  tft.setCursor(127, 75);
  tft.print(F("CURR"));

  tft.setCursor(7, 93);
  tft.print(F("DITH"));

  tft.setCursor(127, 93);
  tft.print(F("PLC"));

  tft.drawFastHLine(5, 112, 230, RED);

  // Diagnostic parameter labels

  tft.setCursor(7, 116);
  tft.print(F("Temperature"));

  tft.setCursor(7, 134);
  tft.print(F("Dither Freq"));

  tft.setCursor(7, 152);
  tft.print(F("Serial Num"));

  tft.setCursor(7, 170);
  tft.print(F("Up Time"));

  tft.setCursor(7, 188);
  tft.print(F("Run Time"));

  // Temperature units and degree symbol

  tft.setTextColor(YELLOW, BLACK);
  tft.setCursor(219, 116);
  tft.print(F("F"));

  tft.fillCircle(210, 120, 4, YELLOW);
  tft.fillCircle(210, 120, 2, BLACK);

  tft.drawFastHLine(5, 210, 230, RED);

  Update_Status_Display();
}

void Update_Status_Display(void)
{
  GYRO_DIAGNOSTICS D;
  uint8_t Fresh;
  uint32_t Seconds, HH, MM, SS;
  char Buf[24];

  if (Selected_Axis == SIM_AXIS) {

    // Simulated diagnostic parameters

    D.Status_Byte = 0xC0;
    D.Valid = 0x1F;
    D.Value[DIAG_TEMP] = 864;
    D.Value[DIAG_DITHER] = 580;
    D.Value[DIAG_SERIAL] = 123456UL;
    D.Value[DIAG_UPTIME] = millis() / 10;
    D.Value[DIAG_RUNTIME] = 4444200UL + millis() / 1000;

    Fresh = 1;
  }
  else {

    // Obtain a consistent copy of the live diagnostic data.

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      memcpy(&D, (const void *)&Gyro_Diagnostics, sizeof(D));
    }

    Fresh = D.Seen &&
            (millis() - D.Last_Packet_Time < 1000UL);

    if (!Fresh)
      D.Valid = 0;
  }

  // Overall gyro status

  tft.setTextSize(2);
  tft.setCursor(49, 50);

  if (!Fresh) {
    tft.setTextColor(RED, BLACK);
    tft.print(F("  NO DATA   "));
  }
  else {

    switch (D.Status_Byte & 0xC0) {

      case 0x00:
        tft.setTextColor(RED, BLACK);
        tft.print(F("  WARNING   "));
        break;

      case 0x40:
        tft.setTextColor(ORANGE, BLACK);
        tft.print(F("    NCD     "));
        break;

      case 0x80:
        tft.setTextColor(YELLOW, BLACK);
        tft.print(F("  CAUTION   "));
        break;

      case 0xC0:
        tft.setTextColor(GREEN, BLACK);
        tft.print(F("   NORMAL   "));
        break;
    }
  }

  // Individual subsystem status

  Display_BIT_Status(D.Status_Byte, 0x20, Fresh,  67, 75);
  Display_BIT_Status(D.Status_Byte, 0x10, Fresh, 187, 75);
  Display_BIT_Status(D.Status_Byte, 0x08, Fresh,  67, 93);
  Display_BIT_Status(D.Status_Byte, 0x04, Fresh, 187, 93);

  tft.setTextColor(YELLOW, BLACK);

  // Temperature in degrees F

  tft.setCursor(147, 116);

  if (D.Valid & (1 << DIAG_TEMP)) {
    dtostrf((int16_t)D.Value[DIAG_TEMP] / 10.0,
            5, 1, Buf);
    tft.print(Buf);
  }
  else
    tft.print(F("-----"));

  // Dither frequency

  if (D.Valid & (1 << DIAG_DITHER))
    sprintf(Buf, "%u Hz", (uint16_t)D.Value[DIAG_DITHER]);
  else
    strcpy(Buf, "--- Hz");

  Display_Status_Value(Buf, 7, 134);

  // Serial number

  if (D.Valid & (1 << DIAG_SERIAL))
    sprintf(Buf, "%6lu", D.Value[DIAG_SERIAL]);
  else
    strcpy(Buf, "------");

  Display_Status_Value(Buf, 8, 152);

  // Gyro up time in HH:MM:SS

  if (D.Valid & (1 << DIAG_UPTIME)) {

    Seconds = D.Value[DIAG_UPTIME] / 100;
    HH = Seconds / 3600;
    MM = (Seconds / 60) % 60;
    SS = Seconds % 60;

    sprintf(Buf, "%02lu:%02lu:%02lu", HH, MM, SS);
  }
  else
    strcpy(Buf, "--:--:--");

  Display_Status_Value(Buf, 11, 170);

  // Cumulative gyro run time in hours

  if (D.Valid & (1 << DIAG_RUNTIME)) {

    uint32_t Tenths = D.Value[DIAG_RUNTIME] / 360;

    sprintf(Buf, "%lu.%lu h",
            Tenths / 10, Tenths % 10);
  }
  else
    strcpy(Buf, "----.- h");

  Display_Status_Value(Buf, 11, 188);
}

void Display_BIT_Status(uint8_t Status, uint8_t Mask,
                        uint8_t Fresh, int X, int Y)
{
  tft.setCursor(X, Y);

  if (!Fresh) {
    tft.setTextColor(GRAY, BLACK);
    tft.print(F("----"));
  }
  else if (Status & Mask) {
    tft.setTextColor(RED, BLACK);
    tft.print(F("FAIL"));
  }
  else {
    tft.setTextColor(GREEN, BLACK);
    tft.print(F("OK  "));
  }
}

void Display_Status_Value(const char *Buf, uint8_t Width, int Y)
{
  tft.setCursor(231 - 12 * Width, Y);

  for (int i = strlen(Buf); i < Width; i++)
    tft.print(' ');

  tft.print(Buf);
}

// ============================================================================
// Dump - additional, tentatively identified diagnostic values
// ============================================================================

void Draw_Dump_Display(void)
{
  Draw_Common_Display();

  tft.setTextSize(2);
  tft.setTextColor(CYAN, BLACK);
  tft.setCursor(72, 20);

  if (Selected_Axis == SIM_AXIS)
    tft.print(F("Sim Dump"));
  else
    tft.print(F("Yaw Dump"));

  Draw_Dump_Label(0,  F("04"), F("Las Cur1?"));
  Draw_Dump_Label(1,  F("05"), F("Las Cur2?"));
  Draw_Dump_Label(2,  F("06"), F("LIM/RIM?"));
  Draw_Dump_Label(3,  F("07"), F("Setpoint?"));
  Draw_Dump_Label(4,  F("08"), F("Analog?"));
  Draw_Dump_Label(5,  F("0A"), F("Temp rel?"));
  Draw_Dump_Label(6,  F("0D"), F("PLC mon?"));
  Draw_Dump_Label(7,  F("2F"), F("Startup?"));
  Draw_Dump_Label(8,  F("47"), F("Settling?"));
  Draw_Dump_Label(9,  F("51"), F("Linear?"));
  Draw_Dump_Label(10, F("52"), F("Slow?"));

  Update_Dump_Display();
}

void Draw_Dump_Label(uint8_t Row, const __FlashStringHelper *Tag,
                     const __FlashStringHelper *Label)
{
  int Y = 38 + 16 * Row;

  tft.setTextSize(2);
  tft.setTextColor(MAGENTA, BLACK);
  tft.setCursor(12, Y + 4);
  tft.print(Tag);

  tft.setTextSize(2);
  tft.setTextColor(CYAN, BLACK);
  tft.setCursor(45, Y);
  tft.print(Label);
}

void Update_Dump_Display(void)
{
  uint16_t Value[DUMP_FIELD_COUNT];
  uint16_t Valid;
  uint32_t Last;
  uint8_t Seen;

  if (Selected_Axis == SIM_AXIS) {

    // Representative simulated diagnostic values.

    Value[0] = 222;
    Value[1] = 220;
    Value[2] = 571;
    Value[3] = 519;
    Value[4] = 684;
    Value[5] = 559;
    Value[6] = 417;
    Value[7] = 538;
    Value[8] = 114;
    Value[9] = (uint16_t)-967;
    Value[10] = (uint16_t)-12;

    Valid = ((uint16_t)1 << DUMP_FIELD_COUNT) - 1;
  }
  else {

    // Obtain a consistent copy of the live diagnostic data.

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      for (uint8_t i = 0; i < DUMP_FIELD_COUNT; i++)
        Value[i] = Dump_Value[i];

      Valid = Dump_Valid;
      Last = Gyro_Diagnostics.Last_Packet_Time;
      Seen = Gyro_Diagnostics.Seen;
    }

    if (!Seen || millis() - Last >= 1000UL)
      Valid = 0;
  }

  tft.setTextSize(2);

  for (uint8_t i = 0; i < DUMP_FIELD_COUNT; i++)
    Display_Dump_Value(Value[i],
                       (Valid & ((uint16_t)1 << i)) != 0,
                       i >= 9,
                       159, 38 + 16 * i, 6);
}

void Display_Dump_Value(uint16_t Raw, uint8_t Valid,
                        uint8_t Signed, int X, int Y, uint8_t Width)
{
  // Five unsigned digits or six signed digits, including the minus sign.
  char Buf[7];

  if (!Valid)
    strcpy(Buf, "----");
  else if (Signed)
    sprintf(Buf, "%d", (int)(int16_t)Raw);
  else
    sprintf(Buf, "%u", (unsigned int)Raw);

  tft.setTextColor(Valid ? YELLOW : GRAY, BLACK);
  tft.setCursor(X, Y);

  for (uint8_t i = strlen(Buf); i < Width; i++)
    tft.print(' ');

  tft.print(Buf);
}

// ============================================================================
// Optional USB diagnostic tag monitor
// ============================================================================

#ifdef TAG_DEBUG

void Capture_Tag(const uint8_t *Data)
{
  uint8_t Next;

  #ifdef TAG_DEBUG_KNOWN_ONLY

  switch (Data[1]) {

    // Documented parameters.
    case 0x14:  // Temperature (F)
    case 0x22:  // Serial number
    case 0x29:  // Run time (hours)
    case 0x2C:  // Up time (seconds)
    case 0x36:  // Dither frequency (Hz)

    // Tentatively identified parameters.
    case 0x04:  // Leg 1 current?
    case 0x05:  // Leg 2 current?
    case 0x06:  // LIM/RIM?
    case 0x07:  // Intensity/setpoint?
    case 0x08:  // Analog monitor?
    case 0x0A:  // Temperature-related?
    case 0x0D:  // PLC monitor?
    case 0x2F:  // Startup count?
    case 0x47:  // Settling parameter?
    case 0x51:  // Linear counter?
    case 0x52:  // Slow counter?
      break;

    default:
      return;
  }

#endif

  // ISR producer: queue raw tag bytes without printing to the USB serial port.

  Next = (Tag_Head + 1) % TAG_BUFFER_SIZE;

  if (Next == Tag_Tail) {
    if (Tag_Lost < 255)
      Tag_Lost++;
    return;
  }

  Tag_Buffer[Tag_Head].Time  = millis();
  Tag_Buffer[Tag_Head].ID    = Data[1];
  Tag_Buffer[Tag_Head].Index = Data[0] & 0x03;
  Tag_Buffer[Tag_Head].Data  = Data[4];

  Tag_Head = Next;
}

uint8_t Tag_Size(uint8_t ID)
{
  switch (ID) {
    case 0x20:
    case 0x22:
    case 0x27:
    case 0x29:
    case 0x2C:
    case 0x2D:
    case 0x50:
    case 0x55:
      return 4;

    default:
      return 2;
  }
}

void Print_Tag_Hex(uint32_t Value, uint8_t Digits)
{
  while (Digits) {
    uint8_t N = (Value >> ((--Digits) * 4)) & 0x0F;
    Serial.write((uint8_t)(N < 10 ? '0' + N : 'A' + N - 10));
  }
}

void Print_Decoded_Tag(uint32_t Time, uint8_t ID,
                       uint32_t Value)
{
  char Buf[16];

  static uint8_t Previous_ID = 0xFF;

  if (ID <= Previous_ID)
    Serial.println();

  Previous_ID = ID;

  // Fixed-width timestamp.
  sprintf(Buf, "%10lu", (unsigned long)Time);
  Serial.print(Buf);
  Serial.print(' ');

  // Tag ID.
  Print_Tag_Hex(ID, 2);
  Serial.print(' ');

  // Right-justify hexadecimal value.
  if (Tag_Size(ID) == 2)
    Serial.print(F("    "));

  Serial.print(F("0x"));
  Print_Tag_Hex(Value, Tag_Size(ID) * 2);
  Serial.print(' ');

  // Hex column is the raw value; decimal may be scaled into engineering units.

  // Fixed-width decimal value.
  switch (ID) {
    case 0x14:
      dtostrf((int16_t)Value / 10.0, 12, 1, Buf);
      break;

    case 0x29:
      dtostrf(Value / 3600.0, 12, 3, Buf);
      break;

    case 0x2C:
      dtostrf(Value / 100.0, 12, 2, Buf);
      break;

    case 0x50:
      sprintf(Buf, "%12ld", (long)(int32_t)Value);
      break;

    case 0x51:
    case 0x52:
      sprintf(Buf, "%12ld", (long)(int16_t)Value);
      break;

    default:
      sprintf(Buf, "%12lu", (unsigned long)Value);
      break;
  }

  Serial.print(Buf);
  Serial.print(' ');
  // Known and tentative parameter descriptions.

  switch (ID) {
    case 0x04: Serial.print(F("Leg 1 current uA?")); break;
    case 0x05: Serial.print(F("Leg 2 current uA?")); break;
    case 0x06: Serial.print(F("LIM/RIM?")); break;
    case 0x07: Serial.print(F("Intensity/setpoint?")); break;
    case 0x08: Serial.print(F("Analog monitor?")); break;
    case 0x0A: Serial.print(F("Temperature related?")); break;
    case 0x0D: Serial.print(F("PLC monitor?")); break;
    case 0x14: Serial.print(F("Temperature (F)")); break;
    case 0x22: Serial.print(F("Serial number")); break;
    case 0x29: Serial.print(F("Run time (hours)")); break;
    case 0x2C: Serial.print(F("Up time (sec)")); break;
    case 0x2F: Serial.print(F("Startup count?")); break;
    case 0x36: Serial.print(F("Dither frequency (Hz)")); break;
    case 0x47: Serial.print(F("Settling parameter?")); break;
    case 0x50: Serial.print(F("Variable signed?")); break;
    case 0x51: Serial.print(F("Linear counter?")); break;
    case 0x52: Serial.print(F("Slow counter?")); break;
    default:   Serial.print(F("Unknown")); break;
  }

  Serial.println();
}

void Dump_Tags(void)
{
  static uint8_t ID = 0;
  static uint8_t Next_Index = 0;
  static uint8_t Previous_Lost = 0;

  static uint32_t Value = 0;
  static uint32_t Start = 0;
  static uint32_t Previous_Byte_Time = 0;

  TAG_RECORD T;

  // Foreground consumer: assemble complete sequential tags and print only
  // when sufficient serial transmit space is available.

  while (Tag_Tail != Tag_Head &&
         Serial.availableForWrite() >= 60)
  {
    T.Time  = Tag_Buffer[Tag_Tail].Time;
    T.ID    = Tag_Buffer[Tag_Tail].ID;
    T.Index = Tag_Buffer[Tag_Tail].Index;
    T.Data  = Tag_Buffer[Tag_Tail].Data;

    Tag_Tail = (Tag_Tail + 1) % TAG_BUFFER_SIZE;

    // First byte of a tag.

    if (T.Index == 0) {
      ID = T.ID;
      Value = T.Data;
      Start = T.Time;
      Next_Index = 1;
    }

    // Subsequent bytes must belong to the same tag
    // and arrive in sequence.

    else if (Next_Index != 0 &&
             T.ID == ID &&
             T.Index == Next_Index &&
             T.Time - Previous_Byte_Time < 15UL)
    {
      Value |= (uint32_t)T.Data << (8 * T.Index);
      Next_Index++;

      if (Next_Index == Tag_Size(ID)) {
        Print_Decoded_Tag(Start, ID, Value);
        Next_Index = 0;
      }
    }

    // Discard incomplete or interrupted tags.

    else {
      Next_Index = 0;
    }

    Previous_Byte_Time = T.Time;
  }

  if (Tag_Lost != Previous_Lost &&
      Serial.availableForWrite() >= 26)
  {
    Previous_Lost = Tag_Lost;
    Serial.print(F("# Dropped: "));
    Serial.println(Previous_Lost);
  }
}

#endif
