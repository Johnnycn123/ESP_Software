#ifndef PINS_HPP
#define PINS_HPP

// old test code for TD1
// to do: remove if unnecessary
#define motors_low \
  motor1.set_speed(0.0f);\
  motor2.set_speed(0.0f);\
  SLEEP(500);\

#define turn_aclkw(span) \
  motor1.set_speed(0.6f);\
  motor2.set_speed(0.0f);\
  SLEEP((span));\

#define turn_clkw(span) \
  motor1.set_speed(0.0f);\
  motor2.set_speed(0.6f);\
  SLEEP((span));\

#define gohalfm(span) \
  motor1.set_speed(0.6f);\
  motor2.set_speed(0.6f);\
  SLEEP((span));\

#define turn_180(span)\
  motor1.set_dir(1);\
  SLEEP(100);\
  motor1.set_speed(0.6f);\
  motor2.set_speed(0.6f);\
  SLEEP((span));\
  motor1.set_dir(0);
#define motors_low \
  motor1.set_speed(0.0f);\
  motor2.set_speed(0.0f);\
  SLEEP(500);\

#define turn_aclkw(span) \
  motor1.set_speed(0.6f);\
  motor2.set_speed(0.0f);\
  SLEEP((span));\

#define turn_clkw(span) \
  motor1.set_speed(0.0f);\
  motor2.set_speed(0.6f);\
  SLEEP((span));\

#define gohalfm(span)\
  motor1.set_speed(0.6f);\
  motor2.set_speed(0.6f);\
  SLEEP((span));\

#define turn_180(span)\
  motor1.set_dir(1);\
  SLEEP(100);\
  motor1.set_speed(0.6f);\
  motor2.set_speed(0.6f);\
  SLEEP((span));\
  motor1.set_dir(0);\

/* Colouring Guide
 * Red: Vdd or otherwise power high
 * Black: GND or otherwise power low
 * Yellow: Motor PWM (+) or PwmOut 
 * Orange: Motor PWM (-) 
 * Blue: Control GPIOs  
 * White: Encoder Channels
 * Green: Enable Signals
 * Grey: Line Sensor Analogue Inputs
 */


static constexpr PinName MDB_ENABLE = PA_10; 

// Application Shield Pins
static constexpr PinName LCD_PINS[] = {PA_7, PA_5, PA_6, PA_8, PB_6};
static constexpr PinName JS_FIRE = PB_5; 
static constexpr PinName JS_UP   = NC; 
static constexpr PinName POT_LIN = PA_0;
static constexpr PinName POT_RIN = PA_1;

// BLE
static constexpr PinName BT_TX         = PA_11; 
static constexpr PinName BT_RX         = PA_12;
static constexpr PinName BT_STATUS_LED = PB_4;

// Motor Pins
static constexpr PinName M1_CHA    = PA_13;
static constexpr PinName M1_CHB    = PA_14;
static constexpr PinName BIPOLAR1  = PC_12; 
static constexpr PinName M1_DIROUT = PC_11;
static constexpr PinName M1_PWMOUT = PA_15;

static constexpr PinName M2_CHA    = PB_2;
static constexpr PinName M2_CHB    = PB_12;
static constexpr PinName BIPOLAR2  = PC_10; 
static constexpr PinName M2_DIROUT = PC_9;
static constexpr PinName M2_PWMOUT = PB_7;

// Line Sensor Pins
static constexpr PinName LS1 = PC_1;
static constexpr PinName LS2 = PA_4;
static constexpr PinName LS3 = PC_4;
static constexpr PinName LS4 = PC_3;
static constexpr PinName LS5 = PC_2;
static constexpr PinName LS6 = PC_5;
static constexpr PinName SENS_EN[] = {PB_13, PB_14, PB_15};

#endif
