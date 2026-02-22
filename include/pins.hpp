#ifndef PINS_HPP
#define PINS_HPP

/* Colouring Guide
 * Red: Vdd or otherwise power high
 * Black: GND or otherwise power low
 * Yellow: Motor PWM (+) or PwmOut 
 * Orange: Motor PWM (-) 
 * Blue: Control GPIOs  
 * White: Encoder Channels
 * Green: Enable Signals
 */

static constexpr PinName MDB_ENABLE = PA_12;
static constexpr PinName LCD_PINS[] = {D11, D13, D12, D7, D10};


static constexpr PinName M1_CHA = PA_13;
static constexpr PinName M1_CHB = PA_14;
static constexpr PinName BIPOLAR1 = PC_12; 
static constexpr PinName M1_DIROUT = PC_2;
static constexpr PinName M1_PWMOUT = PA_15;

static constexpr PinName M2_CHA = PB_2;
static constexpr PinName M2_CHB = PB_12;
static constexpr PinName BIPOLAR2 = PC_10; 
static constexpr PinName M2_DIROUT = PH_1;
static constexpr PinName M2_PWMOUT = PB_7;

#endif
