#ifndef PINS_HPP
#define PINS_HPP

/* Colouring Guide
 * Red: Vdd or otherwise power high
 * Black: GND or otherwise power low
 * Yellow: Motor PWM (+) or PwmOut 
 * Orange: Motor PWM (-) 
 * Blue: GPIO except for enable signals 
 * Green: Enable Signals
 */

static constexpr PinName MDB_ENABLE = PC_12;  
static constexpr PinName M1_CHA = PA_13;
static constexpr PinName M1_CHB = PA_14;
static constexpr PinName M1_DIROUT = PD_2;
static constexpr PinName M1_PWMOUT = PA_0;

static constexpr PinName M2_CHA = PC_15;
static constexpr PinName M2_CHB = PH_0;
static constexpr PinName M2_DIROUT = PH_1;
static constexpr PinName M2_PWMOUT = PA_15;

#endif
