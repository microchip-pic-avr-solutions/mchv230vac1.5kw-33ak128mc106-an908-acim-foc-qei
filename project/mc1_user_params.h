// <editor-fold defaultstate="collapsed" desc="Description/Instruction ">
/**
 * @file mc1_user_params.h
 *
 * @brief This file has definitions to be configured by the user for spinning
 * 		  motor 1 using field oriented control.
 *
 * Component: APPLICATION (motor control 1 - mc1)
 * Motor : To be selected from '#define MOTOR  1'
 *
 */
// </editor-fold>

// <editor-fold defaultstate="collapsed" desc="Disclaimer ">

/*******************************************************************************
* SOFTWARE LICENSE AGREEMENT
* 
* © [2024] Microchip Technology Inc. and its subsidiaries
* 
* Subject to your compliance with these terms, you may use this Microchip 
* software and any derivatives exclusively with Microchip products. 
* You are responsible for complying with third party license terms applicable to
* your use of third party software (including open source software) that may 
* accompany this Microchip software.
* 
* Redistribution of this Microchip software in source or binary form is allowed 
* and must include the above terms of use and the following disclaimer with the
* distribution and accompanying materials.
* 
* SOFTWARE IS "AS IS." NO WARRANTIES, WHETHER EXPRESS, IMPLIED OR STATUTORY,
* APPLY TO THIS SOFTWARE, INCLUDING ANY IMPLIED WARRANTIES OF NON-INFRINGEMENT,
* MERCHANTABILITY, OR FITNESS FOR A PARTICULAR PURPOSE. IN NO EVENT WILL 
* MICROCHIP BE LIABLE FOR ANY INDIRECT, SPECIAL, PUNITIVE, INCIDENTAL OR 
* CONSEQUENTIAL LOSS, DAMAGE, COST OR EXPENSE OF ANY KIND WHATSOEVER RELATED TO
* THE SOFTWARE, HOWEVER CAUSED, EVEN IF MICROCHIP HAS BEEN ADVISED OF THE 
* POSSIBILITY OR THE DAMAGES ARE FORESEEABLE. TO THE FULLEST EXTENT ALLOWED BY
* LAW, MICROCHIP'S TOTAL LIABILITY ON ALL CLAIMS RELATED TO THE SOFTWARE WILL
* NOT EXCEED AMOUNT OF FEES, IF ANY, YOU PAID DIRECTLY TO MICROCHIP FOR THIS
* SOFTWARE
*
* You agree that you are solely responsible for testing the code and
* determining its suitability.  Microchip has no obligation to modify, test,
* certify, or support the code.
*
*******************************************************************************/
// </editor-fold>

#ifndef __MC1_USER_PARAMS_H
#define __MC1_USER_PARAMS_H

#ifdef __cplusplus
extern "C" {
#endif

// <editor-fold defaultstate="collapsed" desc="HEADER FILES ">

#include <stdint.h>
#include <math.h>
#include "util.h"

// </editor-fold>

// <editor-fold defaultstate="expanded" desc="MACROS ">

/* Define macros for Operational Modes */
    
/* Define CLOSED_LOOP_FOC for closed loop Field Oriented Control, 
 * Undefine CLOSED_LOOP_FOC for open loop V/Hz control mode  */
#define CLOSED_LOOP_FOC
    
/* Define INTERNAL_OPAMP_CONFIG to use internal op-amp outputs(default), 
 * Undefine INTERNAL_OPAMP_CONFIG to use external op-amp outputs from the 
   development board;Ensure the jumper resistors are modified on DIM  */
#define INTERNAL_OPAMP_CONFIG
    
/* Flux Weakening Variant:  
 *      0 = Disabled
 *      1 = Voltage Feedback Method (PI controller-based Id generation to maintain
 *          within the voltage limit circle)
 *      2 = Inverse Speed Method (Computes Id based on inverse relation to speed reference)
 */  
#define FLUX_WEAKENING_VARIANT  1
    
/*Motor Selection : 
 *      1 = LEESON Induction Motor - 230V - 60Hz - 1/3HP - 1.4A */
#define MOTOR  1
    
/* Estimator Selection : 
 *      1 = QEI Estimator
 *      2 = PLL Estimator */
#define ESTIMATOR  1
    
// </editor-fold> 
    
// <editor-fold defaultstate="collapsed" desc="MOTOR SELECTION HEADER FILES ">
    
#if MOTOR == 1
    #include "leeson_motor.h"
#elif MOTOR == 2
    #include "spg_motor.h" 
#else
    #include "spg_motor.h"
#endif
// </editor-fold> 
    
// <editor-fold defaultstate="expanded" desc="DEFINITIONS "> 
/** Board Parameters */
/* Peak measurement voltage of the board (unit : volts)*/
#define MC1_PEAK_VOLTAGE                453.3   
/* Peak measurement current of the board (unit : amps)
   Peak Current  = Vref / (op-amp Gain * Rshunt) 
   where op-amp Gain = 24.95, Vref = 1.65V and Rshunt = 0.003ohm */
#define MC1_PEAK_CURRENT                22.0     
/* Nominal DC Bus Voltage required by the motor (unit : volts)*/ 
#define DC_LINK_VOLTAGE                 325.0f
    
/**DC Bus Utilization Factor or Modulation Index Limit for closed loop control*/    
#define DCBUS_UTILIZATION_FACTOR_CL        0.90f
/**DC Bus Utilization Factor or Modulation Index Limit for open loop V/Hz control*/    
#define DCBUS_UTILIZATION_FACTOR_OL        0.90f
    
// </editor-fold>

#ifdef __cplusplus
}
#endif

#endif	/* end of __MC1_USER_PARAMS_H */
